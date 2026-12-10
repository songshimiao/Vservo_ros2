#!/usr/bin/env python3
"""Measure production Watermelon model stages or observe live ROS result rates."""
import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter


def measure(count, warmup, operation, sync):
    for _ in range(warmup):
        operation()
    sync()
    start = perf_counter()
    for _ in range(count):
        operation()
    sync()
    elapsed = perf_counter()-start
    return dict(frames=count, seconds=elapsed, fps=count/elapsed, mean_ms=1000*elapsed/count)


def model_benchmark(args):
    import cv2
    import numpy as np
    import torch
    import ultralytics
    from vservo_ros2.yolo_adapter import WatermelonPointAdapter

    cv2.setNumThreads(1)
    image = cv2.imread(args.image) if args.image else np.random.default_rng(42).integers(
        0, 256, (480, 640, 3), dtype=np.uint8)
    if image is None:
        raise ValueError('Cannot read input image')
    model = WatermelonPointAdapter(args.weights, device=args.device)
    sync = (lambda: torch.cuda.synchronize(model.device)) if model.device.startswith('cuda') else (lambda: None)
    boxes, _ = model.predict_boxes(image)
    h, w = image.shape[:2]
    box = np.asarray(args.box or (boxes[0] if len(boxes) == 1 else [.30*w, .45*h, .70*w, .90*h]))
    if not (0 <= box[0] < box[2] <= w and 0 <= box[1] < box[3] <= h):
        raise ValueError('Invalid cut ROI bounding box')
    result = dict(device=model.device, torch=torch.__version__, ultralytics=ultralytics.__version__,
                  shape=list(image.shape), input=args.image or 'seeded RGB fixture',
                  detected_boxes=len(boxes), roi_box=box.tolist(), warmup=args.warmup,
                  roi_source='argument' if args.box else 'yolo' if len(boxes) == 1 else 'fixed fixture')
    result['box_only'] = measure(args.frames, args.warmup, lambda: model.predict_boxes(image), sync)
    result['cut_only'] = measure(args.frames, args.warmup, lambda: model.predict_cut(image, box), sync)

    def full_2d():
        detected, _ = model.predict_boxes(image)
        model.predict_cut(image, detected[0] if result['roi_source'] == 'yolo' else box)

    result['box_plus_cut_2d'] = measure(args.frames, args.warmup, full_2d, sync)
    return result


def topic_benchmark(args):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    samples = {role: Counter() for role in ('eth', 'eih')}
    seen = {}
    ages = {role: [] for role in samples}
    inference = {role: [] for role in samples}
    rclpy.init()
    node = Node('yolo_rate_sampler')

    def receive(role, message):
        packet = json.loads(message.data)
        if packet.get('target_id') != args.target:
            return
        stamp = packet['stamp_ns']
        if stamp <= seen.get(role, -1):
            return
        seen[role] = stamp
        counts = samples[role]
        counts['results'] += 1
        counts['metric_points'] += int(bool(packet.get('visible')))
        counts['cut_predictions'] += int('cut_peak' in packet)
        counts['stage:'+packet['stage']] += 1
        ages[role].append(packet['age_ms'])
        inference[role].append(packet['inference_ms'])

    try:
        for role in samples:
            node.create_subscription(String, f'/{role}/cut_detail',
                                     lambda msg, role=role: receive(role, msg), 10)
        deadline = perf_counter()+args.wait
        while len(seen) < len(samples) and perf_counter() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
        for counts in samples.values():
            counts.clear()
        for role in samples:
            ages[role].clear()
            inference[role].clear()
        started = perf_counter()
        while perf_counter()-started < args.seconds and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=max(0., min(.1, args.seconds-(perf_counter()-started))))
        elapsed = perf_counter()-started
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return dict(target=args.target, seconds=elapsed, roles={
        role: dict(counts=counts, result_fps=counts['results']/elapsed,
                   valid_xyz_fps=counts['metric_points']/elapsed,
                   mean_inference_ms=sum(inference[role])/len(inference[role]) if inference[role] else None,
                   mean_age_ms=sum(ages[role])/len(ages[role]) if ages[role] else None)
        for role, counts in samples.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    model = commands.add_parser('model')
    model.add_argument('--device', default='cuda:0')
    model.add_argument('--weights', type=Path)
    model.add_argument('--image')
    model.add_argument('--box', type=float, nargs=4)
    model.add_argument('--frames', type=int, default=100)
    model.add_argument('--warmup', type=int, default=20)
    topics = commands.add_parser('topics')
    topics.add_argument('--target', choices=['watermelon_cut', 'watermelon_center'], required=True)
    topics.add_argument('--seconds', type=float, default=20.)
    topics.add_argument('--wait', type=float, default=90.)
    args = parser.parse_args()
    if args.command == 'model':
        if args.frames < 1 or args.warmup < 0:
            parser.error('frames must be positive and warmup non-negative')
        result = model_benchmark(args)
    else:
        if not 0 < args.seconds < float('inf') or not 0 < args.wait < float('inf'):
            parser.error('seconds and wait must be finite and positive')
        result = topic_benchmark(args)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.command == 'topics' and any(not data['result_fps'] for data in result['roles'].values()):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
