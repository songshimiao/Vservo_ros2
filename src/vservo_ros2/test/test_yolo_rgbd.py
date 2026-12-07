"""Current depth, frame matching and Orbbec conversion; synthetic inputs only."""
import time
from types import SimpleNamespace as S
import numpy as np
import pytest
from vservo_ros2.yolo_adapter import depth_sample, measured_cut, deproject
from vservo_ros2.vendor.camera_stream import OrbbecColorStream
from vservo_ros2.web.cut_overlay import draw_cut, matched_cut_frame


def test_depth_hole_is_not_filled_and_spread_rejected():
    depth = np.full((20, 20), .5, np.float32)
    assert depth_sample(depth, 10, 10) == .5
    depth[10, 10] = 0
    assert depth_sample(depth, 10, 10) is None
    depth[10, 10] = .5
    depth[9, 9] = .52
    assert depth_sample(depth, 10, 10) is None


def test_current_integer_cut_depth_not_fruit_depth_and_missing_depth_rejected():
    K = np.array([[500., 0, 160], [0, 500., 160], [0, 0, 1]])
    depth = np.full((320, 320), .5, np.float32)
    prob = np.zeros((320, 320), np.float32)
    prob[60:80, 150:170] = .9
    depth[60:80, 150:170] = .53
    args = (prob, [0, 0, 320, 320], [100, 100, 220, 260], [160, 100], .9, .5, K, np.zeros(5))
    point, uv = measured_cut(depth, *args)
    assert point[2] == pytest.approx(.53)
    assert uv[0] == int(uv[0]) and uv[1] == int(uv[1])
    depth[60:80, 150:170] = 0
    with pytest.raises(ValueError, match='consistent measured depth'):
        measured_cut(depth, *args)


def test_calibrated_brown_deprojection():
    K = np.array([[500., 0, 320], [0, 500., 240], [0, 0, 1]])
    np.testing.assert_allclose(deproject([370, 215], .5, K, np.zeros(8)), [.05, -.025, .5])


def test_cut_overlay_exact_frame_and_expiry_and_no_source_mutation():
    stamp = S(sec=5, nanosec=0)
    frame = S(header=S(stamp=stamp, frame_id='eih_optical_frame'))
    data = dict(stamp_ns=5_000_000_000, frame_id='eih_optical_frame', visible=True,
                point=[0, 0, .5], box=[20, 40, 100, 120], pixel=[60, 30], root_pixel=[60, 45])
    history = [(10., frame)]
    status = (10., 'TRACKING watermelon_cut (XYZ measured)')
    assert matched_cut_frame(history, (10., data), status, 10.1, 5.1)
    assert matched_cut_frame(history, (10., data), status, 10.4, 5.4) is None
    assert matched_cut_frame(history, (10., dict(data, stamp_ns=5_000_000_001)), status, 10.1, 5.1) is None
    assert matched_cut_frame(history, (10., dict(data, visible=False)), status, 10.1, 5.1) is None
    image = np.zeros((160, 160, 3), np.uint8)
    annotated = draw_cut(image, data, True)
    assert annotated.any() and not image.any()


def test_orbbec_real_scale_and_skew_duplicate_and_alignment_size(monkeypatch):
    import vservo_ros2.vendor.camera_stream as camera
    color = S(get_timestamp_us=lambda: 100_000, get_index=lambda: 1)
    depth = S(get_timestamp_us=lambda: 100_000, get_index=lambda: 1,
              get_format=lambda: 'Y16', get_depth_scale=lambda: .1,
              get_data=lambda: np.full((2, 3), 5000, np.uint16).tobytes(),
              get_width=lambda: 3, get_height=lambda: 2)
    frame = S(get_color_frame=lambda: color, get_depth_frame=lambda: depth)
    stream = OrbbecColorStream.__new__(OrbbecColorStream)
    stream.depth_enabled = True
    stream.last_rgbd_indices = None
    stream._last_frame = time.monotonic()
    stream.pipeline = S(wait_for_frames=lambda _: frame)
    stream.ob = S(OBFormat=S(Y16='Y16'))
    stream.aligner = S(process=lambda _: S(as_frame_set=lambda: frame))
    monkeypatch.setattr(camera, 'orbbec_frame_to_bgr', lambda *_: np.zeros((2, 3, 3), np.uint8))
    packet = stream.get_rgbd()
    np.testing.assert_allclose(packet[1], .5)  # 5000 * .1 mm = .5 m
    assert stream.get_rgbd() is None  # repeated hardware indices
    stream.last_rgbd_indices = None
    depth.get_timestamp_us = lambda: 140_001
    assert stream.get_rgbd() is None  # >30 ms RGB-D skew
    depth.get_timestamp_us = lambda: 100_000
    monkeypatch.setattr(camera, 'orbbec_frame_to_bgr', lambda *_: np.zeros((3, 3, 3), np.uint8))
    with pytest.raises(ValueError, match='dimensions'):
        stream.get_rgbd()


def test_qualified_cut_does_not_require_independent_root_head():
    K = np.array([[500., 0, 160], [0, 500., 160], [0, 0, 1]])
    depth = np.full((320, 320), .5, np.float32)
    prob = np.zeros((320, 320), np.float32); prob[60:80, 150:170] = .9
    point, pixel = measured_cut(depth, prob, [0, 0, 320, 320], [100, 100, 220, 260], None, .9, .5, K, np.zeros(5))
    assert point[2] == pytest.approx(.5)


def test_prediction_evidence_survives_missing_root_and_rejected_depth():
    from vservo_ros2.yolo_adapter import cut_prediction
    prob = np.zeros((320, 320), np.float32); prob[60:80, 150:170] = .9
    heat = np.full((320, 320), .2, np.float32)
    detail = cut_prediction(prob, .8, heat, .1, .5, [0, 0, 320, 320])
    assert detail['region_valid'] and not detail['root_valid']
    assert detail['pixel'] and detail['cut_polygons'] and detail['point'] is None
    detail.update(box=[100, 100, 220, 260], stage='depth_rejected', visible=False, display_valid=True)
    original = np.zeros((320, 320, 3), np.uint8)
    image = draw_cut(original, detail)
    assert image.any() and not original.any()
    low = cut_prediction(prob, .2, heat, .1, .5, [0, 0, 320, 320])
    assert not low['region_valid'] and low['pixel'] is None and low['raw_cut_pixel'] is not None


def test_display_can_show_2d_or_late_frame_without_authorizing_motion():
    stamp = S(sec=5, nanosec=0)
    frame = S(header=S(stamp=stamp, frame_id='eth_optical_frame'))
    packet = dict(stamp_ns=5_000_000_000, frame_id='eth_optical_frame', visible=False,
                  display_valid=True, point=None, stage='depth_rejected')
    status = (10., 'OBSERVING watermelon_cut (depth_rejected)')
    assert matched_cut_frame([(10., frame)], (10., packet), status, 10.5, 5.5)
    assert matched_cut_frame([(10., frame)], (10., packet), status, 11.3, 6.3) is None
    assert matched_cut_frame([(10., frame)], (10., dict(packet, display_valid=False)), status, 10.1, 5.1) is None


def test_center_mode_skips_joint_and_preserves_box_on_depth_hole():
    from vservo_ros2.yolo_adapter import WatermelonPointAdapter
    model = WatermelonPointAdapter.__new__(WatermelonPointAdapter)
    def forbidden(*args, **kwargs): raise AssertionError('Centre mode must skip the joint network')
    model.target = 'watermelon_center'
    model.torch = S(inference_mode=forbidden)
    model.net = forbidden
    model.device = 'cpu'
    tensor = lambda array: S(cpu=lambda: S(numpy=lambda: array))
    boxes = S(xyxy=tensor(np.array([[60., 40., 180., 160.]])), conf=tensor(np.array([.8])))
    model.detector = S(predict=lambda *args, **kwargs: [S(boxes=boxes)])
    K = np.array([[500., 0, 120], [0, 500., 100], [0, 0, 1]])
    image = np.zeros((200, 240, 3), np.uint8)
    depth = np.full((200, 240), .5, np.float32)
    result = model.detect(image, depth, K, np.zeros(5))
    assert result['measurement_valid'] and result['target_id'] == 'watermelon_center'
    np.testing.assert_allclose(result['point'], [0, 0, .5])
    depth[100, 120] = 0
    result = model.detect(image, depth, K, np.zeros(5))
    assert result['measurement_valid'] and result['depth_method'] == 'mean_valid_7x7'
    np.testing.assert_allclose(result['point'], [0, 0, .5])
    depth[97:104, 117:124] = 0
    result = model.detect(image, depth, K, np.zeros(5))
    assert not result['measurement_valid'] and result['pixel'] == [120, 100]
    assert result['stage'] == 'fruit_center_depth_rejected'
    assert draw_cut(image, result).any()
