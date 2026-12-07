"""No hardware. Verify/load the packaged Watermelon weights before monitor replacement."""
import argparse
import json
from .yolo_adapter import verify_weights, model_directory, WatermelonPointAdapter


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--load', action='store_true')
    parser.add_argument('--target', choices=['watermelon_cut', 'watermelon_center'], default='watermelon_cut')
    args = parser.parse_args()
    folder = verify_weights(model_directory())
    import torch
    import ultralytics
    result = dict(weights=str(folder), torch=torch.__version__, ultralytics=ultralytics.__version__,
                  cuda=torch.cuda.is_available(), loaded=False)
    if args.load:
        model = WatermelonPointAdapter(folder, target=args.target)
        result.update(loaded=True, device=model.device, target=args.target, joint_loaded=model.net is not None)
    print(json.dumps(result))


if __name__ == '__main__':
    main()
