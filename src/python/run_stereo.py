import argparse
import pydiscocal
import yaml
import review

def main():
    parser = argparse.ArgumentParser(
        description="Stereo calibration using pydiscocal"
    )
    parser.add_argument(
        "config_path",
        help="Path to the YAML configuration file"
    )
    review.add_arguments(parser)
    args = parser.parse_args()

    with open(args.config_path, 'r') as f:
        cal_params = yaml.full_load(f)

    if cal_params["options"].get("visualize", False):
        calibration = pydiscocal.StereoCalibration()
        calibration.detect(args.config_path)
        review.serve(review.StereoReview(calibration, cal_params), args.host, args.port)
        return

    # 실제 calibration 호출
    pydiscocal.stereo_calibration(args.config_path)

if __name__ == "__main__":
    main()
