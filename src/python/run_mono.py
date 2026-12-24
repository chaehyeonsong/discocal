import argparse
import pydiscocal
import yaml
from evaluation import evaluate
import review

def main():
    parser = argparse.ArgumentParser(
        description="Mono calibration using pydiscocal"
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
        calibration = pydiscocal.MonoCalibration()
        calibration.detect(args.config_path)
        review.serve(review.MonoReview(calibration, cal_params, evaluate), args.host, args.port)
        return

    # 실제 calibration 호출
    pydiscocal.mono_calibration(args.config_path)

    if cal_params["options"]["evaluation"]:
        print("Start evaluation ...")
        img_dir = cal_params["camera"]["img_dir"]
        if img_dir[-1] != '/':
            img_dir += '/'

        results_dir = img_dir+"calibration_results/"

        with open(results_dir+"intrinsic_parameters.yaml", 'r') as f:
            params = yaml.full_load(f)

        evaluate(params)

        print("End evaluation ...")

if __name__ == "__main__":
    main()