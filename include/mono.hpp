#ifndef __CMONO_H__
#define __CMONO_H__


#include <iostream>
#include "time.h"
#include <string>
#include <fstream>
#include <filesystem>
#include <algorithm>
#include <unistd.h>
#include <sstream>

#include <yaml-cpp/yaml.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

#include "CCalibrator.h"
#include "CTargetDetector.h"
#include "utils.h"

#include <memory>
#include <set>

using namespace std;

// Two steps, so that detections can be reviewed in between (see src/python/review.py):
//   detect()    : find the control points of every image in img_dir
//   calibrate() : calibrate with the detected images, except the excluded ones. Can be called repeatedly.
class MonoCalibration{
public:
    MonoCalibration(){};
    ~MonoCalibration(){};

    // template <typename T>
    // vector<T> split(string str, char Delimiter);
    void mono_calibration(YAML::Node node);

    void detect(YAML::Node node);
    void calibrate(const vector<int>& excluded = {});
    const vector<ImageDetection>& get_detections() const { return detections; }
    const string& get_results_path() const { return results_path; }

private:
    YAML::Node camera_node;
    string type, results_path;
    int n_x, n_y, n_d;
    double r, distance;
    bool is_asymmetric, save_pose, save_rpe, evaluation, fix_intrinsic;
    int width = 0, height = 0;
    vector<ImageDetection> detections;
    vector<vector<Shape>> targets;  // control points of each image, empty if the detection failed
};


void MonoCalibration::mono_calibration(YAML::Node node){
    detect(node);
    calibrate();
}


void MonoCalibration::detect(YAML::Node node){
    // argparsing

    camera_node.reset(node["camera"]);
    string img_dir = camera_node["img_dir"].as<string>();
    if(img_dir.back()!='/') img_dir = img_dir+"/";
    n_d = camera_node["n_d"].as<int>();
    string detection_mode = camera_node["detection_mode"].as<string>();

    n_x = camera_node["n_x"].as<int>();
    n_y = camera_node["n_y"].as<int>();
    type = camera_node["type"].as<string>();
    r = camera_node["radius"].as<double>();
    distance = camera_node["distance"].as<double>();
    is_asymmetric= false;
    if(camera_node["asymmetric"])is_asymmetric= camera_node["asymmetric"].as<bool>();


    YAML::Node option_node =node["options"];
    save_pose = false;
    if( option_node["save_pose"]) save_pose = option_node["save_pose"].as<bool>();
    save_rpe= false;
    if(option_node["save_rpe"]) save_rpe= option_node["save_rpe"].as<bool>();
    evaluation= false;
    if(option_node["evaluation"]) evaluation= option_node["evaluation"].as<bool>();
    fix_intrinsic= false;
    if(option_node["fix_intrinsic"])fix_intrinsic= option_node["fix_intrinsic"].as<bool>();

    // end parsing

    vector<string> imgs;
    cout<<"Image_dir:"<<img_dir<<endl;
    for (const auto & file : std::filesystem::directory_iterator(img_dir)){
        string s = file.path();
        // file name only; split<string>() would cut it at the first space
        string path = file.path().filename().string();
        // if (path.find(type) == string::npos) continue;
        if(check_img_path(path)){
            imgs.push_back(s);
        }
    }
    sort(imgs.begin(),imgs.end());
    int max_scene=imgs.size();
    if(max_scene<4+n_d){
        std::cout<<LackOfImageError().what()<<std::endl;
        throw LackOfImageError();
    }

    results_path = img_dir+"calibration_results/";
    mkdir(results_path);

    TargetDetector detector(n_x, n_y,is_asymmetric);
    Target result;
    detections.clear();
    targets.clear();

    // vector<int> success_img_list;
    vector<int> fail_img_list;
    struct timeval  tv;
	double begin, end;
    gettimeofday(&tv, NULL);
	begin = (tv.tv_sec) * 1000 + (tv.tv_usec) / 1000 ;
    for(int i=0; i<imgs.size();i++){
        print_process(i+1,max_scene,"Detecting image: ");
        string path = imgs[i];
        // img = cv::imread(path, cv::IMREAD_GRAYSCALE);
        cv::Mat bgr_img, gray_img,hsv_img;
        bgr_img = cv::imread(path, cv::IMREAD_COLOR);
        gray_img = TargetDetector::preprocessing(bgr_img,detection_mode);
        if(gray_img.rows == 0){
            throw exception();
        }
        if(i==0) {
            width = gray_img.cols;
            height = gray_img.rows;
        }
        result = detector.detect(gray_img, type);
        string result_path = results_path+std::to_string(i)+".png";
        detector.save_result(result_path);
        detections.push_back(ImageDetection{path, result_path, result.first});
        targets.push_back(result.first ? result.second : vector<Shape>());
        if(!result.first) fail_img_list.push_back(i);

    }

    cout << "\nDetection fail img list: [";
    for(int i: fail_img_list){
        cout  << i<<" ";
    }
    gettimeofday(&tv, NULL);
    end = (tv.tv_sec) * 1000 + (tv.tv_usec) / 1000 ;
    double duration =(end - begin) / 1000;
    printf("], Runtime: %.2fs\n", duration);

    cout << "Detection results are saved at: "+results_path<<endl;
}


void MonoCalibration::calibrate(const vector<int>& excluded){
    const set<int> excluded_set(excluded.begin(), excluded.end());
    Calibrator calibrator = Calibrator(n_x,n_y,is_asymmetric,n_d,r,distance,targets.size(),results_path);
    calibrator.set_image_size(width, height);
    for(int i=0; i<targets.size();i++){
        if(detections[i].detected && excluded_set.count(i)==0) calibrator.inputTarget(targets[i]);
    }

    Params final_params;

    // 0: moment, 1: conic, 2: point, 4: numerical, 5: iterative
    if(type=="circle"){
        if(fix_intrinsic) {
            cout<<"fix intrinsic mode" <<endl;
            final_params = Params(camera_node);
            tabulate::Table table =  final_params.to_table(false, true);
            cout<<table <<endl;
            calibrator.update_Es(final_params,0);
        }
        else final_params=calibrator.calibrate(0,evaluation);
        if(save_pose) calibrator.save_extrinsic();
        if(save_rpe) calibrator.visualize_rep(results_path+"rpe_c0.txt",final_params,0);
    }
    else{
        final_params=calibrator.calibrate(2,evaluation);
        if(save_pose) calibrator.save_extrinsic(results_path+"est_pose_s.txt");
        if(save_rpe) calibrator.visualize_rep(results_path+"rpe_s.txt",final_params,2);
    }

}

#endif