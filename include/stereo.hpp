#ifndef __CSTEREO_H__
#define __CSTEREO_H__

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
#include "CStereoCalibrator.h"

#include <stdexcept>

using namespace std;

// Two steps, so that detections can be reviewed in between (see src/python/review.py):
//   detect()    : find the control points of every image of every camera
//   calibrate() : calibrate with the detected images, except the excluded {camera, scene} ones. Can be called repeatedly.
class StereoCalibration
{
public:
    StereoCalibration() {

    };
    ~StereoCalibration() {

    };

    // template <typename T>
    // vector<T> split(string str, char Delimiter);

    void stereo_calibration(YAML::Node node);

    void detect(YAML::Node node);
    void calibrate(const vector<pair<int, int>>& excluded = {});
    const vector<vector<ImageDetection>>& get_detections() const { return detections; }
    const string& get_results_path() const { return results_dir; }
    const vector<vector<double>>& get_relative_poses() const { return relative_poses; }

private:
    YAML::Node config;
    string results_dir;
    vector<vector<ImageDetection>> detections; // [camera][scene]
    vector<vector<Target>> detected_targets;   // [camera][scene]
    vector<vector<double>> relative_poses;     // [camera-1]: {r_x,r_y,r_z,t_x,t_y,t_z} in camera0 coordinates, empty if it failed

    static string calibration_results_path(YAML::Node camera_node);
    static int projection_mode(YAML::Node camera_node);
    void detect_camera(int camera_index);
    vector<se3> calExtrinsic(int camera_index, const vector<Target>& targets);
};

string StereoCalibration::calibration_results_path(YAML::Node camera_node)
{
    string img_dir = camera_node["img_dir"].as<string>();
    if (img_dir.back() != '/')
        img_dir = img_dir + "/";
    return img_dir + "calibration_results/";
}

int StereoCalibration::projection_mode(YAML::Node camera_node)
{
    // 0: moment, 1: conic, 2: point, 4: numerical, 5: iterative
    return camera_node["type"].as<string>() == "circle" ? 0 : 2;
}

void StereoCalibration::detect_camera(int camera_index)
{

    YAML::Node camera_node = config["cameras"][camera_index];
    string img_dir = camera_node["img_dir"].as<string>();
    if (img_dir.back() != '/')
        img_dir = img_dir + "/";
    string detection_mode = "";
    if (camera_node["detection_mode"])
    {
        detection_mode = camera_node["detection_mode"].as<string>();
    }
    string type = camera_node["type"].as<string>();
    int n_x = camera_node["n_x"].as<int>();
    int n_y = camera_node["n_y"].as<int>();
    bool is_asymmetric = false;
    if (camera_node["asymmetric"])
        is_asymmetric = camera_node["asymmetric"].as<bool>();

    vector<string> imgs;

    for (const auto &file : std::filesystem::directory_iterator(img_dir))
    {
        // file name only; split<string>() would cut it at the first space
        string path = file.path().filename().string();
        if (check_img_path(path))
        {
            imgs.push_back(file.path());
        }
    }
    sort(imgs.begin(), imgs.end());
    int max_scene = imgs.size();
    string results_path = calibration_results_path(camera_node);
    mkdir(results_path);

    TargetDetector detector(n_x, n_y, is_asymmetric);

    struct timeval tv;
    double begin, end;
    gettimeofday(&tv, NULL);
    begin = (tv.tv_sec) * 1000 + (tv.tv_usec) / 1000;
    vector<int> fail_img_list;
    vector<Target> targets;
    vector<ImageDetection> camera_detections;
    for (int i = 0; i < imgs.size(); i++)
    {
        print_process(i + 1, max_scene, "Detecting image: ");
        string path = imgs[i];
        cv::Mat bgr_img, gray_img;
        bgr_img = cv::imread(path, cv::IMREAD_COLOR);
        gray_img = TargetDetector::preprocessing(bgr_img, detection_mode);
        if (gray_img.rows == 0)
            throw exception();
        Target result = detector.detect(gray_img, type);
        string result_path = results_path + std::to_string(i) + ".png";
        detector.save_result(result_path);
        targets.push_back(result);
        camera_detections.push_back(ImageDetection{path, result_path, result.first});
        if (!result.first)
            fail_img_list.push_back(i);
    }
    cout << "\nDetection fail img list: [";
    for (int i : fail_img_list)
    {
        cout << i << " ";
    }

    gettimeofday(&tv, NULL);
    end = (tv.tv_sec) * 1000 + (tv.tv_usec) / 1000;
    double duration = (end - begin) / 1000;
    printf("], Runtime: %.2fs\n", duration);
    cout << "Detection results are saved at: " + results_path << endl;

    detected_targets.push_back(targets);
    detections.push_back(camera_detections);
}

// target pose of each scene in the coordinates of one camera, with fixed intrinsics
vector<se3> StereoCalibration::calExtrinsic(int camera_index, const vector<Target>& targets)
{
    YAML::Node camera_node = config["cameras"][camera_index];
    int n_d = camera_node["n_d"].as<int>();
    int n_x = camera_node["n_x"].as<int>();
    int n_y = camera_node["n_y"].as<int>();
    double r = camera_node["radius"].as<double>();
    double distance = camera_node["distance"].as<double>();
    bool is_asymmetric = false;
    if (camera_node["asymmetric"])
        is_asymmetric = camera_node["asymmetric"].as<bool>();
    YAML::Node option_node = config["options"];
    bool save_pose = false;
    if (option_node["save_pose"])
        save_pose = option_node["save_pose"].as<bool>();

    Calibrator calibrator = Calibrator(n_x, n_y, is_asymmetric, n_d, r, distance, targets.size(), calibration_results_path(camera_node));
    for (const Target& target : targets)
    {
        if (target.first)
            calibrator.inputTarget(target.second);
    }
    vector<se3> final_results(targets.size());
    if (calibrator.get_num_scene() == 0)
        return final_results;

    calibrator.update_Es(Params(camera_node), projection_mode(camera_node));

    if (save_pose)
        calibrator.save_extrinsic();

    vector<se3> target_poses = calibrator.get_extrinsic();
    int count = 0;
    for (int i = 0; i < targets.size(); i++)
    {
        if (targets[i].first)
        {
            final_results[i] = target_poses[count];
            count++;
        }
    }

    return final_results;
}

void StereoCalibration::stereo_calibration(YAML::Node node)
{
    detect(node);
    calibrate();
}

void StereoCalibration::detect(YAML::Node node)
{
    config.reset(node);
    results_dir= "./extrinsic_result/";
    if (node["options"]["results_path"])
        results_dir = node["options"]["results_path"].as<string>();
    if(results_dir.back()!='/') results_dir = results_dir+"/";
    mkdir(results_dir);

    detections.clear();
    detected_targets.clear();
    relative_poses.clear();
    for (int i = 0; i < node["cameras"].size(); i++)
        detect_camera(i);

    // images are paired by their order in the folders
    for (int i = 0; i < detections.size(); i++)
    {
        if (detections[i].empty() || detections[i].size() != detections[0].size())
            throw std::runtime_error("Every camera needs the same number of images, but camera0 has " + to_string(detections[0].size())
                + " and camera" + to_string(i) + " has " + to_string(detections[i].size()));
    }
}

void StereoCalibration::calibrate(const vector<pair<int, int>>& excluded)
{
    const YAML::Node node = config;
    int n_camera = node["cameras"].size();
    // if(n_camera<2){
    //     throw WrongTypeException();
    // }
    YAML::Node camera_node = node["cameras"][0];
    int n_x = camera_node["n_x"].as<int>();
    int n_y = camera_node["n_y"].as<int>();
    double distance = camera_node["distance"].as<double>();
    bool is_asymmetric = camera_node["asymmetric"] ? camera_node["asymmetric"].as<bool>() : false;
    bool full_optimize = node["options"]["full_optimize"] ? node["options"]["full_optimize"].as<bool>() : false;

    if(full_optimize){
        cout<<"Full optimization for stereo calibration is enabled. (Both optimize intrinsic and extrinsic parameters)"<<endl;
    }
    StereoCalibrator stereo_calibrator(n_x, n_y, is_asymmetric, distance);

    vector<vector<Target>> all_targets = detected_targets; // [camera][scene]
    for (const auto& [camera_index, scene_index] : excluded)
        all_targets.at(camera_index).at(scene_index).first = false; // same as a failed detection
    vector<vector<se3>> all_ext;
    vector<Params> all_params;
    vector<double> all_radius;
    vector<double> all_n_d;
    vector<int> all_modes;
    for (int i = 0; i < n_camera; i++)
    {
        all_params.push_back(Params(node["cameras"][i]));
        all_radius.push_back(node["cameras"][i]["radius"].as<double>());
        all_n_d.push_back(node["cameras"][i]["n_d"].as<double>());
        all_modes.push_back(projection_mode(node["cameras"][i]));

        all_ext.push_back(calExtrinsic(i, all_targets[i]));
    }
    vector<se3> extrinsics;
    vector<se3> dest = all_ext[0];
    vector<bool> success;
    int n_scene = dest.size();

    for (int i = 1; i < n_camera; i++)
    {
        // if (details && save_results)
        // {
        //     writeFile << "camera0to" + to_string(i) + "\n";
        // }
        vector<se3> origin = all_ext[i];
        se3 mean_rel;
        int count = 0;
        for (int j = 0; j < n_scene; j++)
        {
            bool both_valid = all_targets[i][j].first && all_targets[0][j].first;
            se3 s_o2d;
            if (both_valid)
            {
                Eigen::Matrix4d T_o2d = LieAlgebra::to_SE3(dest[j]) * LieAlgebra::to_SE3(origin[j]).inverse();
                s_o2d = LieAlgebra::to_se3(T_o2d);

                // if (details && save_results)
                //     writeFile << to_string(j) + "scene:\t" + s_o2d.to_string() + "\n";

                mean_rel.rot += s_o2d.rot;
                mean_rel.trans += s_o2d.trans;
                count++;
            }
            // else if (details && save_results)
            //     writeFile << to_string(j) + "scene:\tfail\n";
        }
        if (count > 0)
        {
            mean_rel.rot = mean_rel.rot / count;
            mean_rel.trans = mean_rel.trans / count;
            extrinsics.push_back(mean_rel);
            success.push_back(true);
        }
        else
        {
            extrinsics.push_back(se3());
            success.push_back(false);
        }
    }

    stereo_calibrator.calibrate(all_targets, dest, extrinsics, all_params, all_radius, all_n_d, all_modes, full_optimize);
    for(int i=0;i<all_params.size();i++){
        string intrinsic_path = results_dir + "camera"+ to_string(i)+"_intrinsic.yaml";
        std::ofstream intrinsicFile(intrinsic_path.data());
        Params final_params = all_params[i];
        YAML::Node camera_node = node["cameras"][i];
        if (!intrinsicFile.is_open()) {
            cout << "Unable to open file " << intrinsic_path << endl;
            continue;
        }
        intrinsicFile<<"img_dir: \""<<camera_node["img_dir"].as<string>() <<"\"\n";  
        intrinsicFile<<"n_d: "<<camera_node["n_d"].as<int>() <<"\n";  
        intrinsicFile<<"radius: " << camera_node["radius"].as<double>() << "\n";
        intrinsicFile<<"distance: " << camera_node["distance"].as<double>() << "\n";

        intrinsicFile<<"fx: " << final_params.K[0] << "\n";
        intrinsicFile<<"fy: " << final_params.K[1]<< "\n";
        intrinsicFile<<"cx: " << final_params.K[2] << "\n";
        intrinsicFile<<"cy: " << final_params.K[3] << "\n";
        intrinsicFile<<"skew: " << final_params.K[4] << "\n";

        intrinsicFile<<"d1: " << final_params.d[0] << "\n";
        intrinsicFile<<"d2: " << final_params.d[1] << "\n";
        intrinsicFile<<"d3: " << final_params.d[2] << "\n";
        intrinsicFile<<"d4: " << final_params.d[3] << "\n";

        intrinsicFile<<"sfx: " << final_params.s_K[0] << "\n";
        intrinsicFile<<"sfy: " << final_params.s_K[1] << "\n";
        intrinsicFile<<"scx: " << final_params.s_K[2] << "\n";
        intrinsicFile<<"scy: " << final_params.s_K[3] << "\n";

        intrinsicFile<<"sd1: " << final_params.s_d[0] << "\n";
        intrinsicFile<<"sd2: " << final_params.s_d[1] << "\n";
        intrinsicFile<<"sd3: " << final_params.s_d[2] << "\n";
        intrinsicFile<<"sd4: " << final_params.s_d[3] << "\n";

        intrinsicFile.close();
    }

    string pose_path = results_dir + "relative_camera_poses.txt";
    std::ofstream writeFile(pose_path.data());
    bool save_results = writeFile.is_open();
    string header = "Relative poses described in camera0 coordinates (p_0 = T_i^0 p_i)\n";
    cout << header;
    if (writeFile.is_open())
    {
        writeFile << header;
        writeFile << "r_x\t\tr_y\t\tr_z\t\tt_x\t\tt_y\t\tt_z\n";
    }

    relative_poses.clear();
    tabulate::Table table;
    table.add_row({"Camera Pair","r_x","r_y","r_z","t_x","t_y","t_z"});
    string fail_icon = "---";

    for (int i = 0; i < n_camera - 1; i++)
    {
        se3 E = extrinsics[i];
        relative_poses.push_back(success[i] ? vector<double>{E.rot[0], E.rot[1], E.rot[2], E.trans[0], E.trans[1], E.trans[2]} : vector<double>());
        string message = "T_" + to_string(i + 1) +"^"+ ": fail\n";
        if (success[i])
        {
            message = "T_" + to_string(i + 1) +"^"+ ":\t" + E.to_string() + "\n";
            table.add_row({"T_" + to_string(i + 1) +"^", to_stringf(E.rot[0], 4), to_stringf(E.rot[1], 4), to_stringf(E.rot[2], 4), to_stringf(E.trans[0], 4), to_stringf(E.trans[1], 4), to_stringf(E.trans[2], 4)});
        }
        else table.add_row({"T_" + to_string(i + 1) +"^", "fail", fail_icon, fail_icon, fail_icon, fail_icon, fail_icon});

        if (writeFile.is_open())
        {
            writeFile << message;
        }
    }
    cout<<table <<endl;
    writeFile.close();
    cout << "Extrinsic calibration result is saved at :" << results_dir << endl;
    
}

#endif