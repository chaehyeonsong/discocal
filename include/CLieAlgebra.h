#ifndef __CLieAlgebra_H__
#define __CLieAlgebra_H__


#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <math.h>
#include <random>
#include <iostream>

class LieAlgebraError: public std::exception{
    public:
        const char* what(){
            return "LieAlgebra error";
        }
};
struct so3{
    Eigen::Vector3d w;
};
struct se3{
    Eigen::Vector3d rot;
    Eigen::Vector3d trans;
    se3(Eigen::Vector3d _rot, Eigen::Vector3d _trans) : rot(_rot), trans(_trans){};
    se3() : rot(Eigen::Vector3d::Zero()), trans(Eigen::Vector3d::Zero()){};
    std::string to_string(){
        std::string message = std::to_string(rot(0))+"\t"+std::to_string(rot(1))+"\t"+std::to_string(rot(2))+
        "\t"+std::to_string(trans(0))+"\t"+std::to_string(trans(1))+"\t"+std::to_string(trans(2));
        return message;
    }
};

using namespace std;

class LieAlgebra{
    public:
        // transformation between matrix form and screw vector fom
        static Eigen::Matrix3d randomE(Eigen::Vector3d standard, double delta);
        static Eigen::Vector3d to_so3(const Eigen::Matrix3d &R);
        static Eigen::Vector3d normalize_so3(const Eigen::Vector3d &_w);
        static Eigen::Matrix3d to_SO3(const Eigen::Vector3d &_w);
        static Eigen::Matrix3d to_E(se3 se3);
        // scalar-generic (double or ceres::Jet) version of to_E(se3(rot, trans))
        template <typename T>
        static Eigen::Matrix<T, 3, 3> to_E(const T* rot, const T* trans);
        static Eigen::Matrix4d to_SE3(se3 se3);
        static se3 to_se3(const Eigen::Matrix4d &T);
        static se3 to_se3(const Eigen::Matrix3d &E);
        static pair<double, double> dist(se3 a,se3 b);
        static se3 solveAXXB(const vector<pair<se3, se3>> &ABs);



    private:
        static Eigen::Vector3d random_vector(double min, double max);
        static Eigen::Matrix3d skew_symmetric_matrix(const Eigen::Vector3d &v);

};

template <typename T>
Eigen::Matrix<T, 3, 3> LieAlgebra::to_E(const T* rot, const T* trans){
    // Rodrigues formula. normalize_so3 is not needed here: it only shifts the angle by a multiple of
    // 2*pi, which gives the same rotation matrix.
    using std::sqrt; using std::sin; using std::cos;
    Eigen::Matrix<T, 3, 3> w_hat;
    w_hat << T(0.), -rot[2], rot[1],
            rot[2], T(0.), -rot[0],
            -rot[1], rot[0], T(0.);
    Eigen::Matrix<T, 3, 3> Rot = Eigen::Matrix<T, 3, 3>::Identity();
    const T theta2 = rot[0]*rot[0]+rot[1]*rot[1]+rot[2]*rot[2];
    if(theta2 > T(1e-30)){
        const T theta = sqrt(theta2);
        Rot += (sin(theta)/theta)*w_hat + ((T(1.0)-cos(theta))/theta2)*(w_hat*w_hat);
    }
    else{
        // first order, so that the derivative is defined at rot = 0
        Rot += w_hat;
    }
    Eigen::Matrix<T, 3, 3> E;
    E.col(0)= Rot.col(0);
    E.col(1)= Rot.col(1);
    E(0,2)= trans[0];
    E(1,2)= trans[1];
    E(2,2)= trans[2];
    return E;
}

#endif