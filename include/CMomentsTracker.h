#ifndef __CMOMENTSTRACKER_H__
#define __CMOMENTSTRACKER_H__

#include <vector>
#include <array>
#include <iostream>
#include "math.h"
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include "utils.h"
using namespace std;


class MomentsTrackerError: public std::exception{
    public:
        const char* what(){
            return "Value exceed the range";
        }
};

class MomentsTracker
{
private:
    /* data */
    int max_dim, max_n, comb_max;
    vector<vector<int>> comb_buffer;
    vector<vector<double>> moment_buffer;
    void init();
    double _M_2i2j(int i, int j);
    double C0n(int n, vector<double> ds);
    double C1n(int n, vector<double> ds);
    double nCr(int i, int j);
    double I_2i2j(int i, int j);
    double M_2i2j(int i, int j);
    double M_2i2j(int i, int j, double a, double b);
    array<double ,3> intSn(int n,double a, double b, double tx, double ty,double alpha);
    // scalar-generic (double or ceres::Jet) versions of C0n / C1n
    template <typename T> T C0n(int n, const array<T, 5>& ds) const;
    template <typename T> T C1n(int n, const array<T, 5>& ds) const;
    

public:
    MomentsTracker(int dim);
    MomentsTracker();
    ~MomentsTracker();


    Point ne2dp(Eigen::Matrix3d Q, vector<double> ds);

    // Same quantity as ne2dp (centre of the distorted ellipse), without the eigen-decomposition of the
    // conic: the ellipse is written as p = t + L*u (u in the unit disk) with the Cholesky factor L of its
    // shape matrix instead of rotation(alpha)*diag(m0, m1). L is a smooth function of the conic also when
    // the conic is a circle, so this can be differentiated automatically everywhere (alpha cannot).
    // T is double or ceres::Jet.
    template <typename T>
    array<T, 2> ne2dp_direct(const Eigen::Matrix<T, 3, 3>& Q, const array<T, 5>& ds) const;
    // Projection mode 0 in pixels. fcs = [fx, fy, cx, cy, skew], dist = [d1, d2, d3, d4].
    template <typename T>
    array<T, 2> project_circle(double wx, double wy, double r, const T* fcs, const T* dist, const Eigen::Matrix<T, 3, 3>& E) const;
    Point wc2dp_Numerical(Eigen::Matrix3d Cw,Eigen::Matrix3d H, vector<double> ds,int total_iter=1600);
    Point ne2dp_Numerical(Eigen::Matrix3d Q, vector<double> ds);

     // 0: moments, 1: conic, 2: points, 3: ne2dp_Numerical, 4: wc2dp_Numerical
    Point project(double wx, double wy, double r,Params intrinsic, Eigen::Matrix3d E, int mode, bool toImage = true);
    array<double, 5> ellipse2array(Eigen::Matrix3d Q);
    Point distort_Point(Point pn, vector<double> ds);
};


template <typename T>
T MomentsTracker::C0n(int n, const array<T, 5>& ds) const{
    T result = T(0.);
    for(int i=max(0,n-max_dim);i<min(n,max_dim)+1;i++){
        result+= double(2*i+1)*ds[i]*ds[n-i];
    }
    return result;
}

template <typename T>
T MomentsTracker::C1n(int n, const array<T, 5>& ds) const{
    T result = T(0.);
    for(int i=max(0,n-max_dim*2);i<min(n,max_dim)+1;i++){
        T temp = T(0.);
        for(int j=max(0,n-i-max_dim); j<min(n-i,max_dim)+1;j++){
            temp+= ds[j]*ds[n-i-j];
        }
        result+= double(2*i+1)*ds[i]*temp;
    }
    return result;
}

template <typename T>
array<T, 2> MomentsTracker::ne2dp_direct(const Eigen::Matrix<T, 3, 3>& Q, const array<T, 5>& ds) const{
    /*
    input: ellipse in normal plane and distortion parameter
    output: center point of region of distorted ellipse (same as ne2dp)

    s = |p|^2 = |t + L*u|^2 is a quadratic polynomial in (u1, u2). s^n is built by repeated polynomial
    products and integrated term by term with the unit-disk moments M_2i2j(i,j) = E[u1^(2i) u2^(2j)];
    monomials with an odd exponent integrate to zero.
    */
    using std::sqrt;
    const T a=Q(0,0), b=Q(0,1), c=Q(1,1), d=Q(0,2), e=Q(1,2);
    const T det_Q33 = a*c-b*b;
    const T tx = (-c*d+b*e)/det_Q33;
    const T ty = (b*d-a*e)/det_Q33;
    // shape matrix S = k*[[a,b],[b,c]]^-1 with k = -det(Q)/det_Q33:  (p-t)^T S^-1 (p-t) <= 1
    const T g = -Q.determinant()/(det_Q33*det_Q33);
    const T Sxx = g*c, Sxy = -g*b, Syy = g*a;
    // S = L*L^T, L = [[l11, 0], [l21, l22]]
    const T l11 = sqrt(Sxx);
    const T l21 = Sxy/l11;
    const T l22 = sqrt(Syy-l21*l21);
    // s = s00 + s10*u1 + s01*u2 + s20*u1^2 + s11*u1*u2 + s02*u2^2
    const T s00 = tx*tx+ty*ty;
    const T s10 = T(2.0)*(tx*l11+ty*l21);
    const T s01 = T(2.0)*ty*l22;
    const T s20 = l11*l11+l21*l21;
    const T s11 = T(2.0)*l21*l22;
    const T s02 = l22*l22;

    const int N = max_n;
    const int D = 2*N+1;
    // P[p*D+q]: coefficient of u1^p * u2^q in s^n
    vector<T> P(D*D, T(0.)), P_next(D*D, T(0.));
    P[0] = T(1.0);
    T A_d = T(0.); // =Ad/An
    T x_d = T(0.);
    T y_d = T(0.);
    for(int n=0;n<N+1;n++){
        // E0 = E[s^n], E1 = E[s^n * u1], E2 = E[s^n * u2]
        T E0 = T(0.), E1 = T(0.), E2 = T(0.);
        for(int i=0;i<n+1;i++){
            for(int j=0;j<n-i+1;j++){
                const double M = moment_buffer[i][j];
                E0 += M*P[(2*i)*D+2*j];
                if(i>0) E1 += M*P[(2*i-1)*D+2*j];
                if(j>0) E2 += M*P[(2*i)*D+2*j-1];
            }
        }
        const T c_0n = C0n(n,ds);
        const T c_1n = C1n(n,ds);
        A_d += c_0n*E0;
        x_d += c_1n*(tx*E0+l11*E1);
        y_d += c_1n*(ty*E0+l21*E1+l22*E2);
        if(n==N) break;

        // s^(n+1) = s^n * s
        for(int p=0;p<2*n+3;p++){
            for(int q=0;q<2*n+3-p;q++) P_next[p*D+q] = T(0.);
        }
        for(int p=0;p<2*n+1;p++){
            for(int q=0;q<2*n+1-p;q++){
                const T& coeff = P[p*D+q];
                P_next[p*D+q] += coeff*s00;
                P_next[(p+1)*D+q] += coeff*s10;
                P_next[p*D+q+1] += coeff*s01;
                P_next[(p+2)*D+q] += coeff*s20;
                P_next[(p+1)*D+q+1] += coeff*s11;
                P_next[p*D+q+2] += coeff*s02;
            }
        }
        P.swap(P_next);
    }
    return {x_d/A_d, y_d/A_d};
}

template <typename T>
array<T, 2> MomentsTracker::project_circle(double wx, double wy, double r, const T* fcs, const T* dist, const Eigen::Matrix<T, 3, 3>& E) const{
    Eigen::Matrix3d Cw;
    Cw <<   1.0, 0.0, -wx,
            0.0, 1.0, -wy,
            -wx, -wy, wx*wx+wy*wy-r*r;
    const array<T, 5> ds = {T(1.0), dist[0], dist[1], dist[2], dist[3]};
    const Eigen::Matrix<T, 3, 3> E_inv = E.inverse();
    const Eigen::Matrix<T, 3, 3> Qn = E_inv.transpose()*Cw.cast<T>()*E_inv;
    const array<T, 2> dp = ne2dp_direct(Qn, ds);
    return {dp[0]*fcs[0]+dp[1]*fcs[4]+fcs[2], dp[1]*fcs[1]+fcs[3]};
}


#endif