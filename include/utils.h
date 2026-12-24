#ifndef __UTILS_H__
#define __UTILS_H__

#include <yaml-cpp/yaml.h>
#include <tabulate/table.hpp>
#include <filesystem>
#include <iostream>

static void print_process(int count, int MAX, std::string prefix = ""){
    const char bar = '='; // 프로그레스바 문자  
	const char blank = ' '; // 비어있는 프로그레스바 문자  
	// const int MAX = 20; // 프로그레스바 길이  
	int i; // 반복문 전용 변수  
	int bar_count; // 프로그레스바 갯수 저장 변수  
	float percent; // 퍼센트 저장 변수  
    printf("\r%s%d/%d [", prefix.c_str(),count, MAX); // 진행 상태 출력  
    percent = (float)count/MAX*100; // 퍼센트 계산  
    bar_count = count; // 프로그레스바 갯수 계산  
    for(i=0; i<MAX; i++) { // LEN길이의 프로그레스바 출력  
        if(bar_count > i) { // 프로그레스바 길이보다 i가 작으면 
            printf("%c", bar);
        } else { // i가 더 커지면  
            printf("%c", blank);
        }
    }
    printf("] %0.2f%%", percent); // 퍼센트 출력  
    // std::cout<<std::flush;
    std::cout<<std::endl;
}

static void mkdir( const std::string &path ) {
    std::filesystem::path p( path );

    if ( std::filesystem::is_directory( p ) )
        return;

    std::filesystem::create_directories( p );
}

class OutofRangeError: public std::exception{
    public:
        const char* what(){
            return "Value exceed the range";
        }
};
class YamlfileError: public std::exception{
    public:
        const char* what(){
            return "Wrong yaml field";
        }
};
class LackOfImageError: public std::exception{
    public:
        const char* what(){
            return "Total number of images is too small. Correct more images";
        }
};
template <typename T>
static std::vector<T> split(std::string str, char Delimiter) {
    std::istringstream iss(str);
    std::string buffer;

    std::vector<T> result;

    while (std::getline(iss, buffer, Delimiter)) {
        std::stringstream value(buffer);
        T d;
        value >> d;
        result.push_back(d);
    }

    return result;
}

static std::string to_stringf(double value, int pos)
{   
    double r_value = round(value*pow(10, pos))/ (pow(10,pos)+0.0);
    std::string num = std::to_string(r_value);
	return num.substr(0, num.find('.') + pos + 1);
}

struct Shape{
    double x, y;
    double m00, m10, m01, m20, m11, m02;
    double Kxx, Kxy, Kyy;
    int_least32_t n;
    int ks;
    int bs;
    Shape(double _cx, double _cy, double _area){
        x = _cx;
        y = _cy;
        m00 = _area;
        m10 = m00*x;
        m01 = m00*y;
        m20= _area/(4*M_PI);
        m11=0;
        m02=_area/(4*M_PI);
        Kxx=0;
        Kxy=0;
        Kyy=0;
        n=0;
    }
    Shape(int _n, double _m00, double _m10, double _m01, double _m20, double _m11, double _m02, double _Kxx=0, double _Kxy=0, double _Kyy=0){
        n  = _n;
        m00= _m00;
        m10= _m10;
        m01= _m01;
        m20= _m20;
        m11= _m11;
        m02= _m02;
        Kxx = _Kxx;
        Kxy = _Kxy;
        Kyy = _Kyy;

        x = m10/m00;
        y = m01/m00;
    }
    double uncertainty(){
        // double det = Kxx*Kyy-Kxy*Kxy;
        // double unc = 0.5*(log(2*M_PI*det)+1.0);

        double unc = sqrt((Kxx + Kyy)*2.0);
        return unc;
    }
    std::string to_string(){
        std::string str = std::to_string(x) + "\t"+std::to_string(y) + "\t"+std::to_string(Kxx) + "\t"+std::to_string(Kxy) + "\t"+std::to_string(Kyy);
        return str;
    }
};

typedef std::pair<bool, std::vector<Shape>> Target;

struct Params{
    
    // double fx;
    // double fy;
    // double cx;
    // double cy;
    // double skew;
    double K[5];
    double d[4];
    // double radius;
    // double s_fx;
    // double s_fy;
    // double s_cx;
    // double s_cy;
    // double s_skew;
    double s_K[5];
    double s_d[4];

    double& fx()   { return K[0]; }
    double& fy()   { return K[1]; }
    double& cx()   { return K[2]; }
    double& cy()   { return K[3]; }
    double& skew() { return K[4]; }
    const double& fx() const   { return K[0]; }
    const double& fy() const   { return K[1]; }
    const double& cx() const   { return K[2]; }
    const double& cy() const   { return K[3]; }
    const double& skew() const { return K[4]; }


    double& s_fx()   { return s_K[0]; }
    double& s_fy()   { return s_K[1]; }
    double& s_cx()   { return s_K[2]; }
    double& s_cy()   { return s_K[3]; }
    double& s_skew() { return s_K[4]; }
    const double& s_fx() const   { return s_K[0]; }
    const double& s_fy() const   { return s_K[1]; }
    const double& s_cx() const   { return s_K[2]; }
    const double& s_cy() const   { return s_K[3]; }
    const double& s_skew() const { return s_K[4]; }
    // double s_radius;

    Params(double _fx=0, double _fy=0, double _cx=0, double _cy=0, double _skew=0, double _d1=0, double _d2=0, double _d3=0, double _d4=0){
        K[0] = _fx;
        K[1] = _fy;
        K[2] = _cx;
        K[3] = _cy;
        K[4] = _skew;
        d[0] = _d1;
        d[1] = _d2;
        d[2] = _d3;
        d[3] = _d4;
        // radius = _radius;
        initialize_unc();
    }
    Params(YAML::Node camera_node){
        K[0] = camera_node["fx"].as<double>();
        K[1] = camera_node["fy"].as<double>();
        K[2] = camera_node["cx"].as<double>();
        K[3] = camera_node["cy"].as<double>();
        K[4] = camera_node["skew"].as<double>();

        d[0] = camera_node["d1"].as<double>();
        d[1] = camera_node["d2"].as<double>();
        d[2] = camera_node["d3"].as<double>();
        d[3] = camera_node["d4"].as<double>();
        initialize_unc();
    }
    void update_unc(std::array<double,9> params_cov){
        s_K[0] = params_cov[0];
        s_K[1] = params_cov[1];
        s_K[2] = params_cov[2];
        s_K[3] = params_cov[3];
        s_K[4] = params_cov[4];

        s_d[0] = params_cov[5];
        s_d[1] = params_cov[6];
        s_d[2] = params_cov[7];
        s_d[3] = params_cov[8];
    }
    void initialize_unc(){
        std::array<double,9> params_cov{0,};
        update_unc(params_cov);
    }
    int get_precision(double s){
        int max_precision =0;
        int min_precision = -4;
        for(int i =max_precision; i>=min_precision;i--){
            double mod= pow(10, i);
            int v = floor(s/mod);
            if(v!=0){
                return -i;
            }
        }
        return 4;
    }
    std::string sigma3(double x, double s_x){
        int n = get_precision(s_x);
        int toralance = 3;
        return to_stringf(x,n)+"\u00B1"+to_stringf(toralance*s_x,n+1);
    }
    std::string to_string(){
        std::string str = "fx\tfy\tcx\tcy\tskew\td1\td2\td3\td4\n"
        +std::to_string(K[0]) + "\t"+std::to_string(K[1]) + "\t"+std::to_string(K[2]) + "\t"+std::to_string(K[3]) + "\t"+std::to_string(K[4]) 
        + "\t"+std::to_string(d[0]) + "\t"+std::to_string(d[1]) + "\t"+std::to_string(d[2]) + "\t"+std::to_string(d[3]);
        return str;
    }
    tabulate::Table to_table(bool only_intrinsic = false,  bool details = false){
        tabulate::Table table;
        int toralance = 2;
        if(only_intrinsic){
            table.add_row({"Parameter","fx", "fy", "cx","cy","skew"});
            table.add_row({
                "mean", to_stringf(K[0], 2), to_stringf(K[1], 2), to_stringf(K[2], 2),to_stringf(K[3], 2),to_stringf(K[4], 2)
            });
        }
        else{
            table.add_row({"Parameter","fx", "fy", "cx","cy","skew","d1","d2","d3","d4"});
            table.add_row({ "mean",to_stringf(K[0], 2), to_stringf(K[1], 2), to_stringf(K[2], 2), to_stringf(K[3], 2),to_stringf(K[4], 2),
            to_stringf(d[0], 3), to_stringf(d[1], 3),to_stringf(d[2], 3),to_stringf(d[3], 4)
            });
            if(details){
                table.add_row({ "2sigma",to_stringf(toralance*s_K[0], 3), to_stringf(toralance*s_K[1], 3),to_stringf(toralance*s_K[2], 3), to_stringf(toralance*s_K[3], 3),to_stringf(toralance*s_K[4], 3),
                   to_stringf(toralance*s_d[0], 4), to_stringf(toralance*s_d[1], 4),to_stringf(toralance*s_d[2], 4),to_stringf(toralance*s_d[3], 5)
                });
                // table.add_row({ sigma3(fx, s_fx), sigma3(fy, s_fy), sigma3(cx, s_cx),sigma3(cy, s_cy),sigma3(skew, s_skew),
                // sigma3(d[0],s_d[0]), sigma3(d[1],s_d[1]), sigma3(d[2],s_d[2]), sigma3(d[3],s_d[3]), sigma3(radius,s_radius)});
            }
        }
        
        
        return table;
    }
};

struct Point{
    double x;
    double y;
    Point(double _x, double _y) : x(_x), y(_y){};
};

static bool endsWith(std::string const &str, std::string const &suffix) {
    if (str.length() < suffix.length()) {
        return false;
    }
    return str.compare(str.length() - suffix.length(), suffix.length(), suffix) == 0;
}

static std::vector<int> sorted_random_sampling(int range, int n, unsigned int seed=(unsigned int)time(NULL) ){
    if(range<n){
        throw OutofRangeError();
    }
    std::vector<bool> data(range);
    fill(data.begin(),data.end(), true);

    std::vector<int> sampledData;
    srand(seed);
    while(n>0){
        int num =rand()%range;
        if(data[num]){
            sampledData.push_back(num);
            data[num]=false;
            n--;
        }
    }
    sort(sampledData.begin(), sampledData.end());
    return sampledData;
}

static double cdf(double x)
{
    // constants
    double a1 =  0.254829592;
    double a2 = -0.284496736;
    double a3 =  1.421413741;
    double a4 = -1.453152027;
    double a5 =  1.061405429;
    double p  =  0.3275911;

    // Save the sign of x
    int sign = 1;
    if (x < 0)
        sign = -1;
    x = fabs(x)/sqrt(2.0);

    // A&S formula 7.1.26
    double t = 1.0/(1.0 + p*x);
    double y = 1.0 - (((((a5*t + a4)*t) + a3)*t + a2)*t + a1)*t*exp(-x*x);

    return 0.5*(1.0 + sign*y);
}

static bool check_img_path(std::string path){
    bool check=false;
    check = path.find(".png") != std::string::npos || path.find(".PNG") != std::string::npos \
    || path.find(".jpeg") != std::string::npos || path.find(".JPEG") != std::string::npos \
    || path.find(".jpg") != std::string::npos || path.find(".JPG") != std::string::npos ;
    return check;
}

#endif