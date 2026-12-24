#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "mono.hpp"
#include "stereo.hpp"

namespace py = pybind11;

void mono_calibration_py(const std::string& config_path) {
    YAML::Node node = YAML::LoadFile(config_path);
    MonoCalibration mono_calibrator;
    mono_calibrator.mono_calibration(node);
}

void stereo_calibration_py(const std::string& config_path) {
    YAML::Node node = YAML::LoadFile(config_path);
    StereoCalibration stereo_calibrator;
    stereo_calibrator.stereo_calibration(node);
}

// jpeg bytes of an image, scaled down to max_width
py::bytes thumbnail_py(const std::string& path, int max_width) {
    std::vector<uchar> buffer;
    {
        py::gil_scoped_release release;
        cv::Mat img = cv::imread(path, cv::IMREAD_COLOR);
        if (img.empty()) throw std::runtime_error("Unable to read " + path);
        if (img.cols > max_width) {
            cv::Size size(max_width, std::max(1, cvRound((double)img.rows * max_width / img.cols)));
            cv::resize(img, img, size, 0, 0, cv::INTER_AREA);
        }
        cv::imencode(".jpg", img, buffer);
    }
    return py::bytes(reinterpret_cast<const char*>(buffer.data()), buffer.size());
}

PYBIND11_MODULE(pydiscocal, m) {
    m.doc() = "Python binding for Discocal";
    m.def("mono_calibration", &mono_calibration_py, "A function to calibrate mono camera");
    // the same calibration in two steps; the GIL is released so that a python server stays responsive
    py::class_<ImageDetection>(m, "ImageDetection")
        .def_readonly("image_path", &ImageDetection::image_path)
        .def_readonly("result_path", &ImageDetection::result_path)
        .def_readonly("detected", &ImageDetection::detected);
    py::class_<MonoCalibration>(m, "MonoCalibration")
        .def(py::init<>())
        .def("detect", [](MonoCalibration& self, const std::string& config_path) { self.detect(YAML::LoadFile(config_path)); },
             py::arg("config_path"), py::call_guard<py::gil_scoped_release>())
        .def("calibrate", &MonoCalibration::calibrate, py::arg("excluded") = std::vector<int>(), py::call_guard<py::gil_scoped_release>())
        .def_property_readonly("detections", &MonoCalibration::get_detections)
        .def_property_readonly("results_path", &MonoCalibration::get_results_path);
    m.def("stereo_calibration", &stereo_calibration_py, "A function to calibrate stereo camera");
    py::class_<StereoCalibration>(m, "StereoCalibration")
        .def(py::init<>())
        .def("detect", [](StereoCalibration& self, const std::string& config_path) { self.detect(YAML::LoadFile(config_path)); },
             py::arg("config_path"), py::call_guard<py::gil_scoped_release>())
        .def("calibrate", &StereoCalibration::calibrate, py::arg("excluded") = std::vector<std::pair<int, int>>(),
             py::call_guard<py::gil_scoped_release>())
        .def_property_readonly("detections", &StereoCalibration::get_detections)
        .def_property_readonly("results_path", &StereoCalibration::get_results_path)
        .def_property_readonly("relative_poses", &StereoCalibration::get_relative_poses);
    m.def("thumbnail", &thumbnail_py, py::arg("path"), py::arg("max_width"), "Small jpeg version of an image");
}