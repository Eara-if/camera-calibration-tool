#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
namespace calibration {
enum class Lens { Pinhole, Fisheye };
inline constexpr double projectSquareMm = 23.0;
inline constexpr double defaultBalance = 1.0;
inline cv::Size projectBoard() { return {9, 6}; }

struct ImageRecord {
    std::string path;
    cv::Size size;
    std::vector<cv::Point2f> corners;
    bool detected = false, enabled = true, outlier = false;
    double error = -1;
    std::string method = "failed";
};
struct CalibrationResult {
    cv::Size size, board;
    double square = 1, average = 0, rms = 0;
    cv::Mat K, D;
    std::vector<cv::Vec3d> rotations, translations;
    std::vector<double> errors;
    std::vector<int> indices;
};
struct CoverageResult {
    cv::Mat counts, heatmap;
    double coverage = 0;
    std::vector<std::string> warnings;
};
} // namespace calibration
