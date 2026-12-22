#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
namespace fish {
struct ImageRecord {
    std::string path;
    cv::Size size;
    std::vector<cv::Point2f> corners;
    bool detected=false, enabled=true, outlier=false;
    double error=-1;
    std::string method="failed";
};
struct CalibrationResult {
    cv::Size size, board;
    double square=1, average=0, rms=0;
    cv::Mat K,D;
    std::vector<cv::Vec3d> rotations, translations;
    std::vector<double> errors;
    std::vector<int> indices;
};
struct CoverageResult {
    cv::Mat counts, heatmap;
    double coverage=0;
    std::vector<std::string> warnings;
};
struct FisheyeCalibrator {
    static CalibrationResult fit(std::vector<ImageRecord>&,cv::Size board,double square);
    static cv::Mat rectify(const cv::Mat&,const CalibrationResult&,double balance);
};
struct CoverageAnalyzer {
    static CoverageResult analyze(const std::vector<ImageRecord>&,cv::Size);
};
struct ResultExporter {
    static void save(const std::filesystem::path&,const CalibrationResult&,
                     const CoverageResult&,const std::vector<ImageRecord>&);
};
}
