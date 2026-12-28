#pragma once
#include "types.hpp"
namespace calibration {
struct FisheyeCalibrator {
    static CalibrationResult fit(std::vector<ImageRecord> &, cv::Size board, double square);
    static cv::Mat rectify(const cv::Mat &, const CalibrationResult &, double balance);
};
} // namespace calibration
