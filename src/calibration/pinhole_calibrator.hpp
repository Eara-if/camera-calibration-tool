#pragma once
#include "types.hpp"

namespace calibration {
struct PinholeCalibrator {
    static CalibrationResult fit(std::vector<ImageRecord> &images, cv::Size board, double square);
    static cv::Mat rectify(const cv::Mat &src, const CalibrationResult &result);
};
} // namespace calibration
