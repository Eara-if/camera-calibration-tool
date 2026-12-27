#pragma once
#include "member_c.hpp"

namespace pinhole {
struct ErrorCalculator {
    static double viewRms(const std::vector<cv::Point2f>& observed,
                          const std::vector<cv::Point2d>& projected);
};

struct PinholeCalibrator {
    static fish::CalibrationResult fit(std::vector<fish::ImageRecord>& images,
                                       cv::Size board, double square);
    static cv::Mat rectify(const cv::Mat& src, const fish::CalibrationResult& result);
};
}
