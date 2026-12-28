#pragma once
#include "types.hpp"

namespace calibration {
struct CornerDetector {
    static void detect(const cv::Mat &gray, cv::Size board, Lens model, ImageRecord &image);
};
} // namespace calibration
