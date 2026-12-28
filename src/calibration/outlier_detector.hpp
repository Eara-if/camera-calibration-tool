#pragma once
#include "types.hpp"
#include <optional>

namespace calibration {
struct OutlierReport {
    std::optional<double> thresholdPx;
    std::vector<int> indices;
};

struct OutlierDetector {
    static OutlierReport evaluate(std::vector<ImageRecord> &images, const CalibrationResult &result);
};
} // namespace calibration
