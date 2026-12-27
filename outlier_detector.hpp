#pragma once
#include "member_c.hpp"
#include <optional>

namespace pinhole {
struct OutlierReport {
    std::optional<double> thresholdPx;
    std::vector<int> indices;
};

struct OutlierDetector {
    static OutlierReport evaluate(std::vector<fish::ImageRecord>& images,
                                  const fish::CalibrationResult& result);
};
}
