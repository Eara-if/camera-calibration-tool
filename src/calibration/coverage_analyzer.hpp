#pragma once
#include "types.hpp"
namespace calibration {
struct CoverageAnalyzer {
    static CoverageResult analyze(const std::vector<ImageRecord> &, cv::Size);
};
} // namespace calibration
