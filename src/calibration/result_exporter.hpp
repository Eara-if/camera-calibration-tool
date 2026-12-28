#pragma once
#include "outlier_detector.hpp"

namespace calibration {
enum class Format { Json, Yaml };
enum class Unit { Millimeters, Squares };

struct Demo {
    std::string path;
    double offsetPx, baselineRms, initialRms;
    int initialViews;
    std::optional<double> initialThreshold;
    bool refit;
};

struct ResultExporter {
    static std::string serialize(Lens model, Unit unit, const CalibrationResult &result,
                                 const CoverageResult &coverage, const std::vector<ImageRecord> &images,
                                 const OutlierReport &report, Format format, const Demo *demo = nullptr);
    static void save(const std::filesystem::path &file, const std::string &data);
};
} // namespace calibration
