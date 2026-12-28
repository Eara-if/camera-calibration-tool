#include "outlier_detector.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace calibration {
static double median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const auto mid = values.size() / 2;
    if (values.size() % 2)
        return values[mid];
    return values[mid - 1] + (values[mid] - values[mid - 1]) / 2;
}

OutlierReport OutlierDetector::evaluate(std::vector<ImageRecord> &images,
                                        const CalibrationResult &result) {
    if (result.indices.size() != result.errors.size())
        throw std::invalid_argument("Missing per-view errors");
    std::vector<bool> seen(images.size());
    for (size_t j = 0; j < result.indices.size(); ++j) {
        const int index = result.indices[j];
        if (index < 0 || size_t(index) >= images.size() || seen[index] || !images[index].enabled ||
            !images[index].detected || !std::isfinite(result.errors[j]) || result.errors[j] < 0)
            throw std::invalid_argument("Invalid fitted image index, status or RMS");
        seen[index] = true;
    }
    OutlierReport report;
    if (result.errors.size() >= 5) {
        const double center = median(result.errors);
        std::vector<double> distances;
        for (double error : result.errors)
            distances.push_back(std::abs(error - center));
        // The floor avoids flagging numerical noise when many RMS values coincide.
        report.thresholdPx = center + std::max(0.001, 3 * 1.4826 * median(distances));
        for (size_t j = 0; j < result.errors.size(); ++j)
            if (result.errors[j] > *report.thresholdPx)
                report.indices.push_back(result.indices[j]);
    }
    for (auto &image : images)
        image.outlier = false;
    for (int index : report.indices)
        images[index].outlier = true;
    return report;
}
} // namespace calibration
