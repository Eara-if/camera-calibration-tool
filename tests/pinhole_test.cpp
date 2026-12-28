#include "pinhole_calibrator.hpp"
#include "outlier_detector.hpp"
#include <cmath>
#include "calibration_utils.hpp"
using namespace calibration;
#include <stdexcept>

int main() {
    const std::vector<cv::Point2f> observed{{0, 0}, {0, 0}};
    const auto rms = ErrorCalculator::viewRms(observed, {{0, 0}, {3, 4}});
    if (std::abs(rms - std::sqrt(12.5)) > 1e-12)
        throw std::runtime_error("Incorrect RMS for known pixel offsets");

    const cv::Mat K = (cv::Mat_<double>(3, 3) << 800, 0, 320, 0, 810, 240, 0, 0, 1);
    std::vector<cv::Point3f> grid;
    for (int y = 0; y < 6; ++y)
        for (int x = 0; x < 9; ++x)
            grid.emplace_back(x * 23, y * 23, 0);
    std::vector<ImageRecord> images(7);
    for (int i = 0; i < 7; ++i) {
        auto &image = images[i];
        image.size = {640, 480};
        image.detected = i != 2;
        image.enabled = i != 4;
        image.error = 10;
        cv::projectPoints(grid, cv::Vec3d(.08 * i, -.24 + .05 * i, .03 * i),
                          cv::Vec3d(-80 + i, -60, 550 + 12 * i), K, cv::noArray(), image.corners);
    }
    const auto result = PinholeCalibrator::fit(images, {9, 6}, 23);
    if (result.indices != std::vector<int>{0, 1, 3, 5, 6} || images[2].error != -1 ||
        images[4].error != -1 || result.rms > .001 || cv::norm(K, result.K) > .1)
        throw std::runtime_error("Synthetic calibration or image mapping failed");

    // Inject a non-geometric corner displacement into one view.
    images[5].corners[0].x += 30;
    const auto noisy = PinholeCalibrator::fit(images, {9, 6}, 23);
    const auto flagged = OutlierDetector::evaluate(images, noisy);
    if (flagged.indices != std::vector<int>{5} || !images[5].enabled || !images[5].outlier)
        throw std::runtime_error("Expected a review flag at original index 5");
    images[5].enabled = false;
    const auto refit = PinholeCalibrator::fit(images, {9, 6}, 23);
    const auto small = OutlierDetector::evaluate(images, refit);
    if (small.thresholdPx || images[5].outlier || images[5].error != -1 || refit.rms >= noisy.rms)
        throw std::runtime_error("Confirmed exclusion or small-sample reset failed");

    images[5].enabled = true;
    auto tied = result;
    tied.errors.assign(5, 1.0);
    const auto equal = OutlierDetector::evaluate(images, tied);
    if (!equal.thresholdPx || !equal.indices.empty())
        throw std::runtime_error("Identical RMS values should have no outliers");
    tied.errors.back() = 2;
    if (OutlierDetector::evaluate(images, tied).indices != std::vector<int>{6})
        throw std::runtime_error("Missed isolated high RMS with zero MAD");
}
