#include "pinhole_calibrator.hpp"
#include "calibration_utils.hpp"
#include <cmath>

namespace calibration {
CalibrationResult PinholeCalibrator::fit(std::vector<ImageRecord> &images, cv::Size board,
                                         double square) {
    auto result = prepare(images, board, square);
    std::vector<std::vector<cv::Point2f>> views;
    for (int i : result.indices)
        views.push_back(images[i].corners);
    auto grid = boardPoints<cv::Point3f>(board, square);
    std::vector<std::vector<cv::Point3f>> objects(views.size(), grid);
    const double solverRms = cv::calibrateCamera(objects, views, result.size, result.K, result.D,
                                                 result.rotations, result.translations);
    if (!std::isfinite(solverRms) || !cv::checkRange(result.K) || !cv::checkRange(result.D))
        throw std::runtime_error("Invalid camera parameters");
    const std::vector<cv::Point3d> grid64(grid.begin(), grid.end());
    for (size_t j = 0; j < views.size(); ++j) {
        std::vector<cv::Point2d> projected;
        cv::projectPoints(grid64, result.rotations[j], result.translations[j], result.K, result.D,
                          projected);
        result.errors.push_back(ErrorCalculator::viewRms(views[j], projected));
    }
    finish(result, images, solverRms);
    return result;
}

cv::Mat PinholeCalibrator::rectify(const cv::Mat &src, const CalibrationResult &result) {
    if (src.empty() || src.size() != result.size)
        throw std::invalid_argument("Expected an image matching the calibration resolution");
    cv::Mat corrected;
    cv::undistort(src, corrected, result.K, result.D);
    return corrected;
}
} // namespace calibration
