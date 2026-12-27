#include "pinhole_calibrator.hpp"
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace pinhole {
double ErrorCalculator::viewRms(const std::vector<cv::Point2f>& observed,
                                const std::vector<cv::Point2d>& projected) {
    if (observed.empty() || observed.size() != projected.size())
        throw std::invalid_argument("Expected matching nonempty point sets");
    double sum = 0;
    for (size_t i = 0; i < observed.size(); ++i) {
        const auto delta = cv::Point2d(observed[i]) - projected[i];
        sum += delta.dot(delta);
    }
    if (!std::isfinite(sum)) throw std::runtime_error("Nonfinite projection error");
    return std::sqrt(sum / observed.size());
}

fish::CalibrationResult PinholeCalibrator::fit(std::vector<fish::ImageRecord>& images,
                                              cv::Size board, double square) {
    if (board.width < 3 || board.height < 3 || !std::isfinite(square) || square <= 0)
        throw std::invalid_argument("Invalid board dimensions or square size");
    fish::CalibrationResult result;
    result.board = board;
    result.square = square;
    std::vector<std::vector<cv::Point2f>> views;
    for (size_t i = 0; i < images.size(); ++i) {
        const auto& image = images[i];
        if (!image.detected || !image.enabled) continue;
        if (views.empty()) result.size = image.size;
        if (image.size.empty() || image.size != result.size ||
            image.corners.size() != size_t(board.width) * board.height ||
            !cv::checkRange(cv::Mat(image.corners)))
            throw std::invalid_argument("Invalid size or corner data: " + image.path);
        views.push_back(image.corners);
        result.indices.push_back(static_cast<int>(i));
    }
    if (views.size() < 3) throw std::invalid_argument("Need at least three full boards");
    std::vector<cv::Point3f> grid;
    for (int y = 0; y < board.height; ++y)
        for (int x = 0; x < board.width; ++x)
            grid.emplace_back(x * square, y * square, 0);
    std::vector<std::vector<cv::Point3f>> objects(views.size(), grid);
    const double solverRms = cv::calibrateCamera(objects, views, result.size, result.K,
        result.D, result.rotations, result.translations);
    if (!std::isfinite(solverRms) || !cv::checkRange(result.K) || !cv::checkRange(result.D))
        throw std::runtime_error("Invalid camera parameters");
    const std::vector<cv::Point3d> grid64(grid.begin(), grid.end());
    for (size_t j = 0; j < views.size(); ++j) {
        std::vector<cv::Point2d> projected;
        cv::projectPoints(grid64, result.rotations[j], result.translations[j],
                          result.K, result.D, projected);
        result.errors.push_back(ErrorCalculator::viewRms(views[j], projected));
    }
    // Each accepted image contains exactly one complete board of the same size.
    result.rms = std::sqrt(std::inner_product(result.errors.begin(), result.errors.end(),
                           result.errors.begin(), 0.0) / views.size());
    result.average = std::accumulate(result.errors.begin(), result.errors.end(), 0.0) / views.size();
    if (std::abs(result.rms - solverRms) > 1e-6 * (1 + solverRms))
        throw std::runtime_error("Reprojected RMS differs from calibration RMS");
    for (auto& image : images) image.error = -1;
    for (size_t j = 0; j < views.size(); ++j)
        images[result.indices[j]].error = result.errors[j];
    return result;
}

cv::Mat PinholeCalibrator::rectify(const cv::Mat& src, const fish::CalibrationResult& result) {
    if (src.empty() || src.size() != result.size)
        throw std::invalid_argument("Expected an image matching the calibration resolution");
    cv::Mat corrected;
    cv::undistort(src, corrected, result.K, result.D);
    return corrected;
}
}
