#include "calibration_utils.hpp"
#include <cmath>
#include <numeric>

namespace calibration {
CalibrationResult prepare(const std::vector<ImageRecord> &images, cv::Size board, double square) {
    if (board.width < 3 || board.height < 3 || !std::isfinite(square) || square <= 0)
        throw std::invalid_argument("Invalid board dimensions or square size");
    CalibrationResult result;
    result.board = board;
    result.square = square;
    for (size_t i = 0; i < images.size(); ++i) {
        const auto &image = images[i];
        if (!image.detected || !image.enabled)
            continue;
        if (result.indices.empty())
            result.size = image.size;
        if (image.size.empty() || image.size != result.size ||
            image.corners.size() != size_t(board.width) * board.height ||
            !cv::checkRange(cv::Mat(image.corners)))
            throw std::invalid_argument("Invalid size or corner data: " + image.path);
        result.indices.push_back(static_cast<int>(i));
    }
    if (result.indices.size() < 3)
        throw std::invalid_argument("Need at least three full boards");
    return result;
}

double ErrorCalculator::viewRms(const std::vector<cv::Point2f> &observed,
                                const std::vector<cv::Point2d> &projected) {
    if (observed.empty() || observed.size() != projected.size())
        throw std::invalid_argument("Expected matching nonempty point sets");
    double sum = 0;
    for (size_t i = 0; i < observed.size(); ++i) {
        const auto delta = cv::Point2d(observed[i]) - projected[i];
        sum += delta.dot(delta);
    }
    if (!std::isfinite(sum))
        throw std::runtime_error("Nonfinite projection error");
    return std::sqrt(sum / observed.size());
}

void finish(CalibrationResult &result, std::vector<ImageRecord> &images, double solverRms) {
    const auto n = result.indices.size();
    if (!n || result.errors.size() != n || !std::isfinite(solverRms))
        throw std::runtime_error("Invalid calibration errors");
    // Each accepted image contains exactly one complete board of the same size.
    result.rms = std::sqrt(
        std::inner_product(result.errors.begin(), result.errors.end(), result.errors.begin(), 0.0) / n);
    result.average = std::accumulate(result.errors.begin(), result.errors.end(), 0.0) / n;
    if (std::abs(result.rms - solverRms) > 1e-6 * (1 + solverRms))
        throw std::runtime_error("Reprojected RMS differs from calibration RMS");
    for (auto &image : images) {
        image.error = -1;
        image.outlier = false;
    }
    for (size_t j = 0; j < n; ++j)
        images[result.indices[j]].error = result.errors[j];
}
} // namespace calibration
