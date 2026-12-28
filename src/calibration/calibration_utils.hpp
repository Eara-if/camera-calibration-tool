#pragma once
#include "types.hpp"
#include <stdexcept>

namespace calibration {
template <class Point> std::vector<Point> boardPoints(cv::Size board, double square) {
    std::vector<Point> grid;
    for (int row = 0; row < board.height; ++row)
        for (int col = 0; col < board.width; ++col)
            grid.emplace_back(col * square, row * square, 0);
    return grid;
}

CalibrationResult prepare(const std::vector<ImageRecord> &images, cv::Size board, double square);
void finish(CalibrationResult &result, std::vector<ImageRecord> &images, double solverRms);
struct ErrorCalculator {
    static double viewRms(const std::vector<cv::Point2f> &observed,
                          const std::vector<cv::Point2d> &projected);
};
} // namespace calibration
