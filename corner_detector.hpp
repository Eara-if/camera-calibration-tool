#pragma once
#include "member_c.hpp"
#include <stdexcept>

namespace pinhole {
struct CornerDetector {
    static void detect(const cv::Mat& gray, cv::Size board, fish::ImageRecord& image) {
        image.size = gray.size();
        image.detected = false;
        image.method = "failed";
        image.corners.clear();
        image.outlier = false;
        image.error = -1;
        if (board.width < 3 || board.height < 3)
            throw std::invalid_argument("Expected at least three inner corners per axis");
        if (gray.empty()) return;
        if (gray.type() != CV_8UC1)
            throw std::invalid_argument("Expected an 8-bit grayscale image");

        std::vector<cv::Point2f> points;
        if (cv::findChessboardCornersSB(gray, board, points)) {
            image.method = "direct";
        } else if (cv::findChessboardCorners(gray, board, points)) {
            cv::cornerSubPix(gray, points, {5, 5}, {-1, -1},
                             {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01});
            image.method = "classic";
        } else {
            return;
        }
        image.corners.swap(points);
        image.detected = true;
    }
};
}
