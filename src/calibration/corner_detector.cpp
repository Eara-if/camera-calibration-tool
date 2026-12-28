#include "corner_detector.hpp"
#include <stdexcept>

using namespace cv;
using namespace std;
namespace calibration {
static void detectFisheye(const Mat &gray, Size board, ImageRecord &a) {
    double f = gray.cols * .25, cx = gray.cols * .5, cy = gray.rows * .5;
    Mat K = (Mat_<double>(3, 3) << f, 0, cx, 0, f, cy, 0, 0, 1);
    Vec4d D(-.08, 0, 0, 0);
    for (double scale : {.58, 1.0}) {
        Mat P = K.clone(), flat;
        P.at<double>(0, 0) = P.at<double>(1, 1) = f * scale;
        fisheye::undistortImage(gray, flat, K, D, P, a.size);
        vector<Point2f> p;
        if (!findChessboardCornersSB(flat, board, p))
            continue;
        for (auto &v : p)
            v = Point2f((v.x - cx) / (f * scale), (v.y - cy) / (f * scale));
        fisheye::distortPoints(p, a.corners, K, D);
        cornerSubPix(gray, a.corners, {5, 5}, {-1, -1}, TermCriteria(3, 30, .01));
        a.method = "remapped";
        a.detected = true;
        return;
    }
    // The traditional quad detector can recover strongly foreshortened boards.
    for (double scale : {1., .75, .5, 1.25}) {
        Mat scaled;
        resize(gray, scaled, Size(), scale, scale, INTER_AREA);
        if (!findChessboardCorners(scaled, board, a.corners,
                                   CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE))
            continue;
        for (auto &p : a.corners) {
            p.x = (p.x + .5) * gray.cols / scaled.cols - .5;
            p.y = (p.y + .5) * gray.rows / scaled.rows - .5;
        }
        cornerSubPix(gray, a.corners, {5, 5}, {-1, -1}, TermCriteria(3, 30, .01));
        a.method = "classic";
        a.detected = true;
        return;
    }
    a.corners.clear();
}

void CornerDetector::detect(const Mat &gray, Size board, Lens model, ImageRecord &image) {
    image.size = gray.size();
    image.detected = false;
    image.method = "failed";
    image.corners.clear();
    image.outlier = false;
    image.error = -1;
    if (board.width < 3 || board.height < 3)
        throw std::invalid_argument("Expected at least three inner corners per axis");
    if (gray.empty())
        return;
    if (gray.type() != CV_8UC1)
        throw std::invalid_argument("Expected an 8-bit grayscale image");
    std::vector<cv::Point2f> points;
    if (cv::findChessboardCornersSB(gray, board, points)) {
        image.method = "direct";
    } else if (model == Lens::Fisheye) {
        detectFisheye(gray, board, image);
        return;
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
} // namespace calibration
