#include "fisheye_calibrator.hpp"
#include "calibration_utils.hpp"
#include <cmath>
using namespace cv;
using namespace std;
namespace calibration {
CalibrationResult FisheyeCalibrator::fit(vector<ImageRecord> &images, Size board, double square) {
    auto r = prepare(images, board, square);
    auto grid = boardPoints<Point3d>(board, square);
    vector<vector<Point2d>> points;
    for (int i : r.indices)
        points.emplace_back(images[i].corners.begin(), images[i].corners.end());
    vector<vector<Point3d>> objects(points.size(), grid);
    string message = "Invalid calibration";
    bool valid = false;
    for (double ratio : {.25, .20, .32, .45}) {
        double f = r.size.width * ratio;
        r.K = (Mat_<double>(3, 3) << f, 0, r.size.width * .5, 0, f, r.size.height * .5, 0, 0, 1);
        r.D = Mat::zeros(4, 1, CV_64F);
        try {
            r.rms =
                fisheye::calibrate(objects, points, r.size, r.K, r.D, r.rotations, r.translations,
                                   fisheye::CALIB_FIX_K3 | fisheye::CALIB_FIX_K4 |
                                       fisheye::CALIB_FIX_SKEW | fisheye::CALIB_RECOMPUTE_EXTRINSIC |
                                       fisheye::CALIB_CHECK_COND | fisheye::CALIB_USE_INTRINSIC_GUESS,
                                   TermCriteria(3, 100, 1e-8));
            if (isfinite(r.rms) && checkRange(r.K) && checkRange(r.D) && r.K.at<double>(0, 0) > 0 &&
                r.K.at<double>(1, 1) > 0) {
                valid = true;
                break;
            }
        } catch (const cv::Exception &e) {
            message = e.what();
        }
    }
    if (!valid)
        throw runtime_error(message);
    for (size_t i = 0; i < points.size(); i++) {
        vector<Point2d> projected;
        fisheye::projectPoints(grid, projected, r.rotations[i], r.translations[i], r.K, r.D);
        r.errors.push_back(ErrorCalculator::viewRms(images[r.indices[i]].corners, projected));
    }
    finish(r, images, r.rms);
    return r;
}

Mat FisheyeCalibrator::rectify(const Mat &src, const CalibrationResult &r, double balance) {
    if (src.size() != r.size || !(balance >= 0 && balance <= 1))
        throw invalid_argument("Check image size and balance [0,1]");
    Mat P, x, y, out;
    // Circular frames include black borders. Use a bounded perspective FOV
    // instead of extrapolating from the sensor's unusable edge pixels.
    double f = .5 * r.size.width / tan((95 + 46 * balance) * CV_PI / 360);
    P = (Mat_<double>(3, 3) << f, 0, r.size.width * .5, 0, f, r.size.height * .5, 0, 0, 1);
    fisheye::initUndistortRectifyMap(r.K, r.D, Mat::eye(3, 3, CV_64F), P, r.size, CV_16SC2, x, y);
    remap(src, out, x, y, INTER_LINEAR);
    return out;
}
} // namespace calibration
