#include "fisheye_calibrator.hpp"
#include "coverage_analyzer.hpp"
#include "result_exporter.hpp"
#include <cmath>
#include <stdexcept>

using namespace calibration;
int main(int argc, char **argv) {
    if (argc != 2)
        throw std::runtime_error("Expected archived fisheye JSON");
    cv::FileStorage file(argv[1], cv::FileStorage::READ);
    if (!file.isOpened())
        throw std::runtime_error("Missing calibration fixture");
    std::vector<ImageRecord> images;
    cv::Size size, board;
    file["image_size"] >> size;
    file["board"] >> board;
    for (const auto &view : file["images"]) {
        ImageRecord a;
        a.size = size;
        view["path"] >> a.path;
        view["method"] >> a.method;
        a.detected = int(view["detected"]);
        if (a.detected)
            view["corners"] >> a.corners;
        images.push_back(a);
    }
    auto result = FisheyeCalibrator::fit(images, board, 1);
    auto coverage = CoverageAnalyzer::analyze(images, size);
    auto report = OutlierDetector::evaluate(images, result);
    if (result.indices.size() != 51 || std::abs(result.rms - double(file["rms_px"])) > .001 ||
        cv::countNonZero(coverage.counts) != 45 || !report.thresholdPx ||
        std::abs(*report.thresholdPx - 2.239) > .005 || report.indices.size() != 1 ||
        !images[report.indices.front()].enabled)
        throw std::runtime_error("Fisheye calibration, coverage or review changed");

    images[result.indices.front()].enabled = false;
    result = FisheyeCalibrator::fit(images, board, 1);
    coverage = CoverageAnalyzer::analyze(images, size);
    report = OutlierDetector::evaluate(images, result);
    for (auto format : {Format::Json, Format::Yaml}) {
        auto data = ResultExporter::serialize(Lens::Fisheye, Unit::Squares, result, coverage, images,
                                              report, format);
        cv::FileStorage parsed(data, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        const auto views = parsed["images"];
        if (views.size() != images.size() || int(parsed["outlier_checked"]) != 1)
            throw std::runtime_error("Incomplete export");
        for (int i = 0; i < int(images.size()); ++i) {
            auto v = views[i];
            if (int(v["index"]) != i || std::string(v["path"]) != images[i].path ||
                v["rvec"].empty() != (images[i].error < 0) ||
                (!v["rvec"].empty() && std::abs(double(v["rms_px"]) - images[i].error) > 1e-6))
                throw std::runtime_error("Exported indices or errors changed");
        }
    }
}
