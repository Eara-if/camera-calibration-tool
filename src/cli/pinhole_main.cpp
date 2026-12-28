#include "corner_detector.hpp"
#include "image_io.hpp"
#include "coverage_analyzer.hpp"
#include "result_exporter.hpp"
#include <iostream>
#include "pinhole_calibrator.hpp"
#include <fstream>

using namespace calibration;
namespace fs = std::filesystem;

int main(int argc, char **argv) try {
    const bool demo = argc == 7 && std::string(argv[6]) == "--synthetic-demo";
    const bool review = demo || (argc == 7 && std::string(argv[6]) == "--review");
    if (argc != 5 && argc != 6 && !review)
        throw std::invalid_argument("Usage: pinhole_detect INPUT NEW_OUTPUT COLS ROWS [SQUARE_MM "
                                    "[--review | --synthetic-demo]]");
    const cv::Size board(std::stoi(argv[3]), std::stoi(argv[4]));
    const fs::path output(argv[2]);
    auto paths = listImages(argv[1]);
    createOutput(output);
    std::ofstream report(output / "detections.tsv");
    report.exceptions(std::ios::failbit | std::ios::badbit);
    report << "file\twidth\theight\tmethod\tcorners\n";
    int detected = 0;
    std::vector<ImageRecord> records;
    for (const auto &path : paths) {
        ImageRecord record;
        record.path = path.u8string();
        auto gray = readImage(path, cv::IMREAD_GRAYSCALE);
        CornerDetector::detect(gray, board, Lens::Pinhole, record);
        record.enabled = record.detected;
        if (argc >= 6)
            records.push_back(record);
        report << path.filename().u8string() << '\t' << record.size.width << '\t' << record.size.height
               << '\t' << record.method << '\t' << record.corners.size() << '\n';
        if (!record.detected)
            continue;
        ++detected;
        if (detected == 1) {
            cv::Mat preview;
            cv::cvtColor(gray, preview, cv::COLOR_GRAY2BGR);
            cv::drawChessboardCorners(preview, board, record.corners, true);
            writeImage(output / "corners.png", preview);
        }
    }
    report.close();
    if (argc >= 6) {
        const auto fit = [&] { return PinholeCalibrator::fit(records, board, std::stod(argv[5])); };
        auto result = fit();
        std::string demoPath;
        const double baselineRms = result.rms;
        constexpr float demoOffsetPx = 40;
        if (demo) {
            auto &target = records.at(result.indices.front());
            demoPath = target.path;
            std::cout << "Synthetic outlier demo. Original fit: " << result.indices.size()
                      << " views, RMS " << baselineRms << " px\n"
                      << "Offsetting corner 0 by +" << demoOffsetPx
                      << " px horizontally in memory: " << demoPath << '\n';
            target.corners.at(0).x += demoOffsetPx;
            result = fit();
        }
        auto outliers = OutlierDetector::evaluate(records, result);
        const auto initialViews = result.indices.size();
        const auto initialRms = result.rms;
        const auto initialThreshold = outliers.thresholdPx;
        if (demo)
            std::cout << "Before review: " << initialViews << " views, RMS " << initialRms << " px\n";
        bool refit = false;
        for (int index : outliers.indices) {
            auto &image = records[index];
            std::cout << "Review " << image.path << ": " << image.error << " px exceeds "
                      << *outliers.thresholdPx << " px\n";
            if (review) {
                std::cout << "Exclude this view and refit? [y/N] " << std::flush;
                std::string answer;
                if (std::getline(std::cin, answer) && (answer == "y" || answer == "Y")) {
                    image.enabled = false;
                    refit = true;
                }
            }
        }
        if (refit) {
            result = fit();
            outliers = OutlierDetector::evaluate(records, result);
        }
        std::cout << "Flagged views in final fit: " << outliers.indices.size() << '\n';
        const auto coverage = CoverageAnalyzer::analyze(records, result.size);
        const Demo metadata{demoPath,          demoOffsetPx,     baselineRms, initialRms,
                            int(initialViews), initialThreshold, refit};
        if (demo) {
            std::cout << "After review: " << result.indices.size() << " views, RMS " << result.rms
                      << " px\n";
        }
        ResultExporter::save(output / "result.json",
                             ResultExporter::serialize(Lens::Pinhole, Unit::Millimeters, result,
                                                       coverage, records, outliers, Format::Json,
                                                       demo ? &metadata : nullptr));
        const auto src = readImage(paths[result.indices.front()], cv::IMREAD_COLOR);
        writeImage(output / "rectified.png", PinholeCalibrator::rectify(src, result));
        std::cout << "Overall RMS (px): " << result.rms << '\n';
    }
    std::cout << detected << "/" << paths.size() << " complete boards\n";
    return detected ? 0 : 1;
} catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
}
