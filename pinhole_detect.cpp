#include "corner_detector.hpp"
#include "pinhole_calibrator.hpp"
#include "outlier_detector.hpp"
#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

int main(int argc, char** argv) try {
    const bool demo = argc == 7 && std::string(argv[6]) == "--synthetic-demo";
    const bool review = demo || (argc == 7 && std::string(argv[6]) == "--review");
    if (argc != 5 && argc != 6 && !review)
        throw std::invalid_argument("Usage: pinhole_detect INPUT NEW_OUTPUT COLS ROWS [SQUARE_MM [--review | --synthetic-demo]]");
    const cv::Size board(std::stoi(argv[3]), std::stoi(argv[4]));
    const fs::path output(argv[2]);
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(argv[1])) {
        auto ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        if (entry.is_regular_file() && (ext == ".jpg" || ext == ".jpeg" || ext == ".png"))
            paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
    if (paths.empty()) throw std::runtime_error("No input images");
    if (!fs::create_directories(output)) throw std::runtime_error("Use a new output directory");
    std::ofstream report(output / "detections.tsv");
    report.exceptions(std::ios::failbit | std::ios::badbit);
    report << "file\twidth\theight\tmethod\tcorners\n";
    int detected = 0;
    std::vector<fish::ImageRecord> records;
    for (const auto& path : paths) {
        fish::ImageRecord record;
        record.path = path.u8string();
        auto gray = cv::imread(record.path, cv::IMREAD_GRAYSCALE);
        pinhole::CornerDetector::detect(gray, board, record);
        if (argc >= 6) records.push_back(record);
        report << path.filename().u8string() << '\t' << record.size.width << '\t'
               << record.size.height << '\t' << record.method << '\t' << record.corners.size() << '\n';
        if (!record.detected) continue;
        ++detected;
        if (detected == 1) {
            cv::Mat preview;
            cv::cvtColor(gray, preview, cv::COLOR_GRAY2BGR);
            cv::drawChessboardCorners(preview, board, record.corners, true);
            if (!cv::imwrite((output / "corners.png").string(), preview))
                throw std::runtime_error("Cannot write corner preview");
        }
    }
    report.close();
    if (argc >= 6) {
        const auto fit = [&] { return pinhole::PinholeCalibrator::fit(records, board, std::stod(argv[5])); };
        auto result = fit();
        std::string demoPath;
        const double baselineRms = result.rms;
        constexpr float demoOffsetPx = 40;
        if (demo) {
            auto& target = records.at(result.indices.front());
            demoPath = target.path;
            std::cout << "Synthetic outlier demo. Original fit: " << result.indices.size()
                      << " views, RMS " << baselineRms << " px\n"
                      << "Offsetting corner 0 by +" << demoOffsetPx << " px horizontally in memory: "
                      << demoPath << '\n';
            target.corners.at(0).x += demoOffsetPx;
            result = fit();
        }
        auto outliers = pinhole::OutlierDetector::evaluate(records, result);
        const auto initialViews = result.indices.size();
        const auto initialRms = result.rms;
        const auto initialThreshold = outliers.thresholdPx;
        if (demo) std::cout << "Before review: " << initialViews << " views, RMS "
                            << initialRms << " px\n";
        bool refit = false;
        for (int index : outliers.indices) {
            auto& image = records[index];
            std::cout << "Review " << image.path << ": " << image.error
                      << " px exceeds " << *outliers.thresholdPx << " px\n";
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
            outliers = pinhole::OutlierDetector::evaluate(records, result);
        }
        std::cout << "Flagged views in final fit: " << outliers.indices.size() << '\n';
        cv::FileStorage json((output / "result.json").string(), cv::FileStorage::WRITE);
        if (!json.isOpened()) throw std::runtime_error("Cannot open result.json");
        json << "model" << "opencv_pinhole" << "image_size" << result.size
             << "board" << board << "square_size_mm" << result.square
             << "K" << result.K << "D" << result.D << "rms_px" << result.rms
             << "mean_view_rms_px" << result.average;
        if (outliers.thresholdPx) json << "outlier_threshold_px" << *outliers.thresholdPx;
        if (demo) {
            json << "synthetic_demo" << "{" << "path" << demoPath << "corner_index" << 0
                 << "offset_x_px" << demoOffsetPx << "original_rms_px" << baselineRms
                 << "before_review_views" << int(initialViews) << "before_review_rms_px" << initialRms;
            if (initialThreshold) json << "before_review_threshold_px" << *initialThreshold;
            json << "refit_after_confirmation" << int(refit) << "final_views" << int(result.indices.size()) << "}";
            std::cout << "After review: " << result.indices.size() << " views, RMS "
                      << result.rms << " px\n";
        }
        json << "images" << "[";
        size_t j = 0;
        for (size_t i = 0; i < records.size(); ++i) {
            const auto& image = records[i];
            json << "{" << "index" << int(i) << "path" << image.path
                 << "enabled" << int(image.enabled) << "outlier" << int(image.outlier)
                 << "detected" << int(image.detected) << "rms_px" << image.error;
            if (j < result.indices.size() && result.indices[j] == int(i)) {
                json << "rvec" << result.rotations[j] << "tvec_mm" << result.translations[j];
                ++j;
            }
            json << "}";
        }
        json << "]";
        json.release();
        auto src = cv::imread(records[result.indices.front()].path);
        auto preview = pinhole::PinholeCalibrator::rectify(src, result);
        if (!cv::imwrite((output / "rectified.png").string(), preview))
            throw std::runtime_error("Cannot write rectified preview");
        std::cout << "Overall RMS (px): " << result.rms << '\n';
    }
    std::cout << detected << "/" << paths.size() << " complete boards\n";
    return detected ? 0 : 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
