#include "result_exporter.hpp"
#include <fstream>
#include <stdexcept>

namespace calibration {
std::string ResultExporter::serialize(Lens model, Unit unit, const CalibrationResult &r,
                                      const CoverageResult &c, const std::vector<ImageRecord> &images,
                                      const OutlierReport &report, Format format, const Demo *demo) {
    using FS = cv::FileStorage;
    const auto fmt = format == Format::Yaml ? FS::FORMAT_YAML : FS::FORMAT_JSON;
    FS out("", FS::WRITE | FS::MEMORY | fmt);
    if (!out.isOpened())
        throw std::runtime_error("Cannot create parameter file");
    const bool mm = unit == Unit::Millimeters;
    out << "model" << (model == Lens::Pinhole ? "opencv_pinhole" : "opencv_fisheye") << "image_size"
        << r.size << "board" << r.board << "square_size" << r.square << "length_unit"
        << (mm ? "mm" : "square") << "K" << r.K << "D" << r.D << "rms_px" << r.rms << "mean_view_rms_px"
        << r.average << "coverage" << c.coverage << "grid" << c.counts << "warnings" << c.warnings
        << "outlier_checked" << int(report.thresholdPx.has_value());
    if (mm)
        out << "square_size_mm" << r.square;
    if (report.thresholdPx)
        out << "outlier_threshold_px" << *report.thresholdPx;
    if (demo) {
        out << "synthetic_demo" << "{" << "path" << demo->path << "corner_index" << 0 << "offset_x_px"
            << demo->offsetPx << "original_rms_px" << demo->baselineRms << "before_review_views"
            << demo->initialViews << "before_review_rms_px" << demo->initialRms;
        if (demo->initialThreshold)
            out << "before_review_threshold_px" << *demo->initialThreshold;
        out << "refit_after_confirmation" << int(demo->refit) << "final_views" << int(r.indices.size())
            << "}";
    }
    out << "images" << "[";
    size_t j = 0;
    for (size_t i = 0; i < images.size(); ++i) {
        const auto &a = images[i];
        const bool used = j < r.indices.size() && r.indices[j] == int(i);
        if (used != (a.enabled && a.detected))
            throw std::invalid_argument("Image selection changed since calibration");
        out << "{" << "index" << int(i) << "path" << a.path << "method" << a.method << "detected"
            << int(a.detected) << "enabled" << int(a.enabled) << "outlier" << int(a.outlier);
        if (used) {
            out << "rms_px" << r.errors.at(j) << "rvec" << r.rotations.at(j) << "tvec"
                << r.translations.at(j) << "corners" << a.corners;
            if (mm)
                out << "tvec_mm" << r.translations.at(j);
            ++j;
        }
        out << "}";
    }
    if (j != r.indices.size())
        throw std::invalid_argument("Missing fitted images");
    out << "]";
    return out.releaseAndGetString();
}

void ResultExporter::save(const std::filesystem::path &file, const std::string &data) {
    std::ofstream out(file, std::ios::binary);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << data;
    out.close();
}
} // namespace calibration
