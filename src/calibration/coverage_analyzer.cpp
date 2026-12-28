#include "coverage_analyzer.hpp"
using namespace cv;
using namespace std;
namespace calibration {
CoverageResult CoverageAnalyzer::analyze(const vector<ImageRecord> &images, Size size) {
    CoverageResult c;
    c.counts = Mat::zeros(9, 16, CV_32S);
    for (const auto &a : images)
        if (a.enabled && a.detected) {
            if (a.size != size)
                throw invalid_argument("Mixed resolutions");
            for (auto p : a.corners) {
                if (!(p.x >= 0 && p.y >= 0 && p.x < size.width && p.y < size.height))
                    throw invalid_argument("Corner outside image");
                c.counts.at<int>(int(p.y * 9.0 / size.height), int(p.x * 16.0 / size.width))++;
            }
        }
    c.coverage = countNonZero(c.counts) / 144.;
    auto check = [&](Rect box, string label) {
        if (countNonZero(c.counts(box)) * 2 < box.area())
            c.warnings.push_back("Low coverage: " + label);
    };
    check({0, 0, 4, 3}, "top left");
    check({12, 0, 4, 3}, "top right");
    check({0, 6, 4, 3}, "bottom left");
    check({12, 6, 4, 3}, "bottom right");
    check({6, 3, 4, 3}, "center");
    check({0, 0, 16, 1}, "top edge");
    check({0, 8, 16, 1}, "bottom edge");
    check({0, 0, 1, 9}, "left edge");
    check({15, 0, 1, 9}, "right edge");
    Mat colors;
    normalize(c.counts, colors, 0, 255, NORM_MINMAX, CV_8U);
    applyColorMap(colors, colors, COLORMAP_VIRIDIS);
    colors.setTo(Scalar(38, 28, 22), c.counts == 0);
    resize(colors, c.heatmap, {1120, 630}, 0, 0, INTER_NEAREST);
    for (int y = 0; y < 9; y++)
        for (int x = 0; x < 16; x++) {
            Rect cell(x * 70, y * 70, 70, 70);
            rectangle(c.heatmap, cell, Scalar(65, 58, 52));
            int n = c.counts.at<int>(y, x);
            if (!n)
                continue;
            string label = to_string(n);
            Point pos(x * 70 + 35 - int(label.size()) * 6, y * 70 + 42);
            putText(c.heatmap, label, pos, 0, .6, Scalar::all(0), 3, LINE_AA);
            putText(c.heatmap, label, pos, 0, .6, Scalar::all(255), 1, LINE_AA);
        }
    return c;
}
} // namespace calibration
