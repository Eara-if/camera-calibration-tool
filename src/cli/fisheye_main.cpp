#include "corner_detector.hpp"
#include "image_io.hpp"
#include "coverage_analyzer.hpp"
#include "result_exporter.hpp"
#include <iostream>
#include "fisheye_calibrator.hpp"

using namespace calibration;
using namespace std;
using namespace cv;
namespace fs = std::filesystem;
int main(int argc, char **argv) try {
    if (argc < 3 || argc > 7)
        throw invalid_argument("fish INPUT OUTPUT [cols rows square_mm_or_grid balance]");
    Size board(argc > 3 ? stoi(argv[3]) : 9, argc > 4 ? stoi(argv[4]) : 6);
    double square = argc > 5 ? stod(argv[5]) : 1, balance = argc > 6 ? stod(argv[6]) : defaultBalance;
    fs::path dir = argv[2];
    auto paths = listImages(argv[1]);
    createOutput(dir);
    vector<ImageRecord> images;
    for (auto &path : paths) {
        ImageRecord a;
        a.path = path.u8string();
        Mat gray = readImage(path, IMREAD_GRAYSCALE);
        CornerDetector::detect(gray, board, Lens::Fisheye, a);
        a.enabled = a.detected;
        cout << a.path << " " << a.method << endl;
        images.push_back(a);
    }
    auto r = FisheyeCalibrator::fit(images, board, square);
    auto c = CoverageAnalyzer::analyze(images, r.size);
    Mat original = readImage(paths[r.indices.front()], IMREAD_COLOR);
    Mat corrected = FisheyeCalibrator::rectify(original, r, balance);
    const auto review = OutlierDetector::evaluate(images, r);
    for (int index : review.indices)
        cout << "Review " << images[index].path << ": " << images[index].error << " px exceeds "
             << *review.thresholdPx << " px\n";
    const auto unit = square == 1.0 ? Unit::Squares : Unit::Millimeters;
    ResultExporter::save(dir / "result.json", ResultExporter::serialize(Lens::Fisheye, unit, r, c,
                                                                        images, review, Format::Json));
    writeImage(dir / "coverage.png", c.heatmap);
    writeImage(dir / "rectified.png", corrected);
    Mat comparison;
    hconcat(original, corrected, comparison);
    resize(comparison, comparison, Size(), .4, .4, INTER_AREA);
    writeImage(dir / "comparison.png", comparison);
    cout << r.indices.size() << "/" << images.size() << " RMS " << r.rms << " coverage " << c.coverage
         << endl;
    cout << r.K << endl << r.D << endl;
    for (auto &warning : c.warnings)
        cout << warning << endl;
    return 0;
} catch (const exception &e) {
    cerr << e.what() << endl;
    return 1;
}
