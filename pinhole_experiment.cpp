#include "corner_detector.hpp"
#include "pinhole_calibrator.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>

namespace fs = std::filesystem;
using Feature = cv::Vec4d;

// Choose views farthest from their nearest already selected view.
std::vector<int> spread(std::vector<int> pool, const std::vector<Feature>& features, int count) {
    std::vector<int> chosen;
    while (int(chosen.size()) < count) {
        auto score = [&](int i) {
            if (chosen.empty()) return cv::norm(features[i]);
            double distance = 1e10;
            for (int j : chosen)
                distance = std::min(distance, cv::norm(features[i] - features[j]));
            return distance;
        };
        auto next = std::max_element(pool.begin(), pool.end(),
            [&](int a, int b) { return score(a) < score(b); });
        chosen.push_back(*next);
        pool.erase(next);
    }
    return chosen;
}

int main(int argc, char** argv) try {
    if (argc != 3) throw std::runtime_error("Usage: pinhole_experiment INPUT NEW_OUTPUT");
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(argv[1]))
        if (entry.path().extension() == ".jpg") paths.push_back(entry.path());
    std::sort(paths.begin(), paths.end());
    const cv::Size board(9, 6);
    std::vector<cv::Point3d> grid;
    for (int y = 0; y < board.height; ++y)
        for (int x = 0; x < board.width; ++x) grid.emplace_back(x*23, y*23, 0);
    std::vector<fish::ImageRecord> records;
    std::vector<Feature> features;
    for (const auto& path : paths) {
        fish::ImageRecord r;
        r.path = path.filename().string();
        pinhole::CornerDetector::detect(cv::imread(path.string(), cv::IMREAD_GRAYSCALE), board, r);
        if (!r.detected) continue;
        // Fixed nominal intrinsics used only for a pose descriptor, never for scoring.
        double w = r.size.width, h = r.size.height;
        cv::Mat nominal = (cv::Mat_<double>(3,3) << w,0,w/2,0,w,h/2,0,0,1);
        cv::Vec3d rotation, translation;
        if (!cv::solvePnP(grid,r.corners,nominal,cv::noArray(),rotation,translation))
            throw std::runtime_error("Cannot estimate pose: " + r.path);
        cv::Matx33d R;
        cv::Rodrigues(rotation,R);
        auto center = cv::mean(r.corners);
        features.emplace_back(2*center[0]/w-1, 2*center[1]/h-1, R(0,2), R(1,2));
        records.push_back(r);
    }
    if (records.size() != 43) throw std::runtime_error("Expected the 43 complete project views");
    std::vector<int> pool(records.size());
    std::iota(pool.begin(),pool.end(),0);
    auto validation = spread(pool,features,8);
    auto remove = [](std::vector<int>& from, const std::vector<int>& used) {
        for (int i : used) from.erase(std::find(from.begin(),from.end(),i));
    };
    remove(pool,validation);
    auto compact = pool;
    std::stable_sort(compact.begin(),compact.end(),[&](int a,int b){
        return cv::norm(features[a]) < cv::norm(features[b]);
    });
    compact.resize(10);
    auto alternatives = pool;
    remove(alternatives,compact);
    auto diverse = spread(alternatives,features,10);
    auto ordered = spread(pool,features,35);

    fs::path out(argv[2]);
    if (!fs::create_directories(out)) throw std::runtime_error("Use a new output directory");
    std::ofstream manifest(out/"groups.tsv"), scores(out/"metrics.tsv"), details(out/"validation.tsv");
    for (auto* file : {&manifest,&scores,&details}) {
        file->exceptions(std::ios::badbit | std::ios::failbit);
        *file << std::setprecision(12);
    }
    manifest << "group\tfile\tcenter_x\tcenter_y\tnormal_x\tnormal_y\n";
    auto list = [&](const std::string& name,const std::vector<int>& ids){
        for (int i : ids) {
            manifest << name << '\t' << records[i].path;
            for (double value : features[i].val) manifest << '\t' << value;
            manifest << '\n';
        }
    };
    list("validation",validation);
    scores << "group\tn\ttrain_rms\tvalidation_rms\tfx\tfy\tcx\tcy\n";
    details << "group\tfile\tview_rms_px\n";
    auto evaluate = [&](const std::string& name,const std::vector<int>& ids){
        list(name,ids);
        std::vector<fish::ImageRecord> train;
        for (int i : ids) train.push_back(records[i]);
        auto fit = pinhole::PinholeCalibrator::fit(train,board,23);
        double sum = 0;
        for (int i : validation) {
            cv::Vec3d rot, trans;
            if (!cv::solvePnP(grid,records[i].corners,fit.K,fit.D,rot,trans))
                throw std::runtime_error("Validation pose estimation failed");
            std::vector<cv::Point2d> projected;
            cv::projectPoints(grid,rot,trans,fit.K,fit.D,projected);
            double rms = pinhole::ErrorCalculator::viewRms(records[i].corners,projected);
            details << name << '\t' << records[i].path << '\t' << rms << '\n';
            sum += rms*rms;
        }
        scores << name << '\t' << ids.size() << '\t' << fit.rms << '\t' << std::sqrt(sum/validation.size())
               << '\t' << fit.K.at<double>(0,0) << '\t' << fit.K.at<double>(1,1)
               << '\t' << fit.K.at<double>(0,2) << '\t' << fit.K.at<double>(1,2) << '\n';
    };
    for (int n : {10,20,35})
        evaluate("count_"+std::to_string(n), {ordered.begin(),ordered.begin()+n});
    evaluate("central_frontal",compact);
    evaluate("varied",diverse);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
