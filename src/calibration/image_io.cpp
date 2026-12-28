#include "image_io.hpp"
#include <algorithm>
#include <cctype>
#include <fstream>

using namespace std;
namespace fs = std::filesystem;
namespace calibration {
vector<fs::path> listImages(const fs::path &directory) {
    std::vector<fs::path> paths;
    for (const auto &entry : fs::directory_iterator(directory)) {
        auto ext = entry.path().extension().u8string();
        std::transform(ext.begin(), ext.end(), ext.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        if (entry.is_regular_file() && (ext == ".jpg" || ext == ".jpeg" || ext == ".png"))
            paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
    if (paths.empty())
        throw std::runtime_error("No input images");
    return paths;
}

void createOutput(const fs::path &directory) {
    if (!fs::create_directories(directory))
        throw runtime_error("Use a new output directory: " + directory.u8string());
}

cv::Mat readImage(const fs::path &path, int mode) {
    ifstream in(path, ios::binary);
    vector<uchar> data((istreambuf_iterator<char>(in)), {});
    if (data.empty())
        throw runtime_error("Cannot read " + path.u8string());
    auto image = cv::imdecode(data, mode);
    if (image.empty())
        throw runtime_error("Decode failed: " + path.u8string());
    return image;
}
void writeImage(const fs::path &path, const cv::Mat &image) {
    vector<uchar> data;
    if (!cv::imencode(".png", image, data))
        throw runtime_error("PNG encoding failed");
    ofstream out(path, ios::binary);
    out.exceptions(ios::failbit | ios::badbit);
    out.write((const char *)data.data(), data.size());
    out.close();
}
} // namespace calibration
