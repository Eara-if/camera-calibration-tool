#pragma once
#include "types.hpp"

namespace calibration {
std::vector<std::filesystem::path> listImages(const std::filesystem::path &directory);
cv::Mat readImage(const std::filesystem::path &path, int mode);
void writeImage(const std::filesystem::path &path, const cv::Mat &image);
void createOutput(const std::filesystem::path &directory);
} // namespace calibration
