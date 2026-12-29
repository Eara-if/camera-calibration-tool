#pragma once

#include "pinhole_calibrator.hpp"
#include "fisheye_calibrator.hpp"
#include <QtWidgets>
#include <cmath>

namespace correction {
inline QByteArray readFile(const QString& path) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Could not open the selected file.");
    const auto bytes = file.readAll();
    if (bytes.isEmpty() || file.error() != QFileDevice::NoError)
        throw std::runtime_error("The selected file is empty or unreadable.");
    return bytes;
}

struct Profile {
    bool fisheye = false;
    calibration::CalibrationResult calibration;

    cv::Mat rectify(const cv::Mat& image, double balance) const {
        if (image.size() != calibration.size)
            throw std::runtime_error("Photo dimensions must match the calibration resolution.");
        return fisheye ? calibration::FisheyeCalibrator::rectify(image, calibration, balance)
                       : calibration::PinholeCalibrator::rectify(image, calibration);
    }
};

inline Profile loadProfile(const QString& path) {
    const auto bytes = readFile(path);
    cv::FileStorage storage(bytes.toStdString(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!storage.isOpened()) throw std::runtime_error("Could not read the calibration parameters.");
    std::string model;
    storage["model"] >> model;
    Profile profile;
    profile.fisheye = model == "opencv_fisheye";
    if (!profile.fisheye && model != "opencv_pinhole" && model != "pinhole")
        throw std::runtime_error("Unsupported camera model. Choose a file exported by this tool.");
    auto& r = profile.calibration;
    storage[model == "pinhole" && storage["image_size"].empty() ? "size" : "image_size"] >> r.size;
    storage["K"] >> r.K;
    storage["D"] >> r.D;
    const auto coefficients = r.D.total();
    const bool validCount = profile.fisheye ? coefficients == 4 :
        (coefficients == 4 || coefficients == 5 || coefficients == 8 || coefficients == 12 || coefficients == 14);
    if (r.size.empty() || r.K.rows != 3 || r.K.cols != 3 || r.K.channels() != 1 ||
        r.D.channels() != 1 || (r.D.rows != 1 && r.D.cols != 1) || !validCount ||
        !cv::checkRange(r.K) || !cv::checkRange(r.D))
        throw std::runtime_error("Invalid calibration dimensions or coefficients.");
    r.K.convertTo(r.K, CV_64F);
    r.D.convertTo(r.D, CV_64F);
    if (r.K.at<double>(0,0) <= 0 || r.K.at<double>(1,1) <= 0)
        throw std::runtime_error("Camera focal lengths must be positive.");
    return profile;
}

class ImagePane final : public QLabel {
    QPixmap source;
    void updatePixmap() {
        if (!source.isNull()) setPixmap(source.scaled(size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }
    void resizeEvent(QResizeEvent* event) override {
        QLabel::resizeEvent(event);
        updatePixmap();
    }
public:
    ImagePane() {
        setObjectName("canvas");
        setAlignment(Qt::AlignCenter);
        setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
        setMinimumSize(240, 180);
    }
    void showImage(const cv::Mat& image) {
        const QImage pixels(image.data, image.cols, image.rows, image.step, QImage::Format_BGR888);
        source = QPixmap::fromImage(pixels.copy());
        updatePixmap();
    }
    void empty(const QString& message) {
        source = {};
        setText(message);
    }
};

class Dialog final : public QDialog {
    Profile profile;
    cv::Mat original;
    ImagePane before, after;
    QLabel info, balanceLabel{"Fisheye balance"};
    QPushButton photo{"Open photo..."};
    QDoubleSpinBox balance;

    void openPhoto(const QString& path) {
        auto bytes = readFile(path);
        auto image = cv::imdecode(cv::Mat(1, bytes.size(), CV_8U, bytes.data()), cv::IMREAD_COLOR);
        if (image.empty()) throw std::runtime_error("Could not decode the selected photo.");
        auto corrected = profile.rectify(image, balance.value());
        original = image;
        before.showImage(original);
        after.showImage(corrected);
        balance.setEnabled(true);
    }
public:
    explicit Dialog(QWidget* parent) : QDialog(parent) {
        setWindowTitle("Correct a new photo");
        resize(1040, 610);
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(18, 16, 18, 16);
        layout->setSpacing(12);
        auto* actions = new QHBoxLayout;
        auto* load = new QPushButton("Import parameters...");
        actions->addWidget(load);
        actions->addWidget(&photo);
        actions->addStretch();
        actions->addWidget(&balanceLabel);
        actions->addWidget(&balance);
        layout->addLayout(actions);
        layout->addWidget(&info);
        info.setWordWrap(true);
        info.setTextFormat(Qt::PlainText);
        info.setText("Import the calibration file, then open a photo taken at the same resolution.");
        auto* comparison = new QGridLayout;
        comparison->addWidget(new QLabel("Original"), 0, 0);
        comparison->addWidget(new QLabel("Undistorted"), 0, 1);
        comparison->addWidget(&before, 1, 0);
        comparison->addWidget(&after, 1, 1);
        comparison->setColumnStretch(0, 1);
        comparison->setColumnStretch(1, 1);
        layout->addLayout(comparison, 1);
        before.empty("No photo loaded");
        after.empty("No corrected photo");
        photo.setEnabled(false);
        balance.setRange(0, 1);
        balance.setSingleStep(.1);
        balance.hide();
        balanceLabel.hide();
        connect(load, &QPushButton::clicked, this, [this] {
            const auto path = QFileDialog::getOpenFileName(this, "Import parameters", {},
                "Calibration files (*.yml *.yaml *.json)");
            if (path.isEmpty()) return;
            try {
                profile = loadProfile(path);
                original.release();
                before.empty("Open a photo to compare");
                after.empty("No corrected photo");
                const auto size = profile.calibration.size;
                info.setText(QString("%1  |  %2  |  %3 × %4 px")
                    .arg(QFileInfo(path).fileName(), profile.fisheye ? "Fisheye" : "Pinhole")
                    .arg(size.width).arg(size.height));
                photo.setEnabled(true);
                balance.setValue(calibration::defaultBalance);
                balance.setEnabled(false);
                balance.setVisible(profile.fisheye);
                balanceLabel.setVisible(profile.fisheye);
            } catch (const std::exception& e) { QMessageBox::warning(this, "Import parameters", e.what()); }
        });
        connect(&photo, &QPushButton::clicked, this, [this] {
            const auto path = QFileDialog::getOpenFileName(this, "Open photo", {},
                "Images (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)");
            if (path.isEmpty()) return;
            try { openPhoto(path); }
            catch (const std::exception& e) { QMessageBox::warning(this, "Open photo", e.what()); }
        });
        connect(&balance, &QDoubleSpinBox::valueChanged, this, [this] {
            if (original.empty()) return;
            try { after.showImage(profile.rectify(original, balance.value())); }
            catch (const std::exception& e) { QMessageBox::warning(this, "Correct photo", e.what()); }
        });
    }
};
}
