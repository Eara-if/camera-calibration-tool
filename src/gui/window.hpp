#pragma once
#include "result_exporter.hpp"
#include <QtWidgets>

class Window : public QWidget {
    friend int smoke(Window &, QStringList);
    QPushButton load{"Import images"}, fit{"Calibrate selected"};
    QPushButton retry{"Re-detect"};
    QLabel balanceLabel{"Fisheye balance"};
    QStringList paths;
    std::vector<calibration::ImageRecord> records;
    calibration::CalibrationResult result;
    calibration::CoverageResult coverage;
    QComboBox model, view;
    QSpinBox cols, rows;
    QDoubleSpinBox square, balance;
    double pinholeSquare = calibration::projectSquareMm;
    double fisheyeSquare = 0;
    QTableWidget table;
    QLabel preview, summary, metrics;
    QPixmap source;
    calibration::OutlierReport report;
    QPushButton save{"Export parameters"};
    void scalePreview();
    bool eventFilter(QObject *obj, QEvent *event) override;
    cv::Size board() const;
    bool fishModel() const;
    calibration::Lens lens() const;
    int selectedCount() const;
    cv::Mat read(int i);
    void refresh();
    void resetResult();
    void showImage();
    void run();
    void invalidateDetection();
    void importFiles(QStringList files);
    void exportFile(QString file);

  public:
    Window();
};
