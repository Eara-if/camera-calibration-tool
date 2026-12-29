#include "window.hpp"
#include "correction_dialog.hpp"
#include "fisheye_calibrator.hpp"
#include "coverage_analyzer.hpp"
#include "image_io.hpp"
#include "pinhole_calibrator.hpp"
#include "corner_detector.hpp"
#include "outlier_detector.hpp"
#include <QtWidgets>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
using namespace calibration;

Lens Window::lens() const { return fishModel() ? Lens::Fisheye : Lens::Pinhole; }

int Window::selectedCount() const {
    return std::count_if(records.begin(), records.end(),
                         [](const auto &a) { return a.enabled && a.detected; });
}

void Window::scalePreview() {
    if (!source.isNull())
        preview.setPixmap(source.scaled(preview.size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}
bool Window::eventFilter(QObject *obj, QEvent *event) {
    if (obj == &preview && event->type() == QEvent::Resize)
        scalePreview();
    return QWidget::eventFilter(obj, event);
}
cv::Size Window::board() const { return {cols.value(), rows.value()}; }
bool Window::fishModel() const { return model.currentIndex() == 1; }
cv::Mat Window::read(int i) {
    return readImage(std::filesystem::u8path(paths[i].toStdString()), cv::IMREAD_COLOR);
}

void Window::refresh() {
    QSignalBlocker block(table);
    save.setEnabled(!result.K.empty());
    load.setText(records.empty() ? "Import images" : "Replace images");
    balanceLabel.setVisible(fishModel());
    balance.setVisible(fishModel());
    balance.setEnabled(view.currentIndex() == 2 && save.isEnabled());
    int used = selectedCount();
    fit.setEnabled(used >= 3);
    metrics.setText(save.isEnabled() ? QString("RMS   %1 px      Coverage   %2%")
                                           .arg(result.rms, 0, 'f', 3)
                                           .arg(coverage.coverage * 100, 0, 'f', 1)
                                     : QString("%1 / %2 selected").arg(used).arg(table.rowCount()));
    for (int k : {2, 3})
        static_cast<QStandardItemModel *>(view.model())->item(k)->setEnabled(save.isEnabled());
    if (!save.isEnabled()) {
        if (view.currentIndex() > 1) {
            QSignalBlocker guard(view);
            view.setCurrentIndex(1);
        }
        summary.setText(QString("%1 of %2 selected   |   Minimum 3 detected boards")
                            .arg(used)
                            .arg(table.rowCount()));
    }
    for (int i = 0; i < table.rowCount(); ++i) {
        auto &a = records[i];
        auto item = table.item(i, 1);
        item->setText(!a.detected  ? "No corners"
                      : !a.enabled ? "Excluded"
                      : a.outlier  ? "Review"
                                   : "Ready");
        item->setForeground(QBrush(QColor(a.outlier ? "#b23917" : a.enabled ? "#08665e" : "#586679")));
        item->setBackground(QBrush(QColor(a.outlier ? "#ffeadb" : a.enabled ? "#eef9f6" : "#f4f6f8")));
        table.item(i, 2)->setTextAlignment(Qt::AlignCenter);
        table.item(i, 2)->setText(a.error < 0 ? "-" : QString::number(a.error, 'f', 3));
    }
    showImage();
}
void Window::resetResult() {
    result = CalibrationResult{};
    report = OutlierReport{};
    summary.setText("Run calibration to see results.");
    for (auto &a : records) {
        a.error = -1;
        a.outlier = false;
    }
    refresh();
}
void Window::showImage() {
    source = QPixmap();
    preview.clear();
    int i = table.currentRow();
    if (i < 0 || i >= int(records.size())) {
        preview.setText("Import checkerboard images to begin\nSet the inner corner counts first");
        return;
    }
    try {
        cv::Mat img = read(i);
        auto &a = records[i];
        if (view.currentIndex() == 1 && a.detected)
            cv::drawChessboardCorners(img, board(), a.corners, true);
        if (view.currentIndex() >= 2) {
            if (result.K.empty()) {
                preview.setText("Calibrate first");
                return;
            }
            if (view.currentIndex() == 3)
                img = coverage.heatmap;
            else if (fishModel())
                img = FisheyeCalibrator::rectify(img, result, balance.value());
            else
                img = PinholeCalibrator::rectify(img, result);
        }
        QImage q(img.data, img.cols, img.rows, int(img.step), QImage::Format_BGR888);
        source = QPixmap::fromImage(q);
        scalePreview();
    } catch (const std::exception &e) {
        preview.setText(e.what());
    }
}
void Window::run() {
    resetResult();
    try {
        if (selectedCount() < 3)
            throw std::runtime_error("Select at least three detected boards.");
        auto next = fishModel() ? FisheyeCalibrator::fit(records, board(),
                                                         square.value() == 0 ? 1 : square.value())
                                : PinholeCalibrator::fit(records, board(), square.value());
        coverage = CoverageAnalyzer::analyze(records, next.size);
        report = OutlierDetector::evaluate(records, next);
        result = next;
        std::ostringstream s;
        s << std::fixed << std::setprecision(3) << next.indices.size() << " views    |    RMS "
          << next.rms << " px    |    Mean " << next.average << " px    |    Coverage "
          << coverage.coverage * 100 << "%";
        if (report.thresholdPx)
            s << "    |    " << report.indices.size() << " flagged above " << *report.thresholdPx
              << " px";
        else
            s << "    |    Need 5 views for outlier review";
        s << "\nfx " << next.K.at<double>(0, 0) << "    fy " << next.K.at<double>(1, 1) << "    cx "
          << next.K.at<double>(0, 2) << "    cy " << next.K.at<double>(1, 2) << "\nD ";
        auto distortion = next.D.reshape(1, 1);
        s << std::setprecision(6);
        for (int i = 0; i < distortion.cols; ++i)
            s << distortion.at<double>(0, i) << "  ";
        if (!coverage.warnings.empty()) {
            s << "\nLow coverage: ";
            for (auto &warning : coverage.warnings)
                s << warning.substr(warning.find(':') + 1) << "  ";
        }
        summary.setText(QString::fromStdString(s.str()));
        refresh();
    } catch (const std::exception &e) {
        resetResult();
        QMessageBox::warning(this, "Calibration", e.what());
    }
}

void Window::invalidateDetection() {
    if (paths.empty()) {
        resetResult();
        return;
    }
    retry.setEnabled(true);
    for (auto &a : records) {
        a.enabled = a.detected = false;
        a.corners.clear();
        a.method = "failed";
    }
    QSignalBlocker block(table);
    for (int i = 0; i < table.rowCount(); ++i) {
        table.item(i, 0)->setCheckState(Qt::Unchecked);
        table.item(i, 0)->setFlags(table.item(i, 0)->flags() & ~Qt::ItemIsUserCheckable);
    }
    resetResult();
    summary.setText("Lens or board changed. Click Re-detect to update corners.");
}

Window::Window() {
    model.setMinimumWidth(110);
    view.setMinimumWidth(155);
    setWindowTitle("Camera Calibration Tool");
    resize(1160, 780);
    summary.setMinimumHeight(96);
    summary.setMaximumHeight(130);
    summary.setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    setStyleSheet(R"(
        QWidget { font: 10pt 'Segoe UI'; color:#193249; background:#f2f6fa; }
        QPushButton,QComboBox,QSpinBox,QDoubleSpinBox { background:white; border:1px solid #becdda; border-radius:5px; padding:6px; }
        QPushButton:hover { background:#def0ff; }
        QPushButton:disabled { color:#778899; background:#e4ebf1; }
        QPushButton#primary:enabled { background:#086b73; color:white; font-weight:bold; }
        QPushButton#primary:hover { background:#08535b; }
        QTableWidget::item { padding:3px; }
        QTableWidget { background:white; selection-background-color:#cde8f7; selection-color:#102f48; border:1px solid #ccd9e4; }
        QHeaderView::section { background:#e3ecf4; padding:6px; border:none; }
        QLabel#canvas { background:#142738; color:#d3e5f1; border-radius:7px; }
    )");
    fit.setObjectName("primary");
    preview.setObjectName("canvas");
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(18, 14, 18, 16);
    layout->setSpacing(12);
    auto heading = new QHBoxLayout;
    auto title = new QLabel("Camera calibration");
    title->setStyleSheet("font: bold 16pt 'Segoe UI';");
    metrics.setMinimumWidth(340);
    metrics.setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    metrics.setStyleSheet("color:#086b73; font-weight:bold;");
    heading->addWidget(title);
    heading->addStretch();
    heading->addWidget(&metrics);
    auto *correct = new QPushButton("Correct a new photo...");
    heading->addWidget(correct);
    connect(correct, &QPushButton::clicked, this, [this] {
        correction::Dialog dialog(this);
        dialog.exec();
    });
    layout->addLayout(heading);
    auto bar = new QHBoxLayout;
    bar->setSpacing(10);
    layout->addLayout(bar);
    model.addItems({"Pinhole", "Fisheye"});
    view.addItems({"Original", "Corners", "Undistorted", "Coverage"});
    cols.setRange(3, 100);
    rows.setRange(3, 100);
    cols.setValue(projectBoard().width);
    rows.setValue(projectBoard().height);
    square.setRange(.01, 10000);
    square.setValue(projectSquareMm);
    square.setToolTip("Physical square side (mm). For fisheye, select the minimum for grid units.");
    balance.setRange(0, 1);
    balance.setSingleStep(.1);
    balance.setValue(defaultBalance);
    bar->addWidget(new QLabel("Lens"));
    bar->addWidget(&model);
    bar->addStretch();
    for (auto pair : std::initializer_list<std::pair<QString, QWidget *>>{
             {"Inner columns", &cols}, {"Rows", &rows}, {"Square (mm)", &square}}) {
        bar->addWidget(new QLabel(pair.first));
        bar->addWidget(pair.second);
    }
    bar->addWidget(&balanceLabel);
    bar->addWidget(&balance);
    auto split = new QSplitter;
    layout->addWidget(split, 1);
    table.setIconSize(QSize(64, 48));
    table.verticalHeader()->setDefaultSectionSize(54);
    table.setColumnCount(3);
    table.setHorizontalHeaderLabels({"Use / Image", "Status", "RMS (px)"});
    table.horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table.setEditTriggers(QAbstractItemView::NoEditTriggers);
    table.setSelectionBehavior(QAbstractItemView::SelectRows);
    table.setShowGrid(false);
    table.verticalHeader()->hide();
    table.setMinimumWidth(350);
    table.setColumnWidth(1, 99);
    table.horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    table.setSelectionMode(QAbstractItemView::SingleSelection);
    split->setChildrenCollapsible(false);
    split->setHandleWidth(11);
    split->addWidget(&table);
    preview.installEventFilter(this);
    summary.setStyleSheet("background:white; border:1px solid #d7e1eb; border-radius:7px; padding:9px;");
    preview.setMinimumSize(400, 250);
    preview.setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    preview.setAlignment(Qt::AlignCenter);
    split->addWidget(&preview);
    split->setSizes({445, 690});
    summary.setTextInteractionFlags(Qt::TextSelectableByMouse);
    summary.setWordWrap(true);
    layout->addWidget(&summary);
    auto actions = new QHBoxLayout;
    layout->addLayout(actions);
    actions->addWidget(&load);
    actions->addWidget(&fit);
    for (auto button : {&load, &retry, &fit, &save})
        button->setMinimumWidth(148);
    actions->addStretch();
    actions->addWidget(new QLabel("Preview"));
    actions->addWidget(&view);
    actions->addWidget(&save);
    connect(&load, &QPushButton::clicked, this, [this] {
        auto files = QFileDialog::getOpenFileNames(this, "Select boards", {},
                                                   "Images (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)");
        if (files.empty())
            return;
        importFiles(files);
    });
    connect(&table, &QTableWidget::itemChanged, this, [this](QTableWidgetItem *item) {
        records[item->row()].enabled = item->checkState() == Qt::Checked;
        resetResult();
    });
    connect(&table, &QTableWidget::itemSelectionChanged, this, [this] { showImage(); });
    connect(&fit, &QPushButton::clicked, this, &Window::run);
    connect(&view, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(&balance, &QDoubleSpinBox::valueChanged, this, [this] { showImage(); });
    connect(&model, &QComboBox::currentIndexChanged, this, [this] {
        QSignalBlocker block(square);
        // Preserve each model's last physical square size. Zero selects grid units.
        if (fishModel()) {
            pinholeSquare = square.value();
            square.setMinimum(0);
            square.setSpecialValueText("1 grid");
            square.setValue(fisheyeSquare);
        } else {
            fisheyeSquare = square.value();
            square.setSpecialValueText({});
            square.setMinimum(.01);
            square.setValue(pinholeSquare);
        }
        invalidateDetection();
    });
    connect(&square, &QDoubleSpinBox::valueChanged, this, &Window::resetResult);
    auto detect = &retry;
    actions->insertWidget(1, detect);
    detect->setEnabled(false);
    connect(detect, &QPushButton::clicked, this, [this] { importFiles(paths); });
    for (auto box : {&cols, &rows}) {
        box->setKeyboardTracking(false);
        connect(box, &QSpinBox::valueChanged, this, &Window::invalidateDetection);
    }
    connect(&save, &QPushButton::clicked, this, [this] {
        QString filter = "JSON (*.json)";
        auto file = QFileDialog::getSaveFileName(this, "Export", {},
                                                 "JSON (*.json);;YAML (*.yml *.yaml)", &filter);
        if (file.isEmpty())
            return;
        if (QFileInfo(file).suffix().isEmpty())
            file += filter.startsWith("YAML") ? ".yml" : ".json";
        exportFile(file);
    });
    resetResult();
}

void Window::importFiles(QStringList files) {
    QSignalBlocker block(table);
    QSignalBlocker lockView(view);
    resetResult();
    paths = files;
    records.clear();
    table.setRowCount(0);
    QProgressDialog progress("Detecting boards", "Cancel", 0, files.size(), this);
    progress.setWindowModality(Qt::ApplicationModal);
    for (int i = 0; i < files.size(); ++i) {
        progress.setValue(i);
        if (progress.wasCanceled())
            break;
        ImageRecord a;
        QPixmap thumb;
        a.path = files[i].toStdString();
        try {
            auto img = read(i);
            a.size = img.size();
            thumb = QPixmap::fromImage(
                QImage(img.data, img.cols, img.rows, int(img.step), QImage::Format_BGR888)
                    .scaledToWidth(64));
            if (!records.empty() && a.size != records.front().size)
                throw std::runtime_error("Different resolution");
            const auto gray = readImage(std::filesystem::u8path(a.path), cv::IMREAD_GRAYSCALE);
            CornerDetector::detect(gray, board(), lens(), a);
        } catch (const std::exception &e) {
            QMessageBox::warning(this, files[i], e.what());
            continue;
        }
        a.enabled = a.detected;
        int j = records.size();
        paths[j] = files[i];
        records.push_back(a);
        table.insertRow(j);
        auto name = new QTableWidgetItem(QIcon(thumb), QFileInfo(files[i]).fileName());
        name->setToolTip(files[i]);
        name->setCheckState(a.enabled ? Qt::Checked : Qt::Unchecked);
        if (!a.detected)
            name->setFlags(name->flags() & ~Qt::ItemIsUserCheckable);
        table.setItem(j, 0, name);
        table.setItem(j, 1, new QTableWidgetItem);
        table.setItem(j, 2, new QTableWidgetItem);
    }
    paths = paths.mid(0, records.size());
    retry.setEnabled(!paths.empty());
    if (!records.empty())
        table.setCurrentCell(0, 0);
    view.setCurrentIndex(1);
    resetResult();
}

void Window::exportFile(QString file) {
    try {
        const auto ext = QFileInfo(file).suffix().toLower();
        if (ext != "json" && ext != "yaml" && ext != "yml")
            throw std::runtime_error("Choose a .json, .yml or .yaml file.");
        const auto format = ext == "json" ? Format::Json : Format::Yaml;
        const auto unit = square.value() == 0 ? Unit::Squares : Unit::Millimeters;
        const auto data =
            ResultExporter::serialize(lens(), unit, result, coverage, records, report, format);
        QSaveFile f(file);
        if (!f.open(QIODevice::WriteOnly) || f.write(data.data(), data.size()) != qint64(data.size()) ||
            !f.commit())
            throw std::runtime_error("Export failed");
    } catch (const std::exception &e) {
        QMessageBox::warning(this, "Export", e.what());
    }
}
