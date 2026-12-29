#include "window.hpp"
#include "correction_dialog.hpp"
#include "image_io.hpp"
#include <iostream>
#include <cmath>

static QStringList syntheticBoards(const QTemporaryDir &dir) {
    cv::Mat pattern(280, 400, CV_8U, cv::Scalar(255));
    for (int y = 0; y < 7; ++y)
        for (int x = 0; x < 10; ++x)
            if ((x + y) % 2 == 0)
                cv::rectangle(pattern, {x * 40, y * 40, 40, 40}, cv::Scalar(0), cv::FILLED);
    QStringList paths;
    for (int i = 0; i < 6; ++i) {
        cv::Point2f from[]{{0, 0}, {400, 0}, {400, 280}, {0, 280}};
        float t = i * 9.f;
        cv::Point2f to[]{{80 + t, 80 + t}, {520 - t, 70}, {540, 370 + t}, {100, 395 - t}};
        cv::Mat frame;
        cv::warpPerspective(pattern, frame, cv::getPerspectiveTransform(from, to), {640, 480},
                            cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
        paths << dir.filePath(QString("board%1.png").arg(i));
        calibration::writeImage(std::filesystem::u8path(paths.last().toStdString()), frame);
    }
    return paths;
}

static bool correctPhoto(const QString &file, const QString &photo, bool fisheye) {
    const auto profile = correction::loadProfile(file);
    const auto original = cv::imread(photo.toStdString(), cv::IMREAD_COLOR);
    const auto corrected = profile.rectify(original, calibration::defaultBalance);
    if (profile.fisheye != fisheye || original.size() != corrected.size())
        return false;
    try {
        profile.rectify(original.colRange(0, original.cols - 1), calibration::defaultBalance);
        return false;
    } catch (const std::runtime_error &) {
        return true;
    }
}

int smoke(Window &w, QStringList files) {
    const auto args = QCoreApplication::arguments();
    if (args.size() == 4 && args[1] == "compare") {
        QFile input(args[2]);
        if (!input.open(QIODevice::ReadOnly) || QFile::exists(args[3]))
            return 20;
        cv::FileStorage src(input.readAll().toStdString(),
                            cv::FileStorage::READ | cv::FileStorage::MEMORY);
        w.model.setCurrentIndex(std::string(src["model"]) == "opencv_fisheye");
        cv::Size board;
        src["board"] >> board;
        w.cols.setValue(board.width);
        w.rows.setValue(board.height);
        if (std::string(src["length_unit"]) == "mm")
            w.square.setValue(double(src["square_size"]));
        for (const auto &view : src["images"])
            files << QString::fromStdString(std::string(view["path"]));
        w.importFiles(files);
        if (w.records.size() != size_t(files.size()))
            return 21;
        w.fit.click();
        if (!w.save.isEnabled())
            return 22;
        w.exportFile(args[3]);
        if (!QFile::exists(args[3]) || std::abs(w.result.rms - double(src["rms_px"])) > 1e-5)
            return 23;
        for (int i = 0; i < files.size(); ++i) {
            auto v = src["images"][i];
            auto &a = w.records[i];
            if (a.method != std::string(v["method"]) || a.detected != bool(int(v["detected"])) ||
                a.outlier != bool(int(v["outlier"])) || a.enabled != bool(int(v["enabled"])))
                return 24;
            if (a.detected) {
                std::vector<cv::Point2f> pts;
                v["corners"] >> pts;
                if (cv::norm(a.corners, pts, cv::NORM_INF) > 1e-4 ||
                    std::abs(a.error - double(v["rms_px"])) > 1e-5)
                    return 25;
            }
        }
        return 0;
    }
    if (files.empty()) {
        QTemporaryDir dir;
        if (!dir.isValid())
            return 10;
        files = syntheticBoards(dir);
        w.importFiles(files);
        if (w.selectedCount() != 6 || w.square.value() != 23 || w.balance.value() != 1)
            return 11;
        w.fit.click();
        if (!w.save.isEnabled())
            return 12;
        w.table.item(1, 0)->setCheckState(Qt::Unchecked);
        if (w.save.isEnabled())
            return 13;
        w.fit.click();
        if (!w.save.isEnabled())
            return 14;
        for (auto ext : {"json", "yml"}) {
            auto path = dir.filePath(QString("result.") + ext);
            w.exportFile(path);
            QFile file(path);
            if (!file.open(QIODevice::ReadOnly))
                return 15;
            cv::FileStorage data(file.readAll().toStdString(),
                                 cv::FileStorage::READ | cv::FileStorage::MEMORY);
            if (std::string(data["model"]) != "opencv_pinhole" || int(data["images"][1]["enabled"]) ||
                !data["images"][1]["rvec"].empty() || int(data["images"][2]["index"]) != 2 ||
                data["images"][2]["rvec"].empty())
                return 16;
            if (!correctPhoto(path, files[1], false))
                return 26;
        }
        w.model.setCurrentIndex(1);
        if (w.square.value() != 0 || w.save.isEnabled() || w.fit.isEnabled() || !w.retry.isEnabled() ||
            !w.records.front().corners.empty())
            return 17;
        w.retry.click();
        if (w.selectedCount() != 6 || w.records.front().method != "direct")
            return 18;
        w.cols.setValue(8);
        if (w.fit.isEnabled() || !w.records.front().corners.empty())
            return 19;
        return 0;
    }
    w.model.setCurrentIndex(files.first().startsWith("fish"));
    if (w.fishModel()) {
        w.cols.setValue(8);
    }
    if (files.size() < 4)
        return 1;
    const QString heldOut = files.takeLast();
    w.importFiles(files);
    if (w.records.size() != files.size() || w.table.currentRow() != 0 || w.preview.pixmap().isNull())
        return 5;
    std::cout << "detected " << w.fit.isEnabled() << " " << w.summary.text().toStdString() << std::endl;
    if (!w.fit.isEnabled())
        return 1;
    for (int pass = 0; pass < 2; ++pass) {
        w.fit.click();
        w.grab().save(QString("window%1-%2.png").arg(w.model.currentIndex()).arg(pass));
        if (!w.save.isEnabled())
            return 2;
        std::cout << w.summary.text().toStdString() << std::endl;
        for (int i = 0; i < 4; ++i) {
            w.view.setCurrentIndex(i);
            if (w.preview.pixmap().isNull())
                return 3;
            w.preview.pixmap().save(
                QString("test%1-%2-%3.png").arg(w.model.currentIndex()).arg(pass).arg(i));
        }
        QTemporaryDir exportDir;
        if (!exportDir.isValid())
            return 27;
        const auto path = exportDir.filePath(w.fishModel() ? "fisheye.json" : "pinhole.yml");
        w.exportFile(path);
        if (!correctPhoto(path, heldOut, w.fishModel()))
            return 28;
        std::cout << "Corrected held-out photo " << heldOut.toStdString() << std::endl;
        const auto indices = w.result.indices;
        for (int i : indices) {
            auto &a = w.records[i];
            std::cout << i << " " << a.error << " " << a.outlier << std::endl;
            if (!pass && a.outlier) {
                w.table.item(i, 0)->setCheckState(Qt::Unchecked);
                break;
            }
        }
    }
    if (w.fishModel()) {
        auto &injected = w.records.at(w.result.indices.front());
        for (int i = 0; i < int(injected.corners.size()); ++i)
            injected.corners[i].x += (i % 2 ? 3 : -3);
        w.fit.click();
        std::cout << "Injected error " << injected.error << " flagged " << injected.outlier
                  << std::endl;
        if (!injected.outlier)
            return 4;
    }
    return 0;
}
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    app.setStyle("Fusion");
    const auto args = app.arguments();
    QStringList files;
    if (args.size() != 1 && !(args.size() == 4 && args[1] == "compare")) {
        if (args.size() != 2 || (args[1] != "normal" && args[1] != "fish")) {
            std::cerr << "Usage: smoke normal|fish (run from the sample image directory)\n";
            return 1;
        }
        files = QDir().entryList({args[1] + "*.jpg"}, QDir::Files);
        if (files.empty()) {
            std::cerr << "No matching sample images in the current directory.\n";
            return 1;
        }
    }
    Window w;
    w.setAttribute(Qt::WA_DontShowOnScreen);
    w.show();
    app.processEvents();
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [] {
        if (auto msg = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
            std::cerr << msg->text().toStdString() << std::endl;
            msg->reject();
        }
    });
    timer.start(100);
    return smoke(w, files);
}
