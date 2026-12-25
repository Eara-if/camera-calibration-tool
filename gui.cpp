#include "member_c.hpp"
#include <QtWidgets>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
using namespace fish;

CalibrationResult pinhole(std::vector<ImageRecord>& images, cv::Size board, double square) {
    CalibrationResult r;
    r.board=board;
    r.square=square;
    std::vector<cv::Point3f> grid;
    for(int y=0;y<board.height;++y)
        for(int x=0;x<board.width;++x) grid.emplace_back(x*square,y*square,0);
    std::vector<std::vector<cv::Point2f>> points;
    for(int i=0;i<int(images.size());++i) {
        auto& a=images[i];
        if(!a.enabled || !a.detected) continue;
        r.size=a.size;
        points.push_back(a.corners);
        r.indices.push_back(i);
    }
    if(points.size()<3) throw std::runtime_error("Select at least three detected boards.");
    std::vector<std::vector<cv::Point3f>> objects(points.size(),grid);
    r.rms=cv::calibrateCamera(objects,points,r.size,r.K,r.D,r.rotations,r.translations);
    for(size_t i=0;i<points.size();++i) {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(grid,r.rotations[i],r.translations[i],r.K,r.D,projected);
        double e=cv::norm(projected,points[i])/std::sqrt(double(grid.size()));
        images[r.indices[i]].error=e;
        r.errors.push_back(e);
        r.average+=e/points.size();
    }
    return r;
}

double median(std::vector<double> values) {
    std::sort(values.begin(),values.end());
    return (values[values.size()/2]+values[(values.size()-1)/2])/2;
}

class Window : public QWidget {
    friend int smoke(Window&,QStringList);
    QPushButton load{"Import images"},fit{"Calibrate selected"};
    QPushButton retry{"Re-detect"};
    QLabel balanceLabel{"Fisheye balance"};
    QStringList paths;
    std::vector<ImageRecord> records;
    CalibrationResult result;
    CoverageResult coverage;
    QComboBox model,view;
    QSpinBox cols,rows;
    QDoubleSpinBox square,balance;
    QTableWidget table;
    QLabel preview,summary;
    QPushButton save{"Export parameters"};
    cv::Size board() const { return {cols.value(),rows.value()}; }
    bool fishModel() const { return model.currentIndex()==1; }
    cv::Mat read(int i) {
        QFile file(paths[i]);
        if(!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot open image.");
        auto bytes=file.readAll();
        if(bytes.isEmpty()) throw std::runtime_error("Empty file.");
        cv::Mat img=cv::imdecode(cv::Mat(1,bytes.size(),CV_8U,bytes.data()),cv::IMREAD_COLOR);
        if(img.empty()) throw std::runtime_error("Invalid image.");
        return img;
    }
    void refresh() {
        QSignalBlocker block(table);
        save.setEnabled(!result.K.empty());
        load.setText(records.empty()?"Import images":"Replace images");
        balanceLabel.setVisible(fishModel());
        balance.setVisible(fishModel());
        balance.setEnabled(view.currentIndex()==2 && save.isEnabled());
        int used=std::count_if(records.begin(),records.end(),[](const auto& a){return a.enabled && a.detected;});
        fit.setEnabled(used>=3);
        if(!save.isEnabled()){
            if(view.currentIndex()>1) view.setCurrentIndex(1);
            summary.setText(QString("%1 of %2 selected   |   Minimum 3 detected boards").arg(used).arg(table.rowCount()));
        }
        for(int i=0;i<table.rowCount();++i) {
            auto& a=records[i];
            auto item=table.item(i,1);
            item->setText(!a.detected?"No corners":!a.enabled?"Excluded":a.outlier?"Outlier":"Detected");
        item->setForeground(a.outlier?QBrush(Qt::red):table.palette().text());
            table.item(i,2)->setText(a.error<0?"-":QString::number(a.error,'f',3));
        }
        showImage();
    }
    void resetResult() {
        result=CalibrationResult{};
        summary.setText("Run calibration to see results.");
        for(auto& a:records){ a.error=-1; a.outlier=false; }
        refresh();
    }
    void showImage() {
        preview.clear();
        int i=table.currentRow();
        if(i<0){preview.setText("Import checkerboard images to begin\nSet the inner corner counts first");return;}
        try {
            cv::Mat img=read(i);
            auto& a=records[i];
            if(view.currentIndex()==1 && a.detected)
                cv::drawChessboardCorners(img,board(),a.corners,true);
            if(view.currentIndex()>=2) {
                if(result.K.empty()){preview.setText("Calibrate first");return;}
                if(view.currentIndex()==3) img=coverage.heatmap;
                else if(fishModel()) img=FisheyeCalibrator::rectify(img,result,balance.value());
                else {cv::Mat dst; cv::undistort(img,dst,result.K,result.D);img=dst;}
            }
            QImage q(img.data,img.cols,img.rows,int(img.step),QImage::Format_BGR888);
            preview.setPixmap(QPixmap::fromImage(q).scaled(preview.size(),Qt::KeepAspectRatio,Qt::SmoothTransformation));
        } catch(const std::exception& e){preview.setText(e.what());}
    }
    void run() {
        resetResult();
        try {
            if(std::count_if(records.begin(),records.end(),[](const auto& a){return a.enabled && a.detected;})<3)
                throw std::runtime_error("Select at least three detected boards.");
            auto next=fishModel()?FisheyeCalibrator::fit(records,board(),square.value()):
                                  pinhole(records,board(),square.value());
            coverage=CoverageAnalyzer::analyze(records,next.size);
            double mid=median(next.errors);
            auto deviations=next.errors;
            for(auto& e:deviations) e=std::abs(e-mid);
            double limit=mid+2.5*median(deviations);
            for(auto& a:records) a.outlier=a.error>limit;
            result=next;
            std::ostringstream s;
            s<<std::fixed<<std::setprecision(3)<<next.indices.size()<<" views    |    RMS "<<next.rms<<" px    |    Mean "<<next.average<<" px    |    Coverage "<<coverage.coverage*100<<"%    |    Review above "<<limit<<" px";
            s<<"\nfx "<<next.K.at<double>(0,0)<<"    fy "<<next.K.at<double>(1,1)<<"    cx "<<next.K.at<double>(0,2)<<"    cy "<<next.K.at<double>(1,2)<<"\nD "<<next.D.reshape(1,1);
            if(!coverage.warnings.empty()){
                s<<"\nLow coverage: ";
                for(auto& warning:coverage.warnings) s<<warning.substr(warning.find(':')+1)<<"  ";
            }
            summary.setText(QString::fromStdString(s.str()));
            refresh();
        } catch(const std::exception& e){resetResult();QMessageBox::warning(this,"Calibration",e.what());}
    }
public:
    Window() {
        setWindowTitle("Camera Calibration Tool");
        resize(1160,780);
        summary.setMinimumHeight(96);
        summary.setMaximumHeight(130);
        summary.setAlignment(Qt::AlignLeft|Qt::AlignVCenter);
        setStyleSheet(R"(
            QWidget { font: 10pt 'Segoe UI'; color:#193249; background:#f2f6fa; }
            QPushButton,QComboBox,QSpinBox,QDoubleSpinBox { background:white; border:1px solid #becdda; border-radius:5px; padding:6px; }
            QPushButton:hover { background:#def0ff; }
            QPushButton:disabled { color:#778899; background:#e4ebf1; }
            QPushButton#primary:enabled { background:#086b73; color:white; font-weight:bold; }
            QPushButton#primary:hover { background:#08535b; }
            QTableWidget { background:white; selection-background-color:#cde8f7; selection-color:#102f48; border:1px solid #ccd9e4; }
            QHeaderView::section { background:#e3ecf4; padding:6px; border:none; }
            QLabel#canvas { background:#142738; color:#d3e5f1; border-radius:7px; }
        )");
        fit.setObjectName("primary");
        preview.setObjectName("canvas");
        auto layout=new QVBoxLayout(this);
        auto bar=new QHBoxLayout;
        layout->addLayout(bar);
        model.addItems({"Pinhole","Fisheye"});
        view.addItems({"Original","Corners","Undistorted","Coverage"});
        cols.setRange(2,100); rows.setRange(2,100);
        cols.setValue(9); rows.setValue(6);
        square.setRange(.01,10000);square.setValue(25);
        balance.setRange(0,1);balance.setSingleStep(.1);
        bar->addWidget(&model);
        for(auto pair:std::initializer_list<std::pair<QString,QWidget*>>{
            {"Inner columns",&cols},{"Rows",&rows},{"Square (mm)",&square}}){
            bar->addWidget(new QLabel(pair.first));bar->addWidget(pair.second);
        }
        bar->addWidget(&balanceLabel);bar->addWidget(&balance);
        auto split=new QSplitter;
        layout->addWidget(split,1);
        table.setIconSize(QSize(64,48));
        table.verticalHeader()->setDefaultSectionSize(54);
        table.setColumnCount(3);
        table.setHorizontalHeaderLabels({"Use / Image","Status","RMS (px)"});
        table.horizontalHeader()->setSectionResizeMode(0,QHeaderView::Stretch);
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);
        table.setSelectionBehavior(QAbstractItemView::SelectRows);
        split->addWidget(&table);
        preview.setMinimumSize(400,250);
        preview.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Ignored);
        preview.setAlignment(Qt::AlignCenter);
        split->addWidget(&preview);
        split->setSizes({445,690});
        summary.setTextInteractionFlags(Qt::TextSelectableByMouse);
        summary.setWordWrap(true);
        layout->addWidget(&summary);
        auto actions=new QHBoxLayout;
        layout->addLayout(actions);
        actions->addWidget(&load);actions->addWidget(&fit);actions->addWidget(&view);actions->addWidget(&save);
        connect(&load,&QPushButton::clicked,this,[this]{
            auto files=QFileDialog::getOpenFileNames(this,"Select boards",{},"Images (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)");
            if(files.empty()) return;
            importFiles(files);
        });
        connect(&table,&QTableWidget::itemChanged,this,[this](QTableWidgetItem* item){
            records[item->row()].enabled=item->checkState()==Qt::Checked;resetResult();
        });
        connect(&table,&QTableWidget::itemSelectionChanged,this,[this]{showImage();});
        connect(&fit,&QPushButton::clicked,this,&Window::run);
        connect(&view,&QComboBox::currentIndexChanged,this,[this]{refresh();});
        connect(&balance,&QDoubleSpinBox::valueChanged,this,[this]{showImage();});
        connect(&model,&QComboBox::currentIndexChanged,this,&Window::resetResult);
        connect(&square,&QDoubleSpinBox::valueChanged,this,&Window::resetResult);
        auto detect=&retry;
        actions->insertWidget(1,detect);
        detect->setEnabled(false);
        connect(detect,&QPushButton::clicked,this,[this]{importFiles(paths);});
        for(auto box:{&cols,&rows}) {
            box->setMinimum(3);
            box->setKeyboardTracking(false);
            connect(box,&QSpinBox::valueChanged,this,[this,detect]{
                if(paths.empty()) return;
                detect->setEnabled(true);
                for(auto& a:records){a.enabled=a.detected=false;a.corners.clear();}
                QSignalBlocker block(table);
                for(int i=0;i<table.rowCount();++i){
                    table.item(i,0)->setCheckState(Qt::Unchecked);
                    table.item(i,0)->setFlags(table.item(i,0)->flags() & ~Qt::ItemIsUserCheckable);
                }
                resetResult();
                summary.setText("Board changed. Click Re-detect to update corners.");
            });
        }
        connect(&save,&QPushButton::clicked,this,[this]{
            auto file=QFileDialog::getSaveFileName(this,"Export",{},fishModel()?"JSON (*.json)":"YAML (*.yml)");
            if(!file.isEmpty()) exportFile(file);
        });
        resetResult();
    }
private:
    void importFiles(QStringList files){
            QSignalBlocker block(table);
            resetResult();
            paths=files;records.clear();table.setRowCount(0);
            QProgressDialog progress("Detecting boards","Cancel",0,files.size(),this);
            progress.setWindowModality(Qt::ApplicationModal);
            for(int i=0;i<files.size();++i){
                progress.setValue(i);
                if(progress.wasCanceled()) break;
                ImageRecord a;
                QPixmap thumb;
                a.path=files[i].toStdString();
                try {
                    auto img=read(i);
                    a.size=img.size();
                    thumb=QPixmap::fromImage(QImage(img.data,img.cols,img.rows,int(img.step),QImage::Format_BGR888).scaledToWidth(64));
                    if(!records.empty() && a.size!=records.front().size)
                        throw std::runtime_error("Different resolution");
                    a.detected=cv::findChessboardCornersSB(img,board(),a.corners);
                    a.method=a.detected?"SB":"failed";
                    if(!a.detected){
                        cv::Mat gray;
                        cv::cvtColor(img,gray,cv::COLOR_BGR2GRAY);
                        if(cv::findChessboardCorners(gray,board(),a.corners)){
                            cv::cornerSubPix(gray,a.corners,{5,5},{-1,-1},{3,30,.01});
                            a.detected=true;
                            a.method="classic";
                        }
                    }
                } catch(const std::exception& e){QMessageBox::warning(this,files[i],e.what());continue;}
                a.enabled=a.detected;
                int j=records.size();
                paths[j]=files[i];
                records.push_back(a);
                table.insertRow(j);
                auto name=new QTableWidgetItem(QIcon(thumb),QFileInfo(files[i]).fileName());
                name->setToolTip(files[i]);
                name->setCheckState(a.enabled?Qt::Checked:Qt::Unchecked);
                if(!a.detected) name->setFlags(name->flags() & ~Qt::ItemIsUserCheckable);
                table.setItem(j,0,name);
                table.setItem(j,1,new QTableWidgetItem);
                table.setItem(j,2,new QTableWidgetItem);
            }
            paths=paths.mid(0,records.size());
            retry.setEnabled(!paths.empty());
            if(!records.empty()) table.selectRow(0);
            view.setCurrentIndex(1);
            resetResult();
    }
    void exportFile(QString file){
            try {
                if(fishModel()) ResultExporter::save(std::filesystem::u8path(file.toStdString()),result,coverage,records);
                else {
                    cv::FileStorage out("",cv::FileStorage::WRITE|cv::FileStorage::MEMORY|cv::FileStorage::FORMAT_YAML);
                    out<<"model"<<"pinhole"<<"K"<<result.K<<"D"<<result.D<<"size"<<result.size<<"rms"<<result.rms<<"errors"<<result.errors;
                    auto data=out.releaseAndGetString();
                    QSaveFile f(file);
                    if(!f.open(QIODevice::WriteOnly)||f.write(data.data(),data.size())!=qint64(data.size())||!f.commit())
                        throw std::runtime_error("Export failed");
                }
            }catch(const std::exception& e){QMessageBox::warning(this,"Export",e.what());}
    }
};

#ifndef GUI_TEST
int main(int argc,char** argv){
    QApplication app(argc,argv);
    Window window;
    window.show();
    return app.exec();
}
#endif
