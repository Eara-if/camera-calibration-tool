#define GUI_TEST
#include "gui.cpp"
#include <iostream>

int smoke(Window& w,QStringList files){
    w.model.setCurrentIndex(files.first().startsWith("fish"));
    if(w.fishModel()){
        w.cols.setValue(8);
    }
    w.importFiles(files);
    if(w.records.size()!=files.size() || w.table.currentRow()!=0 || w.preview.pixmap().isNull()) return 5;
    std::cout<<"detected "<<w.fit.isEnabled()<<" "<<w.summary.text().toStdString()<<std::endl;
    if(!w.fit.isEnabled()) return 1;
    for(int pass=0;pass<2;++pass){
        w.fit.click();
        w.grab().save(QString("window%1-%2.png").arg(w.model.currentIndex()).arg(pass));
        if(!w.save.isEnabled()) return 2;
        std::cout<<w.summary.text().toStdString()<<std::endl;
        for(int i=0;i<4;++i){
            w.view.setCurrentIndex(i);
            if(w.preview.pixmap().isNull()) return 3;
            w.preview.pixmap().save(QString("test%1-%2-%3.png").arg(w.model.currentIndex()).arg(pass).arg(i));
        }
        w.exportFile(QString("test%1-%2").arg(w.model.currentIndex()).arg(pass)+(w.fishModel()?".json":".yml"));
        const auto indices=w.result.indices;
        for(int i:indices){
            auto& a=w.records[i];
            std::cout<<i<<" "<<a.error<<" "<<a.outlier<<std::endl;
            if(!pass && a.outlier){
                w.table.item(i,0)->setCheckState(Qt::Unchecked);
                break;
            }
        }
    }
    if(w.fishModel()){
        for(int i=0;i<int(w.records[0].corners.size());++i)
            w.records[0].corners[i].x+=(i%2?3:-3);
        w.fit.click();
        std::cout<<"Injected error "<<w.records[0].error<<" flagged "<<w.records[0].outlier<<std::endl;
        if(!w.records[0].outlier) return 4;
    }
    return 0;
}
int main(int argc,char** argv){
    QApplication app(argc,argv);
    app.setStyle("Fusion");
    const auto args=app.arguments();
    if(args.size()!=2 || (args[1]!="normal" && args[1]!="fish")){
        std::cerr<<"Usage: smoke normal|fish (run from the sample image directory)\n";
        return 1;
    }
    const auto files=QDir().entryList({args[1]+"*.jpg"},QDir::Files);
    if(files.empty()){
        std::cerr<<"No matching sample images in the current directory.\n";
        return 1;
    }
    Window w;
    w.setAttribute(Qt::WA_DontShowOnScreen);
    w.show();
    app.processEvents();
    QTimer timer;
    QObject::connect(&timer,&QTimer::timeout,[]{
        if(auto msg=qobject_cast<QMessageBox*>(QApplication::activeModalWidget())){
            std::cerr<<msg->text().toStdString()<<std::endl;
            msg->reject();
        }
    });
    timer.start(100);
    return smoke(w,files);
}
