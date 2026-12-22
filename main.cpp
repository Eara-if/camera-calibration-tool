#include "member_c.hpp"
#include <fstream>
#include <iostream>
using namespace std;
using namespace cv;
using namespace fish;
namespace fs=std::filesystem;

Mat readImage(const fs::path& path,int mode){
    ifstream in(path,ios::binary);
    vector<uchar> data((istreambuf_iterator<char>(in)),{});
    if(data.empty()) throw runtime_error("Cannot read "+path.u8string());
    return imdecode(data,mode);
}
void writeImage(fs::path path,const Mat& image){
    vector<uchar> data;
    if(!imencode(".png",image,data)) throw runtime_error("PNG encoding failed");
    ofstream out(path,ios::binary);
    out.exceptions(ios::failbit|ios::badbit);
    out.write((const char*)data.data(),data.size());
    out.close();
}

// Standalone detector for the CLI. The GUI can pass its own original-image corners.
void detect(const Mat& gray,Size board,ImageRecord& a){
    a.size=gray.size();
    if(findChessboardCornersSB(gray,board,a.corners)){
        a.method="direct";
        a.detected=true;
        return;
    }
    double f=gray.cols*.25,cx=gray.cols*.5,cy=gray.rows*.5;
    Mat K=(Mat_<double>(3,3)<<f,0,cx,0,f,cy,0,0,1);
    Vec4d D(-.08,0,0,0);
    for(double scale:{.58,1.0}){
        Mat P=K.clone(),flat;
        P.at<double>(0,0)=P.at<double>(1,1)=f*scale;
        fisheye::undistortImage(gray,flat,K,D,P,a.size);
        vector<Point2f> p;
        if(!findChessboardCornersSB(flat,board,p)) continue;
        for(auto& v:p) v=Point2f((v.x-cx)/(f*scale),(v.y-cy)/(f*scale));
        fisheye::distortPoints(p,a.corners,K,D);
        cornerSubPix(gray,a.corners,{5,5},{-1,-1},TermCriteria(3,30,.01));
        a.method="remapped";
        a.detected=true;
        return;
    }
    // The traditional quad detector can recover strongly foreshortened boards.
    for(double scale:{1.,.75,.5,1.25}){
        Mat scaled;
        resize(gray,scaled,Size(),scale,scale,INTER_AREA);
        if(!findChessboardCorners(scaled,board,a.corners,
                            CALIB_CB_ADAPTIVE_THRESH|CALIB_CB_NORMALIZE_IMAGE)) continue;
        for(auto& p:a.corners){
            p.x=(p.x+.5)*gray.cols/scaled.cols-.5;
            p.y=(p.y+.5)*gray.rows/scaled.rows-.5;
        }
        cornerSubPix(gray,a.corners,{5,5},{-1,-1},TermCriteria(3,30,.01));
        a.method="classic";
        a.detected=true;
        return;
    }
    a.corners.clear();
}

int main(int argc,char** argv) try {
    if(argc<3 || argc>7) throw invalid_argument("fish INPUT OUTPUT [cols rows square balance]");
    Size board(argc>3?stoi(argv[3]):9,argc>4?stoi(argv[4]):6);
    double square=argc>5?stod(argv[5]):1,balance=argc>6?stod(argv[6]):1.0;
    fs::path dir=argv[2];
    vector<fs::path> paths;
    for(auto& item:fs::directory_iterator(argv[1])){
        string ext=item.path().extension().string();
        for(char& ch:ext) ch=tolower((unsigned char)ch);
        if(item.is_regular_file()&&(ext==".jpg"||ext==".jpeg"||ext==".png"))
            paths.push_back(item.path());
    }
    sort(paths.begin(),paths.end());
    vector<ImageRecord> images;
    for(auto& path:paths){
        ImageRecord a;
        a.path=path.u8string();
        Mat gray=readImage(path,IMREAD_GRAYSCALE);
        if(gray.empty()) throw runtime_error("Decode failed: "+a.path);
        if(!images.empty()&&gray.size()!=images.front().size)
            throw runtime_error("Mixed resolutions: "+a.path);
        detect(gray,board,a);
        cout<<a.path<<" "<<a.method<<endl;
        images.push_back(a);
    }
    auto r=FisheyeCalibrator::fit(images,board,square);
    auto c=CoverageAnalyzer::analyze(images,r.size);
    Mat original=readImage(paths[r.indices.front()],IMREAD_COLOR);
    Mat corrected=FisheyeCalibrator::rectify(original,r,balance);
    fs::create_directories(dir);
    ResultExporter::save(dir/"result.json",r,c,images);
    writeImage(dir/"coverage.png",c.heatmap);
    writeImage(dir/"rectified.png",corrected);
    Mat comparison;
    hconcat(original,corrected,comparison);
    resize(comparison,comparison,Size(),.4,.4,INTER_AREA);
    writeImage(dir/"comparison.png",comparison);
    cout<<r.indices.size()<<"/"<<images.size()<<" RMS "<<r.rms<<" coverage "<<c.coverage<<endl;
    cout<<r.K<<endl<<r.D<<endl;
    for(auto& warning:c.warnings) cout<<warning<<endl;
    return 0;
} catch(const exception& e){
    cerr<<e.what()<<endl;
    return 1;
}
