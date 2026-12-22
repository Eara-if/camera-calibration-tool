#include "member_c.hpp"
#include <fstream>
#include <numeric>
using namespace cv;
using namespace std;
namespace fish {
CalibrationResult FisheyeCalibrator::fit(vector<ImageRecord>& images,Size board,double square) {
    if(board.width<3 || board.height<3 || !(square>0 && isfinite(square)))
        throw invalid_argument("Invalid board or square size");
    CalibrationResult r;
    r.board=board;
    r.square=square;
    vector<Point3d> grid;
    for(int y=0;y<board.height;y++)
        for(int x=0;x<board.width;x++) grid.emplace_back(x*square,y*square,0);
    vector<vector<Point2d>> points;
    for(int i=0;i<(int)images.size();i++){
        auto& a=images[i];
        if(!a.enabled || !a.detected) continue;
        if(points.empty()) r.size=a.size;
        if(a.size!=r.size || r.size.empty() || a.corners.size()!=grid.size())
            throw invalid_argument("Inconsistent size or corner count: "+a.path);
        points.emplace_back(a.corners.begin(),a.corners.end());
        r.indices.push_back(i);
    }
    if(points.size()<3) throw runtime_error("Need at least three full boards");
    vector<vector<Point3d>> objects(points.size(),grid);
    string message="Invalid calibration";
    bool valid=false;
    for(double ratio:{.25,.20,.32,.45}){
        double f=r.size.width*ratio;
        r.K=(Mat_<double>(3,3)<<f,0,r.size.width*.5,0,f,r.size.height*.5,0,0,1);
        r.D=Mat::zeros(4,1,CV_64F);
        try {
            r.rms=fisheye::calibrate(objects,points,r.size,r.K,r.D,r.rotations,r.translations,
                fisheye::CALIB_FIX_K3|fisheye::CALIB_FIX_K4|
                fisheye::CALIB_FIX_SKEW|fisheye::CALIB_RECOMPUTE_EXTRINSIC|
                fisheye::CALIB_CHECK_COND|fisheye::CALIB_USE_INTRINSIC_GUESS,
                TermCriteria(3,100,1e-8));
            if(isfinite(r.rms)&&checkRange(r.K)&&checkRange(r.D)&&
               r.K.at<double>(0,0)>0&&r.K.at<double>(1,1)>0){ valid=true; break; }
        } catch(const cv::Exception& e){message=e.what();}
    }
    if(!valid) throw runtime_error(message);
    for(auto& a:images) a.error=-1;
    for(size_t i=0;i<points.size();i++){
        vector<Point2d> projected;
        fisheye::projectPoints(grid,projected,r.rotations[i],r.translations[i],r.K,r.D);
        double error=norm(points[i],projected)/sqrt(double(grid.size()));
        images[r.indices[i]].error=error;
        r.errors.push_back(error);
        r.average+=error/points.size();
    }
    return r;
}

Mat FisheyeCalibrator::rectify(const Mat& src,const CalibrationResult& r,double balance){
    if(src.size()!=r.size || !(balance>=0 && balance<=1))
        throw invalid_argument("Check image size and balance [0,1]");
    Mat P,x,y,out;
    // Circular frames include black borders. Use a bounded perspective FOV
    // instead of extrapolating from the sensor's unusable edge pixels.
    double f=.5*r.size.width/tan((95+46*balance)*CV_PI/360);
    P=(Mat_<double>(3,3)<<f,0,r.size.width*.5,0,f,r.size.height*.5,0,0,1);
    fisheye::initUndistortRectifyMap(r.K,r.D,Mat::eye(3,3,CV_64F),P,r.size,CV_16SC2,x,y);
    remap(src,out,x,y,INTER_LINEAR);
    return out;
}

CoverageResult CoverageAnalyzer::analyze(const vector<ImageRecord>& images,Size size){
    CoverageResult c;
    c.counts=Mat::zeros(9,16,CV_32S);
    for(const auto& a:images) if(a.enabled&&a.detected){
        if(a.size!=size) throw invalid_argument("Mixed resolutions");
        for(auto p:a.corners){
            if(!(p.x>=0&&p.y>=0&&p.x<size.width&&p.y<size.height))
                throw invalid_argument("Corner outside image");
            c.counts.at<int>(int(p.y*9.0/size.height),int(p.x*16.0/size.width))++;
        }
    }
    c.coverage=countNonZero(c.counts)/144.;
    auto check=[&](Rect box,string label){
        if(countNonZero(c.counts(box))*2<box.area()) c.warnings.push_back("Low coverage: "+label);
    };
    check({0,0,4,3},"top left"); check({12,0,4,3},"top right");
    check({0,6,4,3},"bottom left"); check({12,6,4,3},"bottom right");
    check({6,3,4,3},"center");
    check({0,0,16,1},"top edge"); check({0,8,16,1},"bottom edge");
    check({0,0,1,9},"left edge"); check({15,0,1,9},"right edge");
    Mat colors;
    normalize(c.counts,colors,0,255,NORM_MINMAX,CV_8U);
    applyColorMap(colors,colors,COLORMAP_VIRIDIS);
    colors.setTo(Scalar(38,28,22),c.counts==0);
    resize(colors,c.heatmap,{1120,630},0,0,INTER_NEAREST);
    for(int y=0;y<9;y++) for(int x=0;x<16;x++){
        Rect cell(x*70,y*70,70,70);
        rectangle(c.heatmap,cell,Scalar(65,58,52));
        int n=c.counts.at<int>(y,x);
        if(!n) continue;
        string label=to_string(n);
        Point pos(x*70+35-int(label.size())*6,y*70+42);
        putText(c.heatmap,label,pos,0,.6,Scalar::all(0),3,LINE_AA);
        putText(c.heatmap,label,pos,0,.6,Scalar::all(255),1,LINE_AA);
    }
    return c;
}

void ResultExporter::save(const filesystem::path& file,const CalibrationResult& r,
                          const CoverageResult& c,const vector<ImageRecord>& images){
    FileStorage s("result.json",FileStorage::WRITE|FileStorage::MEMORY);
    s<<"model"<<"opencv_fisheye"<<"image_size"<<r.size<<"board"<<r.board
     <<"square_size"<<r.square<<"K"<<r.K<<"D"<<r.D<<"rms_px"<<r.rms
     <<"mean_view_rms_px"<<r.average<<"coverage"<<c.coverage<<"grid"<<c.counts
     <<"warnings"<<c.warnings<<"images"<<"[";
    size_t j=0;
    for(int i=0;i<(int)images.size();i++){
        auto& a=images[i];
        s<<"{"<<"path"<<a.path<<"method"<<a.method<<"detected"<<int(a.detected)
         <<"enabled"<<int(a.enabled)<<"outlier"<<int(a.outlier);
        if(j<r.indices.size()&&i==r.indices[j]){
            s<<"rms_px"<<r.errors[j]<<"rvec"<<r.rotations[j]<<"tvec"<<r.translations[j]
             <<"corners"<<a.corners;
            ++j;
        }
        s<<"}";
    }
    s<<"]";
    ofstream out(file);
    out.exceptions(ios::badbit|ios::failbit);
    out<<s.releaseAndGetString();
    out.close();
}
}
