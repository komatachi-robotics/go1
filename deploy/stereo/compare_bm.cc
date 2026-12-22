#include "fast_bm.hpp"
#include "match.hpp"
#include "sampling.hpp"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <iostream>
using Clock=std::chrono::steady_clock;

int main(int argc,char** argv) {
    cv::setNumThreads(1);
    FrontMatcher ref;
    FastBM fast;
    cv::Mat l(200,232,CV_8U),r=l.clone(),gray;
    int bad=0;
    auto compare=[&](float baseline) {
        auto &a=ref.compute(l,r,baseline);
        auto &b=fast.compute(l,r,baseline);
        int n=cv::countNonZero(a!=b);
        if (n && !bad) {
            std::vector<cv::Point> diff;
            cv::findNonZero(a!=b,diff);
            for (int i=0;i<std::min(n,8);++i)
                std::cerr<<diff[i]<<" old "<<a.at<uint16_t>(diff[i])<<" new "<<b.at<uint16_t>(diff[i])<<"\n";
        }
        bad+=n;
    };
    for (int i=0;i<32;++i) {
        cv::randu(l,0,256);
        cv::randu(r,0,256);
        if (i<16) l.colRange(i,232).copyTo(r.colRange(0,232-i));
        if (i==30) { l.setTo(0); r.setTo(0); }
        if (i==31) { l/=128; r/=128; }
        compare(20.f+float(i%11));
    }
    for (int i=0;i<32;++i) {
        cv::randu(l,0,256);
        cv::randu(r,0,256);
        int d=3+i%11;
        l.colRange(d,232).copyTo(r.colRange(0,232-d));
        cv::randu(r.colRange(90,115),0,256);
        l.rowRange(75,100).setTo(128);
        r.rowRange(75,100).setTo(128);
        compare(24.95f);
    }
    std::cout<<"synthetic mismatches "<<bad<<std::endl;
    if (bad) return 1;
    if (argc<4 || std::string(argv[1]).size()!=1 || argv[1][0]<'1' || argv[1][0]>'5') return 2;
    Rectifier rectify(argv[2],std::string("K23")+argv[1]);
    Sampler sampling(rectify);
    cv::Mat fl,fr;
    std::vector<std::vector<uint8_t>> frames;
    for (int i=3;i<argc;++i) {
        std::ifstream in(argv[i],std::ios::binary);
        frames.emplace_back(std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>());
        cv::imdecode(frames.back(),cv::IMREAD_GRAYSCALE,&gray);
        rectify.apply(gray,l,r);
        sampling.apply(gray,fl,fr);
        CV_Assert(cv::countNonZero(l!=fl)==0 && cv::countNonZero(r!=fr)==0);
        compare(rectify.baseline);
    }
    std::cout<<"total mismatches "<<bad<<std::endl;
    if (bad) return 1;
    std::vector<double> elapsed[2],matching[2];
    for (int i=0;i<66;++i) for (int j=0;j<2;++j) {
        int f=j^(i%2);
        auto start=Clock::now();
        cv::imdecode(frames[i%frames.size()],cv::IMREAD_GRAYSCALE,&gray);
        if(f) sampling.apply(gray,l,r); else rectify.apply(gray,l,r);
        auto mid=Clock::now();
        if (f) fast.compute(l,r,rectify.baseline);
        else ref.compute(l,r,rectify.baseline);
        auto end=Clock::now();
        if (i>=6) {
            elapsed[f].push_back(std::chrono::duration<double,std::milli>(end-start).count());
            matching[f].push_back(std::chrono::duration<double,std::milli>(end-mid).count());
        }
    }
    for (int i=0;i<2;++i) {
        auto &v=elapsed[i],&m=matching[i];
        std::sort(v.begin(),v.end());std::sort(m.begin(),m.end());
        std::cout<<(i?"NEON":"OpenCV")<<" match "<<m[30]<<" total median "<<v[30]
                 <<" p95 "<<v[56]<<" >33ms "<<(v.end()-std::upper_bound(v.begin(),v.end(),1000./30))<<std::endl;
    }
    return bad?1:0;
}
