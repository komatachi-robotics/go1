// Offline only. No ROS, camera, or network access.
#include "match.hpp"
#include "rectify.hpp"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <iostream>

using Clock = std::chrono::steady_clock;
int main(int argc, char** argv) {
    if (argc < 2) return 2;
    Rectifier rectify("maps.bin");
    std::vector<std::vector<uint8_t>> frames;
    for (int i=1; i<argc; ++i) {
        std::ifstream in(argv[i], std::ios::binary);
        frames.emplace_back(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
    std::vector<cv::Mat> refs(frames.size());
    for (int threads : {1,1}) {
        cv::setNumThreads(threads);
        FrontMatcher matcher;
        cv::Mat l,r,gray;
        std::vector<double> times[4];
        for (int i=-6; i<60; ++i) {
            size_t k=(i+6)%frames.size();
            auto t0=Clock::now();
            cv::imdecode(frames[k],cv::IMREAD_GRAYSCALE,&gray);
            auto t1=Clock::now();
            rectify.apply(gray,l,r);
            auto t2=Clock::now();
            const auto& z=matcher.compute(l,r,rectify.baseline);
            auto t3=Clock::now();
            if (refs[k].empty()) refs[k]=z.clone();
            CV_Assert(cv::countNonZero(z!=refs[k])==0);
            if (i<0) continue;
            int j=0;
            for (auto d : {t1-t0,t2-t1,t3-t2,t3-t0})
                times[j++].push_back(std::chrono::duration<double,std::milli>(d).count());
        }
        std::cout << threads << " threads, decode remap match total (median/p95 ms)";
        for (auto& t : times) {
            std::sort(t.begin(),t.end());
            std::cout << " " << t[30] << "/" << t[56];
        }
        std::cout << std::endl;
    }
}
