#pragma once
#include "rectify.hpp"
#include <vector>

// The calibration never changes during capture. Cache offsets into one
// 928-wide image and the exact 5-bit interpolation fractions per pixel.
class Sampler {
    std::vector<uint32_t> table[2];
    void eye(const uint8_t* src,int index,cv::Mat& dst) const {
        dst.create(200,232,CV_8U);
        CV_Assert(dst.isContinuous());
        auto out=dst.ptr<uint8_t>();
        for (auto entry:table[index]) {
            auto p=src+(entry>>10);
            const int fx=entry&31, fy=(entry>>5)&31;
            int a=p[0]*32+(p[1]-p[0])*fx;
            int b=p[928]*32+(p[929]-p[928])*fx;
            *out++=uint8_t((a*32+(b-a)*fy+512)>>10);
        }
    }
public:
    explicit Sampler(const Rectifier& ref) {
        for (int i=0;i<2;++i) {
            table[i].reserve(232*200);
            for (int y=0;y<200;++y) {
                const auto xy=ref.maps[i][0].ptr<cv::Vec2s>(y);
                const auto f=ref.maps[i][1].ptr<uint16_t>(y);
                for (int x=0;x<232;++x) {
                    const int u=xy[x][0], v=xy[x][1];
                    CV_Assert(u>=0 && u<463 && v>=0 && v<399 && f[x]<1024);
                    table[i].push_back(((v*928+u+i*464)<<10)|f[x]);
                }
            }
        }
    }
    void apply(const cv::Mat& gray,cv::Mat& left,cv::Mat& right) const {
        CV_Assert(gray.size()==cv::Size(928,400) && gray.type()==CV_8U && gray.isContinuous());
        eye(gray.ptr<uint8_t>(),0,right);
        eye(gray.ptr<uint8_t>(),1,left);
    }
};
