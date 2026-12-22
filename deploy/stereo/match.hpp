#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <array>

// Axial depth in mm. Zero means unknown. Reuses all frame buffers.
class FrontMatcher {
    static cv::Ptr<cv::StereoBM> create(int disparities) {
        auto m = cv::StereoBM::create(disparities, 9);
        m->setUniquenessRatio(12);
        m->setTextureThreshold(12);
        return m;
    }
    cv::Ptr<cv::StereoBM> bm;
    cv::Mat a, b, l, r, depth;
    std::array<uint16_t,1025> mm{};
    float baseline = 0;
    const int minimum;
public:
    // The wider search is for offline near-field evaluation only.
    explicit FrontMatcher(bool nearField=false)
        : bm(create(nearField ? 64 : 16)), minimum(nearField ? 50 : 200) {}
    const cv::Mat& compute(const cv::Mat& left, const cv::Mat& right, float baseline_mm) {
        CV_Assert(left.type()==CV_8U && right.type()==CV_8U &&
                  left.size()==cv::Size(232,200) && right.size()==left.size() &&
                  baseline_mm >= 20 && baseline_mm <= 30);
        if (baseline != baseline_mm) {
            baseline = baseline_mm;
            for (size_t d=1; d<mm.size(); ++d) {
                const float z = 110.f*16.f*baseline/d;
                mm[d] = z>=minimum && z<=1000 ? uint16_t(z+.5f) : 0;
            }
        }
        bm->compute(left,right,a);
        cv::flip(right,r,1);
        cv::flip(left,l,1);
        bm->compute(r,l,b);
        depth.create(a.size(),CV_16U);
        for (int y=0; y<a.rows; ++y) {
            auto out=depth.ptr<uint16_t>(y);
            auto first=a.ptr<int16_t>(y);
            auto back=b.ptr<int16_t>(y);
            for (int x=0; x<a.cols; ++x) {
                out[x]=0;
                const int d=first[x];
                if (d<=0 || d>=int(mm.size()) || !mm[d]) continue;
                const int u=x-((d+8)>>4);
                if (u<0) continue;
                const int other=back[a.cols-1-u];
                if (other>0 && std::abs(d-other)<=16) out[x]=mm[d];
            }
        }
        return depth;
    }
};
