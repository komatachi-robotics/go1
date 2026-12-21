#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

// Same 16-disparity bidirectional check as tools/stereo_replay.py.
// Optical axial depth in mm. Zero always means unknown.
class FrontMatcher {
    cv::Ptr<cv::StereoBM> bm = cv::StereoBM::create(16, 9);
    cv::Mat a, b, l, r, depth;
public:
    FrontMatcher() {
        bm->setUniquenessRatio(12);
        bm->setTextureThreshold(12);
    }
    const cv::Mat& compute(const cv::Mat& left, const cv::Mat& right, float baseline_mm) {
        CV_Assert(left.type()==CV_8U && right.type()==CV_8U &&
                  left.size()==cv::Size(232,200) && right.size()==left.size() &&
                  baseline_mm >= 20 && baseline_mm <= 30);
        bm->compute(left, right, a);
        cv::flip(right,r,1);
        cv::flip(left,l,1);
        bm->compute(r,l,b);
        depth.create(a.size(), CV_16U);
        for (int y=0; y<a.rows; ++y) {
            auto out = depth.ptr<uint16_t>(y);
            auto first = a.ptr<int16_t>(y);
            auto back = b.ptr<int16_t>(y);
            for (int x=0; x<a.cols; ++x) {
                out[x] = 0;
                const int d = first[x];
                if (d <= 0) continue;
                const int u = x - ((d+8)>>4);
                if (u < 0) continue;
                const int other = back[a.cols-1-u];
                if (other <= 0 || std::abs(d-other)>16) continue;
                const float mm = 110.f*16.f*baseline_mm/d;
                if (mm>=200 && mm<=1000) out[x] = uint16_t(mm+.5f);
            }
        }
        return depth;
    }
};
