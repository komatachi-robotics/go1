#include "match.hpp"
#include <iostream>

int main() {
    cv::setNumThreads(1);
    FrontMatcher matcher;
    cv::Mat left(200, 232, CV_8U), right;
    cv::randu(left, 0, 256);
    right = cv::Mat::zeros(left.size(), left.type());
    left.colRange(8,232).copyTo(right.colRange(0,224));
    auto depth = matcher.compute(left,right,24.95f);
    int ok = 0;
    for (int y=20; y<180; ++y)
        for (int x=32; x<200; ++x)
            ok += std::abs(int(depth.at<uint16_t>(y,x))-343) <= 8;
    if (ok < 160*168*.98) return 1;
    if (cv::countNonZero(depth.colRange(0,8))) return 3;
    FrontMatcher wide(true);
    right.setTo(0);
    left.colRange(50,232).copyTo(right.colRange(0,182));
    auto close=wide.compute(left,right,24.95f);
    if (cv::countNonZero(cv::abs(close(cv::Rect(80,20,110,160))-55)>1)>350) return 4;
    if (cv::countNonZero((depth>0)&(depth<200))) return 5;
    left.setTo(0); right.setTo(0);
    if (cv::countNonZero(matcher.compute(left,right,24.95f))) return 2;
    std::cout << "synthetic 8px and 50px disparity, occlusion and textureless checks passed\n";
}
