#pragma once
#include <opencv2/imgproc.hpp>
#include <fstream>

struct Rectifier {
    cv::Mat maps[2][2];
    float baseline = 0;
    explicit Rectifier(const char* path, const std::string& expected="F232") {
        std::ifstream file(path, std::ios::binary);
        char magic[4];
        file.read(magic,4);
        file.read(reinterpret_cast<char*>(&baseline),4);
        if (!file || std::string(magic,4)!=expected || !(baseline>=20 && baseline<=30))
            throw std::runtime_error("invalid camera calibration");
        for (auto& m : maps) {
            cv::Mat u(200,232,CV_32F), v(200,232,CV_32F);
            for (auto a : {u,v}) file.read(reinterpret_cast<char*>(a.data),a.total()*4);
            if (!file || !cv::checkRange(u,true,nullptr,0,464) || !cv::checkRange(v,true,nullptr,0,400))
                throw std::runtime_error("invalid remap");
            cv::convertMaps(u,v,m[0],m[1],CV_16SC2);
        }
        if (file.peek()!=std::ifstream::traits_type::eof()) throw std::runtime_error("trailing calibration data");
    }
    void apply(const cv::Mat& gray, cv::Mat& left, cv::Mat& right) {
        CV_Assert(gray.size()==cv::Size(928,400) && gray.type()==CV_8U);
        cv::remap(gray.colRange(0,464),right,maps[0][0],maps[0][1],cv::INTER_LINEAR);
        cv::remap(gray.colRange(464,928),left,maps[1][0],maps[1][1],cv::INTER_LINEAR);
    }
};
