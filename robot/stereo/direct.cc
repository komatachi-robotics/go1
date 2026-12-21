// Standalone front stereo commissioning run. No Unitree SDK or control APIs.
#include "match.hpp"
#include <opencv2/imgcodecs.hpp>
#include <gst/app/gstappsink.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <fstream>
#include <iostream>
#include <memory>

struct Rectifier {
    cv::Mat maps[2][2];
    float baseline = 0;
    explicit Rectifier(const char* path) {
        std::ifstream file(path, std::ios::binary);
        char magic[4];
        file.read(magic,4);
        file.read(reinterpret_cast<char*>(&baseline),4);
        if (!file || std::string(magic,4)!="F232" || !(baseline>=20 && baseline<=30))
            throw std::runtime_error("invalid front calibration");
        for (auto& m : maps) {
            cv::Mat u(200,232,CV_32F), v(200,232,CV_32F);
            for (auto a : {u,v}) file.read(reinterpret_cast<char*>(a.data),a.total()*4);
            if (!file || !cv::checkRange(u,true,nullptr,0,464) || !cv::checkRange(v,true,nullptr,0,400))
                throw std::runtime_error("invalid remap");
            cv::convertMaps(u,v,m[0],m[1],CV_16SC2);
        }
    }
    void apply(const cv::Mat& gray, cv::Mat& left, cv::Mat& right) {
        CV_Assert(gray.size()==cv::Size(928,400) && gray.type()==CV_8U);
        cv::remap(gray.colRange(0,464),right,maps[0][0],maps[0][1],cv::INTER_LINEAR);
        cv::remap(gray.colRange(464,928),left,maps[1][0],maps[1][1],cv::INTER_LINEAR);
    }
};

struct Source {
    GstElement *pipeline=nullptr, *sink=nullptr;
    ~Source() {
        if (pipeline) gst_element_set_state(pipeline,GST_STATE_NULL);
        if (sink) gst_object_unref(sink);
        if (pipeline) gst_object_unref(pipeline);
    }
    void start() {
        GError* error=nullptr;
        pipeline=gst_parse_launch("v4l2src device=/dev/video1 ! image/jpeg,width=928,height=400,framerate=30/1 "
                                  "! appsink name=eyes max-buffers=1 drop=true sync=false",&error);
        if (error || !pipeline) throw std::runtime_error("cannot build front pipeline");
        sink=gst_bin_get_by_name(GST_BIN(pipeline),"eyes");
        if (!sink || gst_element_set_state(pipeline,GST_STATE_PLAYING)==GST_STATE_CHANGE_FAILURE)
            throw std::runtime_error("front camera unavailable");
    }
};

double correction() {
    double offset, expiry;
    std::ifstream file("clock");
    const double now=ros::SteadyTime::now().toSec();
    if (!(file>>offset>>expiry) || !std::isfinite(offset) || !(expiry>now && expiry<=now+71))
        throw std::runtime_error("clock unavailable");
    return offset;
}

int main(int argc, char** argv) try {
    cv::setNumThreads(1);
    Rectifier rectify("maps.bin");
    FrontMatcher matcher;
    cv::Mat left,right;
    if (argc==2 && std::string(argv[1])=="--replay") {
        std::vector<uint8_t> jpeg((std::istreambuf_iterator<char>(std::cin)),{});
        rectify.apply(cv::imdecode(jpeg,cv::IMREAD_GRAYSCALE),left,right);
        auto z=matcher.compute(left,right,rectify.baseline);
        std::cout.write(reinterpret_cast<const char*>(z.data),z.total()*2);
        return 0;
    }
    if (argc!=2 || std::string(argv[1])!="--trial") return 2;
    gst_init(nullptr,nullptr);
    ros::init(argc,argv,"komatachi_stereo");
    ros::NodeHandle node;
    auto pub=node.advertise<sensor_msgs::Image>("/komatachi/front/depth_mm",1);
    correction();
    Source src;
    src.start();
    auto begin=ros::SteadyTime::now();
    uint64_t previous=0;
    int count=0;
    while (ros::ok() && (ros::SteadyTime::now()-begin).toSec()<20) {
        std::unique_ptr<GstSample,decltype(&gst_sample_unref)> sample(
            gst_app_sink_try_pull_sample(GST_APP_SINK(src.sink),2*GST_SECOND),gst_sample_unref);
        if (!sample) throw std::runtime_error("capture timeout");
        GstBuffer* b=gst_sample_get_buffer(sample.get());
        if (!b || !GST_BUFFER_PTS_IS_VALID(b) || GST_BUFFER_PTS(b)<=previous) continue;
        previous=GST_BUFFER_PTS(b);
        GstClock* clock=gst_element_get_clock(src.pipeline);
        if (!clock) throw std::runtime_error("no camera clock");
        const auto capture=gst_element_get_base_time(src.pipeline)+previous;
        const double age=(double(gst_clock_get_time(clock))-double(capture))/GST_SECOND;
        gst_object_unref(clock);
        if (!(age>=-.005 && age<=.15)) continue;
        const double stamp=ros::WallTime::now().toSec()+correction()-age;
        const auto n=gst_buffer_get_size(b);
        if (n<4 || n>1048576) continue;
        std::vector<uint8_t> jpeg(n);
        if (gst_buffer_extract(b,0,jpeg.data(),n)!=n) continue;
        rectify.apply(cv::imdecode(jpeg,cv::IMREAD_GRAYSCALE),left,right);
        auto z=matcher.compute(left,right,rectify.baseline);
        if (count==30 || count==150 || count==300) {
            std::ofstream out("pair-"+std::to_string(count)+".jpg",std::ios::binary);
            out.write(reinterpret_cast<const char*>(jpeg.data()),n);
        }
        sensor_msgs::Image msg;
        msg.header.frame_id="komatachi_front_optical";
        msg.header.stamp=ros::Time(stamp);
        msg.encoding="16UC1";
        msg.width=z.cols; msg.height=z.rows; msg.step=z.cols*2;
        msg.is_bigendian=false;
        msg.data.assign(z.data,z.data+z.total()*2);
        pub.publish(msg);
        ++count;
    }
    std::cerr << "front frames " << count << std::endl;
    return count>0 ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
