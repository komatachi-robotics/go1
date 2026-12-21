// Standalone front stereo commissioning run. No Unitree SDK or control APIs.
#include "match.hpp"
#include <opencv2/imgcodecs.hpp>
#include <gst/app/gstappsink.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <fstream>
#include <iostream>
#include <memory>

#include "rectify.hpp"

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
    const bool nearReplay = argc==2 && std::string(argv[1])=="--replay-near";
    FrontMatcher matcher(nearReplay);
    cv::Mat left,right;
    if (nearReplay || (argc==2 && std::string(argv[1])=="--replay")) {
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
    cv::Mat gray;
    sensor_msgs::Image msg;
    msg.header.frame_id="komatachi_front_optical";
    msg.encoding="16UC1";
    msg.width=232; msg.height=200; msg.step=464;
    msg.is_bigendian=false;
    msg.data.resize(msg.step*msg.height);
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
        GstMapInfo info{};
        if (!gst_buffer_map(b,&info,GST_MAP_READ)) continue;
        auto unmap=[b](GstMapInfo* m){ gst_buffer_unmap(b,m); };
        std::unique_ptr<GstMapInfo,decltype(unmap)> view(&info,unmap);
        if (info.size!=n) continue;
        cv::Mat jpeg(1,int(n),CV_8U,info.data);
        if (cv::imdecode(jpeg,cv::IMREAD_GRAYSCALE,&gray).empty()) continue;
        view.reset();
        sample.reset();
        rectify.apply(gray,left,right);
        const auto& z=matcher.compute(left,right,rectify.baseline);
        const double currentAge=ros::WallTime::now().toSec()+correction()-stamp;
        if (!(currentAge>=-.005 && currentAge<=.15)) continue;
        msg.header.stamp=ros::Time(stamp);
        CV_Assert(z.isContinuous() && z.total()*z.elemSize()==msg.data.size());
        std::copy_n(z.data,msg.data.size(),msg.data.data());
        pub.publish(msg);
        ++count;
    }
    std::cerr << "front frames " << count << std::endl;
    return count>0 ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
