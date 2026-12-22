// Linux USB stereo reader. No camera SDK, ROS, network service or command output.
#include "fast_bm.hpp"
#include "capture_clock.hpp"
#include "sampling.hpp"
#include <opencv2/imgcodecs.hpp>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <system_error>

using Clock = std::chrono::steady_clock;
struct Port { int nano; const char *usb; };
constexpr Port ports[] = {{13,"3.2"},{13,"3.1"},{14,"3.2"},{14,"2"},{15,"3"}};

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

bool local_board(int nano) {
    ifaddrs *list=nullptr;
    if (getifaddrs(&list)) return false;
    std::unique_ptr<ifaddrs,decltype(&freeifaddrs)> guard(list,freeifaddrs);
    for (auto p=list; p; p=p->ifa_next) {
        if (!p->ifa_addr || p->ifa_addr->sa_family!=AF_INET || strcmp(p->ifa_name,"eth0")) continue;
        auto ip=reinterpret_cast<sockaddr_in*>(p->ifa_addr)->sin_addr.s_addr;
        if (ntohl(ip)==(0xc0a87b00u+unsigned(nano))) return true;
    }
    return false;
}

struct Camera {
    struct Mapping {
        void* address=MAP_FAILED;
        size_t length=0;
        ~Mapping() { if (address!=MAP_FAILED) munmap(address,length); }
    };
    Mapping maps[4];
    int fd=-1;
    unsigned count=0;
    bool running=false;
    v4l2_buf_type type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
    Camera()=default;
    Camera(const Camera&)=delete;
    ~Camera() {
        if (running) ioctl(fd,VIDIOC_STREAMOFF,&type);
        if (fd>=0) close(fd);
    }
    void request(unsigned long code,void *arg) {
        int rc;
        do rc=ioctl(fd,code,arg); while (rc<0 && errno==EINTR);
        if (rc<0) throw std::system_error(errno,std::generic_category(),"V4L2");
    }
    void open_port(Port port,bool capture) {
        check(local_board(port.nano),"wrong Nano for this camera");
        const auto path=std::string("/dev/v4l/by-path/platform-70090000.xusb-usb-0:")+
            port.usb+":1.0-video-index0";
        fd=open(path.c_str(),(capture?O_RDWR:O_RDONLY)|O_NONBLOCK|O_CLOEXEC);
        if (fd<0) throw std::system_error(errno,std::generic_category(),path);
        v4l2_capability cap{};
        request(VIDIOC_QUERYCAP,&cap);
        check(std::string(reinterpret_cast<char*>(cap.driver))=="uvcvideo" &&
              std::string(reinterpret_cast<char*>(cap.bus_info))==std::string("usb-70090000.xusb-")+port.usb,
              "unexpected camera driver or USB path");
        v4l2_format fmt{};
        fmt.type=type;
        request(VIDIOC_G_FMT,&fmt);
        auto &pix=fmt.fmt.pix;
        if (capture) {
            pix.width=928; pix.height=400; pix.pixelformat=V4L2_PIX_FMT_MJPEG;
            pix.field=V4L2_FIELD_ANY;
            request(VIDIOC_S_FMT,&fmt);
            v4l2_streamparm rate{};
            rate.type=type;
            rate.parm.capture.timeperframe={1,30};
            request(VIDIOC_S_PARM,&rate);
            auto interval=rate.parm.capture.timeperframe;
            check(interval.numerator && interval.denominator==30*interval.numerator,
                  "expected 30 fps");

        }
        check(pix.width==928 && pix.height==400 && pix.pixelformat==V4L2_PIX_FMT_MJPEG,
              "expected 928x400 MJPEG");
        std::cerr << "nano" << port.nano << " USB " << port.usb << " 928x400 MJPEG\n";
    }
    v4l2_buffer buffer() const {
        v4l2_buffer b{};
        b.type=type; b.memory=V4L2_MEMORY_MMAP;
        return b;
    }
    void start() {
        v4l2_requestbuffers req{};
        req.type=type; req.memory=V4L2_MEMORY_MMAP; req.count=4;
        request(VIDIOC_REQBUFS,&req);
        count=req.count;
        check(count>=2 && count<=4,"unexpected V4L2 queue");
        for (unsigned i=0;i<count;++i) {
            auto b=buffer(); b.index=i;
            request(VIDIOC_QUERYBUF,&b);
            auto &m=maps[i];
            m.length=b.length;
            m.address=mmap(nullptr,b.length,PROT_READ|PROT_WRITE,MAP_SHARED,fd,b.m.offset);
            check(m.address!=MAP_FAILED,"camera mmap failed");
            request(VIDIOC_QBUF,&b);
        }
        request(VIDIOC_STREAMON,&type);
        running=true;
    }
};

struct Depth {
    float baseline;
    Sampler sampling;
    FastBM matcher;
    cv::Mat left,right,gray;
    explicit Depth(const Rectifier& ref):baseline(ref.baseline),sampling(ref) {}
    const cv::Mat& decode(void* data,size_t n) {
        check(n>=4 && n<=1048576,"invalid JPEG length");
        const auto *p=static_cast<const unsigned char*>(data);
        check(p[0]==255 && p[1]==216 && p[n-2]==255 && p[n-1]==217,"incomplete JPEG");
        cv::Mat jpeg(1,int(n),CV_8U,data);
        check(!cv::imdecode(jpeg,cv::IMREAD_GRAYSCALE,&gray).empty(),"bad JPEG");
        sampling.apply(gray,left,right);
        return matcher.compute(left,right,baseline);
    }
    void emit(const cv::Mat &z) {
        check(z.isContinuous() && z.total()*z.elemSize()==92800,"bad depth");
        std::cout.write(reinterpret_cast<const char*>(z.data),92800).flush();
        check(bool(std::cout),"output closed");
    }
};

int main(int argc,char** argv) try {
    CaptureClock timing;
    if (argc==3 && std::string(argv[1])=="--clock") {
        std::cout<<timing.read(CaptureClock::micros(CLOCK_MONOTONIC),argv[2])<<"\n";
        return 0;
    }
    const bool timed=argc==5 && std::string(argv[1])=="--timed";
    check(argc==4 || timed,"usage: native MODE ID cameraN.map [clock for --timed]");
    std::string mode=argv[1],id=argv[2];
    check(id.size()==1 && id[0]>='1' && id[0]<='5',"bad camera id");
    int index=id[0]-'1';
    cv::setNumThreads(1);
    Depth depth{Rectifier(argv[3],"K23"+id)};
    if (mode=="--replay") {
        std::vector<char> input(1048577);
        std::cin.read(input.data(),input.size());
        depth.emit(depth.decode(input.data(),std::cin.gcount()));
        return 0;
    }
    const bool measure=mode=="--measure";
    check(timed || measure || mode=="--trial" || mode=="--probe","bad mode");
    if (timed) timing.read(CaptureClock::micros(CLOCK_MONOTONIC),argv[4]);
    Camera cam;
    cam.open_port(ports[index],mode!="--probe");
    if (mode=="--probe") return 0;
    alarm(15); // Also bound a stalled output pipe in the short commissioning run.
    cam.start();
    auto until=Clock::now()+std::chrono::seconds(10);
    int64_t previous=0;
    unsigned frames=0, dropped=0;
    if (measure) std::cout<<"sequence,capture_us,ready_us,compute_us,valid_pixels\n";
    while (Clock::now()<until) {
        pollfd f{cam.fd,POLLIN,0};
        int rc=poll(&f,1,previous?1000:3500);
        if (rc<0 && errno==EINTR) continue;
        if (rc<0) throw std::system_error(errno,std::generic_category(),"poll");
        check(rc>0,"capture timeout");
        check(f.revents&POLLIN,"camera not readable");
        auto b=cam.buffer();
        cam.request(VIDIOC_DQBUF,&b);
        check(b.index<cam.count && b.bytesused<=cam.maps[b.index].length,"camera buffer bounds");
        if (!frames && !dropped)
            std::cerr<<"first buffer "<<b.bytesused<<" bytes, flags "<<b.flags<<", sequence "<<b.sequence<<"\n";
        check((b.flags&V4L2_BUF_FLAG_TIMESTAMP_MASK)==V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
              "camera clock not monotonic");
        const int64_t us=int64_t(b.timestamp.tv_sec)*1000000+b.timestamp.tv_usec;
        const auto fresh=[us] {
            timespec ts{};
            if (clock_gettime(CLOCK_MONOTONIC,&ts)) return false;
            auto age=int64_t(ts.tv_sec)*1000000+ts.tv_nsec/1000-us;
            return age>=0 && age<=150000;
        };
        bool emitted=false;
        if (!(b.flags&V4L2_BUF_FLAG_ERROR) && us>previous && fresh()) {
            previous=us;
            auto start=Clock::now();
            auto& z=depth.decode(cam.maps[b.index].address,b.bytesused);
            if (fresh()) {
                if (measure) {
                    auto compute=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start).count();
                    timespec ts{};
                    check(clock_gettime(CLOCK_MONOTONIC,&ts)==0,"missing clock");
                    int64_t ready=int64_t(ts.tv_sec)*1000000+ts.tv_nsec/1000;
                    std::cout<<b.sequence<<","<<us<<","<<ready<<","<<compute<<","<<cv::countNonZero(z)<<"\n";
                    // Only the explicit commissioning mode records calibration pairs.
                    if (frames==30 || frames==120 || frames==220) {
                        auto path="sample-"+std::to_string(frames)+".jpg";
                        int file=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
                        check(file>=0,"cannot create exclusive calibration sample");
                        auto bytes=write(file,cam.maps[b.index].address,b.bytesused);
                        check(close(file)==0 && bytes==b.bytesused,"short sample write");
                    }
                } else {
                    if (timed) {
                        // LE header, version 1. Do not pipe this into a raw depth worker.
                        const int64_t stamp=timing.read(us,argv[4]);
                        uint32_t header[4]={0x3144544bU,uint32_t(index+1),b.sequence,92800};
                        std::cout.write(reinterpret_cast<const char*>(header),sizeof(header));
                        std::cout.write(reinterpret_cast<const char*>(&us),sizeof(us));
                        std::cout.write(reinterpret_cast<const char*>(&stamp),sizeof(stamp));
                    }
                    depth.emit(z);
                }
                emitted=true;
            }
        }
        cam.request(VIDIOC_QBUF,&b);
        if (emitted) ++frames; else ++dropped;
    }
    std::cerr<<"frames "<<frames<<" dropped "<<dropped<<"\n";
    return frames?0:1;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
