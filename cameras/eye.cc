// One stereo camera of the Go1: USB pictures in, ground points for go1d out. No ROS, no camera SDK.
//
//   eye camera1.map 192.168.123.161:8015[,host:port] [frames per second]
//   eye --file camera1.map pair.jpg > points     one picture: x y z of each point, m, in the trunk frame
//   eye --bench camera1.map pair.jpg
//
// Points: cells of 2.5 cm around the robot, as in crates/go1-proto/src/points.rs. The left eye in colour also goes
// into shared memory 9000 + number, where go1-cam reads it.
#include "match.hpp"
#include <opencv2/imgcodecs.hpp>
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/shm.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

constexpr int W = Matcher::W, H = Matcher::H, RAW_W = 1856, RAW_H = 800;
void check(bool ok, const std::string &what) { if (!ok) throw std::runtime_error(what + (errno ? std::string(": ") + strerror(errno) : "")); }
double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

/// The file of make_maps.py.
struct Eye {
    struct Head { char magic[4]; int32_t number; float fb, fx, fy, turn[9], at[3]; char usb[16]; } head;
    std::vector<uint32_t> table[2]; // offset in the raw picture << 10 | 5 bit y | 5 bit x
    explicit Eye(const char *path) {
        std::ifstream f(path, std::ios::binary);
        f.read(reinterpret_cast<char *>(&head), sizeof head);
        errno = 0;
        check(bool(f) && !memcmp(head.magic, "EYE1", 4) && head.fb > 2 && head.fb < 9 && head.number > 0 && head.number < 6, std::string("bad map ") + path);
        for (auto &t : table) {
            t.resize(W * H);
            f.read(reinterpret_cast<char *>(t.data()), W * H * 4);
            check(bool(f), "short map");
            for (auto e : t) check((e >> 10) % RAW_W < RAW_W - 1 && (e >> 10) / RAW_W < RAW_H - 1, "bad map entry");
        }
    }
    void view(int side, const uint8_t *raw, uint8_t *out) const {
        for (auto e : table[side]) {
            const uint8_t *p = raw + (e >> 10);
            const int fx = e & 31, fy = (e >> 5) & 31, a = p[0] * 32 + (p[1] - p[0]) * fx, b = p[RAW_W] * 32 + (p[RAW_W + 1] - p[RAW_W]) * fx;
            *out++ = uint8_t((a * 32 + (b - a) * fy + 512) >> 10);
        }
    }
};

struct Stereo {
    static constexpr float CELL = 0.025f, NEAR = 0.2f, FAR = 2.5f;
    static constexpr int N = 240;
    Patches patches;
    const Eye &eye;
    std::vector<Matcher> match{2};
    cv::Mat gray;
    std::vector<uint8_t> left, right;
    std::vector<uint16_t> disparity;
    struct Cell { float sum, high, low; int n; };
    std::vector<Cell> cells;
    std::vector<float> points;
    double time[3];
    explicit Stereo(const Eye &e) : eye(e), left(W * H), right(W * H), disparity(W * H), cells(N * N) {}

    void run(uint8_t *jpeg, size_t n) {
        const double t0 = now();
        errno = 0;
        check(!cv::imdecode(cv::Mat(1, int(n), CV_8U, jpeg), cv::IMREAD_GRAYSCALE, &gray).empty() && gray.cols == RAW_W && gray.rows == RAW_H && gray.isContinuous(), "bad picture");
        const double t1 = now();
        std::thread other([&] { eye.view(0, gray.data, right.data()); });
        eye.view(1, gray.data, left.data());
        other.join();
        other = std::thread([&] { match[1].run(left.data(), right.data(), disparity.data(), H / 2, H); });
        match[0].run(left.data(), right.data(), disparity.data(), 0, H / 2);
        other.join();
        const double t2 = now();
        patches.clean(disparity.data(), W, H, LEAST_PATCH);
        project();
        time[0] = t1 - t0; time[1] = t2 - t1; time[2] = now() - t2;
    }

    void project() {
        std::fill(cells.begin(), cells.end(), Cell{0, -9, 9, 0});
        const auto &h = eye.head;
        const int least = int(16 * h.fb / FAR), most = int(16 * h.fb / NEAR);
        for (int v = 0; v < H; ++v) for (int u = 0; u < W; ++u) {
            const int d = disparity[size_t(v * W + u)];
            if (d < least || d > most) continue;
            const float z = 16 * h.fb / float(d), x = (float(u) - (W - 1) / 2.f) / h.fx * z, y = (float(v) - (H - 1) / 2.f) / h.fy * z;
            const float px = h.turn[0] * x + h.turn[1] * y + h.turn[2] * z + h.at[0], py = h.turn[3] * x + h.turn[4] * y + h.turn[5] * z + h.at[1],
                        pz = h.turn[6] * x + h.turn[7] * y + h.turn[8] * z + h.at[2];
            if (pz < -1.f) continue; // a mirror image in a shiny floor
            // The robot's own body and legs.
            if (std::fabs(px) < .36f && std::fabs(py) < .24f && pz > -.26f) continue;
            const int i = int(std::floor(px / CELL)) + N / 2, j = int(std::floor(py / CELL)) + N / 2;
            if (i < 0 || j < 0 || i >= N || j >= N) continue;
            Cell &c = cells[size_t(i * N + j)];
            c.sum += pz; c.high = std::max(c.high, pz); c.low = std::min(c.low, pz); ++c.n;
        }
        points.clear();
        for (int i = 0; i < N * N; ++i) {
            const Cell &c = cells[size_t(i)];
            if (c.n < 3) continue; // single pixels are noise
            const float mean = c.sum / float(c.n), z = c.high - c.low > .05f ? c.high : mean; // an edge: its top counts
            for (float p : {(float(i / N - N / 2) + .5f) * CELL, (float(i % N - N / 2) + .5f) * CELL, z}) points.push_back(p);
        }
    }
};

struct Camera {
    int fd = -1;
    std::vector<std::pair<void *, size_t>> maps;
    v4l2_buffer buffer{};
    void ask(unsigned long code, void *arg, const char *what) { int r; do r = ioctl(fd, code, arg); while (r < 0 && errno == EINTR); check(r >= 0, what); }
    Camera(const std::string &usb, unsigned rate) {
        const std::string path = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:" + usb + ":1.0-video-index0";
        fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        check(fd >= 0, path);
        v4l2_format f{};
        f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        f.fmt.pix.width = RAW_W; f.fmt.pix.height = RAW_H; f.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        ask(VIDIOC_S_FMT, &f, "format");
        errno = 0;
        check(f.fmt.pix.width == RAW_W && f.fmt.pix.height == RAW_H, "camera refuses 1856 x 800");
        v4l2_streamparm p{};
        p.type = f.type;
        p.parm.capture.timeperframe = {1, rate};
        ask(VIDIOC_S_PARM, &p, "frame rate");
        v4l2_requestbuffers q{};
        q.type = f.type; q.memory = V4L2_MEMORY_MMAP; q.count = 4;
        ask(VIDIOC_REQBUFS, &q, "buffers");
        for (unsigned i = 0; i < q.count; ++i) {
            v4l2_buffer b = empty();
            b.index = i;
            ask(VIDIOC_QUERYBUF, &b, "buffer");
            void *m = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            check(m != MAP_FAILED, "mmap");
            maps.push_back({m, b.length});
            ask(VIDIOC_QBUF, &b, "queue");
        }
        ask(VIDIOC_STREAMON, &f.type, "start");
    }
    static v4l2_buffer empty() { v4l2_buffer b{}; b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP; return b; }
    /// The newest picture. Older ones go back unread.
    bool newest(int wait_ms) {
        pollfd p{fd, POLLIN, 0};
        if (poll(&p, 1, wait_ms) <= 0) return false;
        bool have = false;
        for (;;) {
            v4l2_buffer b = empty();
            int r; do r = ioctl(fd, VIDIOC_DQBUF, &b); while (r < 0 && errno == EINTR);
            if (r < 0) { check(errno == EAGAIN, "camera"); return have; }
            if (have) give_back();
            buffer = b; have = true;
        }
    }
    void give_back() { ask(VIDIOC_QBUF, &buffer, "queue"); }
    /// Seconds since the picture was taken.
    double age() const { timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t); return double(t.tv_sec - buffer.timestamp.tv_sec) + double(t.tv_nsec) * 1e-9 - double(buffer.timestamp.tv_usec) * 1e-6; }
};

/// The place where go1-cam reads pictures: status word, then 464 x 400 BGR.
struct Shown {
    uint8_t *p = nullptr;
    cv::Mat full;
    explicit Shown(int number) {
        const int id = shmget(9000 + number, 4 + 464 * 400 * 3, IPC_CREAT | 0666);
        if (id >= 0) { void *m = shmat(id, nullptr, 0); if (m != reinterpret_cast<void *>(-1)) p = static_cast<uint8_t *>(m); }
        if (!p) fprintf(stderr, "no shared memory: go1-cam will not show this camera\n");
    }
    void show(uint8_t *jpeg, size_t n) {
        if (!p) return;
        cv::imdecode(cv::Mat(1, int(n), CV_8U, jpeg), cv::IMREAD_COLOR, &full); // this OpenCV ignores IMREAD_REDUCED
        errno = 0;
        check(full.cols == RAW_W && full.rows == RAW_H, "bad colour picture");
        uint8_t *out = p + 4;
        for (int y = 0; y < RAW_H; y += 2) {
            const uint8_t *a = full.ptr(y) + 3 * RAW_W / 2, *b = full.ptr(y + 1) + 3 * RAW_W / 2;
            for (int x = 0; x < RAW_W / 2; x += 2, a += 6, b += 6) for (int k = 0; k < 3; ++k) *out++ = uint8_t((a[k] + a[k + 3] + b[k] + b[k + 3] + 2) / 4);
        }
    }
};

std::vector<uint8_t> read_file(const char *path) {
    std::ifstream f(path, std::ios::binary);
    errno = 0;
    check(bool(f), std::string("cannot read ") + path);
    return {std::istreambuf_iterator<char>(f), {}};
}

int main(int argc, char **argv) try {
    cv::setNumThreads(1);
    const std::string mode = argc > 1 ? argv[1] : "";
    if (argc == 4 && (mode == "--file" || mode == "--bench")) {
        const Eye eye(argv[2]);
        Stereo s(eye);
        auto jpeg = read_file(argv[3]);
        if (mode == "--file") {
            s.run(jpeg.data(), jpeg.size());
            for (size_t i = 0; i < s.points.size(); i += 3) printf("%.4f %.4f %.4f\n", s.points[i], s.points[i + 1], s.points[i + 2]);
            return 0;
        }
        double sum[3] = {};
        for (int i = 0; i < 40; ++i) { s.run(jpeg.data(), jpeg.size()); for (int k = 0; k < 3; ++k) sum[k] += s.time[k] * 1e3 / 40; }
        printf("decode %.1f ms, rectify and match %.1f ms, points %.1f ms\n", sum[0], sum[1], sum[2]);
        return 0;
    }
    check(argc == 3 || argc == 4, "usage: eye camera.map host:port[,host:port] [frames per second]");
    const Eye eye(argv[1]);
    // The chin camera sends nothing at 30 per second. At 20 and 60 it does.
    const unsigned rate = argc == 4 ? unsigned(std::stoi(argv[3])) : eye.head.number == 2 ? 20 : 30;
    std::vector<sockaddr_in> to;
    std::stringstream list(argv[2]);
    for (std::string a; std::getline(list, a, ',');) {
        sockaddr_in s{};
        const size_t c = a.find(':');
        s.sin_family = AF_INET;
        errno = 0;
        check(c != std::string::npos && inet_pton(AF_INET, a.substr(0, c).c_str(), &s.sin_addr) == 1, "bad address " + a);
        s.sin_port = htons(uint16_t(std::stoi(a.substr(c + 1))));
        to.push_back(s);
    }
    const int out = socket(AF_INET, SOCK_DGRAM, 0);
    check(out >= 0, "socket");
    Stereo s(eye);
    Shown shown(eye.head.number);
    Camera camera(eye.head.usb, rate);
    uint32_t number = 0;
    int frames = 0, bad = 0;
    double stage[4] = {}, show = 0, report = now(), age_sum = 0, age_max = 0, busy = 0;
    for (;;) {
        // An ended program is started again by systemd, with the camera reset.
        errno = 0;
        check(camera.newest(3000), "no picture for 3 s");
        const double t = now();
        auto *jpeg = static_cast<uint8_t *>(camera.maps[camera.buffer.index].first);
        const size_t n = camera.buffer.bytesused;
        const bool whole = !(camera.buffer.flags & V4L2_BUF_FLAG_ERROR) && n > 1000 && jpeg[0] == 0xff && jpeg[1] == 0xd8;
        try {
            errno = 0;
            check(whole, "damaged picture");
            s.run(jpeg, n);
            for (size_t i = 0; i < s.points.size() || i == 0; i += 690) {
                uint8_t b[8 + 6 * 230];
                const size_t k = std::min<size_t>(690, s.points.size() - i);
                if (!k) break;
                memcpy(b, "G1PT", 4); ++number; memcpy(b + 4, &number, 4);
                for (size_t j = 0; j < k; ++j) { const auto v = int16_t(std::lround(s.points[i + j] * 1000)); memcpy(b + 8 + 2 * j, &v, 2); }
                for (const auto &a : to) sendto(out, b, 8 + 2 * k, MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&a), sizeof a);
            }
            const double age = camera.age();
            for (int k = 0; k < 3; ++k) stage[k] += s.time[k] * 1e3;
            stage[3] += (age - (now() - t)) * 1e3;
            age_sum += age; age_max = std::max(age_max, age); ++frames;
            if (now() > show) { shown.show(jpeg, n); show = now() + .2; }
            bad = 0;
        } catch (const std::exception &e) {
            fprintf(stderr, "%s\n", e.what());
            if (++bad > 30) throw;
        }
        camera.give_back();
        busy += now() - t;
        if (now() - report > 10 && frames) {
            fprintf(stderr, "camera %d: %.1f per second, picture to points %.0f ms, worst %.0f ms (wait %.0f, decode %.0f, match %.0f, points %.0f), %zu points, %.0f %% of the time at work\n", eye.head.number,
                    frames / (now() - report), age_sum / frames * 1e3, age_max * 1e3, stage[3] / frames, stage[0] / frames, stage[1] / frames, stage[2] / frames, s.points.size() / 3, busy / (now() - report) * 100);
            report = now(); age_sum = age_max = busy = 0; frames = 0; std::fill(stage, stage + 4, 0.);
        }
    }
} catch (const std::exception &e) {
    fprintf(stderr, "eye: %s\n", e.what());
    return 1;
}
