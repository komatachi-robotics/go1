#pragma once
#include <cmath>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

// Input times are Linux CLOCK_MONOTONIC. Only this diagnostic output
// uses Pi wall time. The host clock itself is never set.
struct CaptureClock {
    int64_t last_stamp = 0, last_bridge = 0;
    static int64_t micros(clockid_t id) {
        timespec t{};
        if (clock_gettime(id,&t)) throw std::runtime_error("clock unavailable");
        return int64_t(t.tv_sec)*1000000+t.tv_nsec/1000;
    }
    int64_t translate(int64_t capture,int64_t before,int64_t wall,int64_t after,
                      double offset,double expires) {
        const double age = after/1e6+70.-expires; // sync.py stores sample + 70 s
        if (!std::isfinite(offset) || std::abs(offset)>1e9 || !(age>=0 && age<=23.)
            || before<0 || after<before || after-before>1000 || capture<0
            || capture>before || after-capture>150000 || wall<0 || wall>5000000000000000LL)
            throw std::runtime_error("invalid or stale timing");
        const int64_t bridge = wall-before-(after-before)/2+std::llround(offset*1e6);
        const int64_t stamp = capture+bridge;
        if (stamp<=last_stamp || (last_stamp && std::abs(bridge-last_bridge)>5000))
            throw std::runtime_error("clock discontinuity");
        last_stamp=stamp;
        last_bridge=bridge;
        return stamp;
    }
    int64_t read(int64_t capture,const std::string& path) {
        std::ifstream input(path);
        double offset,expires;
        std::string extra;
        if (!(input>>offset>>expires) || (input>>extra))
            throw std::runtime_error("invalid clock file");
        const auto before=micros(CLOCK_MONOTONIC);
        const auto wall=micros(CLOCK_REALTIME);
        return translate(capture,before,wall,micros(CLOCK_MONOTONIC),offset,expires);
    }
};
