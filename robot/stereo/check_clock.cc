#include "capture_clock.hpp"
#include <cassert>
#include <iostream>

int main() {
    CaptureClock c;
    auto convert=[&](int64_t us,double offset,double expiry) {
        return c.translate(us,100000000,1000000000,100000002,offset,expiry);
    };
    assert(convert(99960000,1.,170.)==1000959999);
    auto reject=[&](int64_t us,double offset,double expiry) {
        try { convert(us,offset,expiry); }
        catch (const std::runtime_error&) { return; }
        throw std::runtime_error("accepted invalid timestamp");
    };
    reject(99960000,1.,170.);
    reject(99970000,1.006,170.);
    reject(99970000,1.,146.);
    reject(99970000,1.,171.);
    reject(99970000,NAN,170.);
    reject(99970000,1.,NAN);
    reject(100000001,1.,170.);
    CaptureClock fresh;
    try { fresh.translate(99000000,100000000,1000000000,100000002,1.,170.); }
    catch (const std::runtime_error&) { std::cout<<"clock checks passed\n"; return 0; }
    return 1;
}
