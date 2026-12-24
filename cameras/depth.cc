// The matcher of `eye` as a filter, for make_maps.py: left and right view in (464 x 200 bytes each), disparity out
// (uint16, 1/16 pixel, 0 = unknown).
#include "match.hpp"
#include <cstdio>

int main() {
    static uint8_t in[2][Matcher::W * Matcher::H];
    static uint16_t out[Matcher::W * Matcher::H];
    static Matcher m;
    if (fread(in, 1, sizeof in, stdin) != sizeof in) return 1;
    m.run(in[0], in[1], out);
    Patches().clean(out, Matcher::W, Matcher::H, LEAST_PATCH);
    return fwrite(out, 1, sizeof out, stdout) == sizeof out ? 0 : 1;
}
