// Matcher against known shifts and against its own definition, whole and in two bands. Needs an ARM processor only.
#include "match.hpp"
#include <cstdio>
#include <memory>
#include <random>
#include <vector>

int main() {
    constexpr int W = Matcher::W, H = Matcher::H;
    auto m = std::make_unique<Matcher>();
    std::mt19937 rng(1);
    std::vector<uint8_t> left(W * H), right(W * H);
    std::vector<uint16_t> out(W * H), bands(W * H);
    for (int shift : {1, 3, 8, 20, 29}) {
        for (auto &v : left) v = uint8_t(rng());
        for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) right[y * W + x] = x + shift < W ? left[y * W + x + shift] : 0;
        m->run(left.data(), right.data(), out.data());
        int good = 0, all = 0;
        for (int y = 5; y < H - 5; ++y) for (int x = 40; x < W - 40; ++x) { ++all; good += std::abs(out[y * W + x] - 16 * shift) <= 3; }
        if (good < all * 98 / 100) { printf("shift %d: only %d of %d\n", shift, good, all); return 1; }
        m->run(left.data(), right.data(), bands.data(), 0, H / 2);
        m->run(left.data(), right.data(), bands.data(), H / 2, H);
        int differ = 0;
        for (int i = 0; i < W * H; ++i) differ += out[i] != bands[i];
        if (differ) { printf("shift %d: two bands differ in %d pixels\n", shift, differ); return 1; }
    }
    // Parts of a pixel, on a smooth picture: no bias, and noise below half a pixel.
    std::vector<int> row(16 * W + 4000);
    for (int part = 0; part <= 16; part += 4) {
        for (int y = 0; y < H; ++y) {
            if (y % 6 == 0) for (size_t i = 0; i < row.size(); ++i) row[i] = i % 48 ? row[i - 1] : int(rng() % 256);
            auto at = [&](int p) { int s = 24; for (int k = 0; k < 48; ++k) s += row[size_t(p + k)]; return uint8_t(s / 48); };
            for (int x = 0; x < W; ++x) { left[y * W + x] = at(16 * x); right[y * W + x] = at(16 * x + 112 + part); }
        }
        m->run(left.data(), right.data(), out.data());
        int all = 0, near = 0;
        double sum = 0;
        for (int y = 5; y < H - 5; ++y) for (int x = 40; x < W - 40; ++x) if (out[y * W + x]) {
            const int e = out[y * W + x] - 112 - part;
            ++all;
            if (std::abs(e) <= 8) { ++near; sum += e; }
        }
        if (all < 50000 || near < all * 95 / 100 || std::abs(sum / near) > .5) { printf("part %d/16: %d of %d, mean error %.2f\n", part, near, all, sum / near); return 1; }
    }
    std::fill(left.begin(), left.end(), 90); right = left;
    m->run(left.data(), right.data(), out.data());
    for (auto v : out) if (v) { puts("distance on a blank wall"); return 1; }
    // Patches: a slope stays, a small island on it and one alone go.
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) out[y * W + x] = x < W / 2 ? uint16_t(100 + y) : 0;
    for (int y = 50; y < 62; ++y) for (int x = 50; x < 62; ++x) out[y * W + x] = out[y * W + x + W / 2] = 400;
    Patches().clean(out.data(), W, H, LEAST_PATCH);
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
        const bool island = y >= 50 && y < 62 && x >= 50 && x < 62;
        if (out[y * W + x] != (x < W / 2 && !island ? 100 + y : 0)) { printf("patches: wrong at %d, %d\n", x, y); return 1; }
    }
    puts("matcher check passed");
}
