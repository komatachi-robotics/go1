// Block matching for one rectified pair, 464 x 200, 32 disparities, 9 x 9 blocks, ARM NEON.
// Cost: absolute difference of the clipped horizontal gradient. Each NEON lane is one candidate,
// from disparity 31 down to 0. Checks: texture, uniqueness, and the way back from right to left.
#pragma once
#include <arm_neon.h>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

constexpr int LEAST_PATCH = 200; // pixels

/// Set small patches to 0 = unknown: a wrong match makes a patch about as large as one block, a surface a large one.
/// A patch: neighbours whose disparity differs by at most 1 pixel.
class Patches {
public:
    void clean(uint16_t *z, int w, int h, int least) {
        seen_.assign(size_t(w * h), 0);
        for (int s = 0; s < w * h; ++s) {
            if (!z[s] || seen_[size_t(s)]) continue;
            patch_.assign(1, s);
            seen_[size_t(s)] = 1;
            for (size_t k = 0; k < patch_.size(); ++k) {
                const int i = patch_[k], x = i % w;
                const auto look = [&](int j) {
                    if (z[j] && !seen_[size_t(j)] && std::abs(z[i] - z[j]) <= 16) { seen_[size_t(j)] = 1; patch_.push_back(j); }
                };
                if (x) look(i - 1);
                if (x + 1 < w) look(i + 1);
                if (i >= w) look(i - w);
                if (i + w < w * h) look(i + w);
            }
            if (int(patch_.size()) < least) for (int i : patch_) z[i] = 0;
        }
    }

private:
    std::vector<uint8_t> seen_;
    std::vector<int> patch_;
};

class Matcher {
public:
    static constexpr int W = 464, H = 200, D = 32, R = 4;
    /// `out`: disparity in 1/16 pixel, 0 = unknown. Only the rows from..to are written: one Matcher per thread.
    void run(const uint8_t *left, const uint8_t *right, uint16_t *out, int from = 0, int to = H) {
        from_ = std::max(0, from - R); to_ = std::min(H, to + R);
        memset(out + W * from, 0, size_t(W * (to - from)) * sizeof *out);
        gradient(left, a_);
        gradient(right, b_);
        pass<false>(a_, b_, out);
        for (int y = from_; y < to_; ++y) { std::reverse(a_[y], a_[y] + W); std::reverse(b_[y], b_[y] + W); }
        pass<true>(b_, a_, out);
    }

private:
    struct Cost { uint16x8_t v[4]; };
    struct Row { uint8x16_t v[2]; };
    int from_, to_;
    uint8_t a_[H][W], b_[H][W];
    Cost vertical_[W];
    Row ring_[2 * R + 1][W];

    void gradient(const uint8_t *src, uint8_t (*dst)[W]) const {
        for (int y = from_; y < to_; ++y) {
            const uint8_t *a = src + W * (y ? y - 1 : 1), *b = src + W * y, *c = src + W * (y + 1 == H ? H - 2 : y + 1);
            uint8_t *o = dst[y];
            o[0] = o[W - 1] = 31;
            int x = 1;
            for (; x + 8 < W; x += 8) {
                auto d = [&](const uint8_t *p) { return vreinterpretq_s16_u16(vsubl_u8(vld1_u8(p + x + 1), vld1_u8(p + x - 1))); };
                int16x8_t g = vaddq_s16(vaddq_s16(d(a), d(c)), vshlq_n_s16(d(b), 1));
                g = vminq_s16(vmaxq_s16(vaddq_s16(g, vdupq_n_s16(31)), vdupq_n_s16(0)), vdupq_n_s16(62));
                vst1_u8(o + x, vreinterpret_u8_s8(vmovn_s16(g)));
            }
            for (; x < W - 1; ++x) o[x] = uint8_t(std::min(62, std::max(0, a[x + 1] - a[x - 1] + 2 * (b[x + 1] - b[x - 1]) + c[x + 1] - c[x - 1] + 31)));
        }
    }

    /// Best disparity in 1/16 pixel, or 0 when another candidate is nearly as good.
    static int best(const Cost &c) {
        static const uint16_t first[8] = {0, 1, 2, 3, 4, 5, 6, 7};
        const int m = vminvq_u16(vminq_u16(vminq_u16(c.v[0], c.v[1]), vminq_u16(c.v[2], c.v[3])));
        const uint16x8_t least = vdupq_n_u16(uint16_t(m)), limit = vdupq_n_u16(uint16_t(m + m / 8)), eight = vdupq_n_u16(8), one = vdupq_n_u16(1);
        uint16x8_t index = vld1q_u16(first), low = vdupq_n_u16(0xffff);
        for (auto v : c.v) { low = vminq_u16(low, vorrq_u16(index, vmvnq_u16(vceqq_u16(v, least)))); index = vaddq_u16(index, eight); }
        const int i = vminvq_u16(low);
        const uint16x8_t centre = vdupq_n_u16(uint16_t(i));
        index = vld1q_u16(first);
        uint16x8_t rival = vdupq_n_u16(0);
        for (auto v : c.v) {
            rival = vorrq_u16(rival, vandq_u16(vcleq_u16(v, limit), vcgtq_u16(vabdq_u16(index, centre), one)));
            index = vaddq_u16(index, eight);
        }
        if (vmaxvq_u16(rival) || i == 0 || i == D - 1) return 0;
        uint16_t cost[D];
        for (int k = 0; k < 4; ++k) vst1q_u16(cost + 8 * k, c.v[k]);
        const int before = cost[i - 1], after = cost[i + 1], span = 2 * (std::max(before, after) - m);
        return (D - 1 - i) * 16 + (span ? (16 * (after - before) + (after > before ? span / 2 : -span / 2)) / span : 0);
    }

    template <bool back> void pass(uint8_t (*a)[W], uint8_t (*b)[W], uint16_t *out) {
        memset(vertical_, 0, sizeof vertical_);
        memset(ring_, 0, sizeof ring_);
        int texture[W] = {};
        for (int y = from_; y < to_; ++y) {
            Row *ring = ring_[y % (2 * R + 1)];
            const uint8_t *l = a[y], *r = b[y];
            for (int x = D - 1; x < W; ++x) {
                const uint8x16_t p = vdupq_n_u8(l[x]);
                const Row now = {{vabdq_u8(p, vld1q_u8(r + x - 31)), vabdq_u8(p, vld1q_u8(r + x - 15))}}, old = ring[x];
                Cost &v = vertical_[x];
                for (int k = 0; k < 2; ++k) {
                    v.v[2 * k] = vsubw_u8(vaddw_u8(v.v[2 * k], vget_low_u8(now.v[k])), vget_low_u8(old.v[k]));
                    v.v[2 * k + 1] = vsubw_high_u8(vaddw_high_u8(v.v[2 * k + 1], now.v[k]), old.v[k]);
                }
                ring[x] = now;
                texture[x] += std::abs(l[x] - 31) - (y - from_ > 2 * R ? std::abs(a[y - 2 * R - 1][x] - 31) : 0);
            }
            if (y - from_ < 2 * R) continue;
            uint16_t *z = out + (y - R) * W;
            uint8_t wanted[W] = {};
            uint16_t reverse[W] = {};
            if (back) for (int x = D - 1 + R; x < W - R; ++x) if (z[x]) wanted[W - 1 - x + ((z[x] + 8) >> 4)] = 1;
            Cost block = {{vdupq_n_u16(0), vdupq_n_u16(0), vdupq_n_u16(0), vdupq_n_u16(0)}};
            int energy = 0;
            for (int x = D - 1; x < D - 1 + 2 * R; ++x) { for (int k = 0; k < 4; ++k) block.v[k] = vaddq_u16(block.v[k], vertical_[x].v[k]); energy += texture[x]; }
            for (int x = D - 1 + R; x < W - R; ++x) {
                for (int k = 0; k < 4; ++k) block.v[k] = vaddq_u16(block.v[k], vertical_[x + R].v[k]);
                energy += texture[x + R];
                if (energy >= 120 && (!back || wanted[x])) (back ? reverse[x] : z[x]) = uint16_t(best(block));
                for (int k = 0; k < 4; ++k) block.v[k] = vsubq_u16(block.v[k], vertical_[x - R].v[k]);
                energy -= texture[x - R];
            }
            if (back) for (int x = D - 1 + R; x < W - R; ++x) if (z[x]) {
                const int d = z[x], e = reverse[W - 1 - x + ((d + 8) >> 4)];
                if (!e || std::abs(d - e) > 16) z[x] = 0;
            }
        }
    }
};
