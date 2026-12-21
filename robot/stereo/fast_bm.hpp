#pragma once
#include <arm_neon.h>
#include <opencv2/core.hpp>
#include <array>
#include <cmath>

// Fixed 232x200, 16 disparities, 9x9 blocks. Each NEON lane corresponds
// to one candidate, from disparity 15 down to 0. Costs fit in 13 bits.
class FastBM {
    static constexpr int W=232, H=200;
    using Plane=std::array<std::array<uint8_t,W>,H>;
    Plane la,ra;
    uint16_t lut[241]{};
    float previous=0;
    cv::Mat result;
    struct Cost { uint16x8_t lo,hi; };
    static inline Cost add(Cost a,Cost b) {
        return {vaddq_u16(a.lo,b.lo),vaddq_u16(a.hi,b.hi)};
    }
    static inline Cost sub(Cost a,Cost b) {
        return {vsubq_u16(a.lo,b.lo),vsubq_u16(a.hi,b.hi)};
    }
    static inline int best(Cost c) {
        const uint16x8_t idx={0,1,2,3,4,5,6,7};
        int m=vminvq_u16(vminq_u16(c.lo,c.hi));
        uint16x8_t minima=vdupq_n_u16(m);
        auto a=vorrq_u16(idx,vmvnq_u16(vceqq_u16(c.lo,minima)));
        auto b=vorrq_u16(vaddq_u16(idx,vdupq_n_u16(8)),vmvnq_u16(vceqq_u16(c.hi,minima)));
        int i=vminvq_u16(vminq_u16(a,b));
        auto center=vdupq_n_u16(i);
        auto limit=vdupq_n_u16(m+(m*12)/100);
        auto lo=vandq_u16(vcleq_u16(c.lo,limit),vcgtq_u16(vabdq_u16(idx,center),vdupq_n_u16(1)));
        auto hi=vandq_u16(vcleq_u16(c.hi,limit),vcgtq_u16(vabdq_u16(vaddq_u16(idx,vdupq_n_u16(8)),center),vdupq_n_u16(1)));
        if (vmaxvq_u16(vorrq_u16(lo,hi))) return 0;
        if (i==0 || i==15) return (15-i)*16;
        uint16_t costs[16];
        vst1q_u16(costs,c.lo);
        vst1q_u16(costs+8,c.hi);
        int delta=costs[i+1]-costs[i-1];
        int span=2*(std::max(costs[i+1],costs[i-1])-m);
        return (15-i)*16+((15+(span?256*delta/span:0))>>4);
    }

    static void filter(const cv::Mat& src,Plane& dst) {
        for (int y=0;y<H;++y) {
            auto a=src.ptr<uint8_t>(y?y-1:1);
            auto b=src.ptr<uint8_t>(y);
            auto c=src.ptr<uint8_t>(y+1==H?H-2:y+1);
            auto out=dst[y].data();
            out[0]=out[W-1]=31;
            for (int x=1;x<W-1;++x) {
                int g=a[x+1]-a[x-1]+2*(b[x+1]-b[x-1])+c[x+1]-c[x-1];
                out[x]=std::min(62,std::max(0,g+31));
            }
        }
    }

    // Sliding vertical sums, followed by a horizontal sliding window.
    // Backward disparity is needed only at addresses selected by the first pass.
    template<bool reverse> void pass(Plane& a,Plane& b) {
        Cost vertical[W]{};
        int texture[W]{};
        uint8x16_t ring[9][W]{};
        auto dst=result.ptr<uint16_t>();
        for (int y=0;y<H;++y) {
            auto row=ring[y%9];
            const auto left=a[y].data(),right=b[y].data();
            for (int x=15;x<W;++x) {
                auto diff=vabdq_u8(vdupq_n_u8(left[x]),vld1q_u8(right+x-15));
                auto old=row[x];
                auto v=vertical[x];
                v.lo=vsubw_u8(vaddw_u8(v.lo,vget_low_u8(diff)),vget_low_u8(old));
                v.hi=vsubw_high_u8(vaddw_high_u8(v.hi,diff),old);
                row[x]=diff;
                vertical[x]=v;
                texture[x]+=std::abs(left[x]-31);
                if (y>=9) texture[x]-=std::abs(a[y-9][x]-31);
            }
            if (y<8) continue;
            uint16_t* z=dst+(y-4)*W;
            bool needed[W]{};
            uint16_t back[W]{};
            if (reverse) {
                for (int x=19;x<W-4;++x) if (z[x])
                    needed[W-1-x+((z[x]+8)>>4)]=true;
            }
            Cost block{};
            int energy=0;
            for (int x=15;x<23;++x) {
                block=add(block,vertical[x]); energy+=texture[x];
            }
            for (int x=19;x<W-4;++x) {
                block=add(block,vertical[x+4]); energy+=texture[x+4];
                if (energy>=12 && (!reverse || needed[x])) {
                    int d=best(block);
                    if (reverse) back[x]=d;
                    else z[x]=lut[d]?d:0;
                }
                block=sub(block,vertical[x-4]); energy-=texture[x-4];
            }
            if (reverse) {
                for (int x=19;x<W-4;++x) if (z[x]) {
                    int d=z[x],r=back[W-1-x+((d+8)>>4)];
                    z[x]=(r && std::abs(d-r)<=16)?lut[d]:0;
                }
            }
        }
    }

public:
    const cv::Mat& compute(const cv::Mat& left,const cv::Mat& right,float baseline) {
        CV_Assert(left.size()==cv::Size(W,H) && right.size()==left.size() &&
                  left.type()==CV_8U && right.type()==CV_8U && baseline>=20 && baseline<=30);
        if (previous!=baseline) {
            previous=baseline;
            for (int d=1;d<=240;++d) {
                float z=110.f*16.f*baseline/d;
                lut[d]=z>=200 && z<=1000?uint16_t(z+.5f):0;
            }
        }
        result.create(H,W,CV_16U);
        result.setTo(0);
        filter(left,la);
        filter(right,ra);
        pass<false>(la,ra);
        for (int y=0;y<H;++y) {
            std::reverse(la[y].begin(),la[y].end());
            std::reverse(ra[y].begin(),ra[y].end());
        }
        pass<true>(ra,la);
        return result;
    }
};
