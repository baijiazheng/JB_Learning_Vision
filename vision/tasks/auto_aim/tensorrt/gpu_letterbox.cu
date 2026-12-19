// CUDA内核：直接处理原始Bayer或BGR图像，完成Letterbox与FP16归一化。
#include "gpu_letterbox.hpp"
#include <cuda_fp16.h>
#include <cuda_runtime.h>

// Compare against CPU cv::resize(cv::INTER_LINEAR): pixel values can differ by 1 LSB
// due to OpenCV's fixed-point interpolation. Coordinate mapping is unchanged.
template <typename T>
__global__ void letterboxKernel(const uint8_t* __restrict__ src,
                                int width, int height, int pitch,
                                int new_width, int new_height, int left, int top,
                                bool model_bgr, T* __restrict__ dst) {
    constexpr int S = 640;
    const int p = blockIdx.x * blockDim.x + threadIdx.x;
    if (p >= S * S) return;
    const int x = p % S;
    const int y = p / S;
    float b = 114.f, g = 114.f, r = 114.f;
    const int xx = x - left, yy = y - top;
    if (xx >= 0 && yy >= 0 && xx < new_width && yy < new_height) {
        const float sx = ((xx + 0.5f) * width / new_width) - 0.5f;
        const float sy = ((yy + 0.5f) * height / new_height) - 0.5f;
        int x0 = static_cast<int>(floorf(sx));
        int y0 = static_cast<int>(floorf(sy));
        float ax = sx - x0, ay = sy - y0;
        if (x0 < 0) { x0 = 0; ax = 0.f; }
        if (y0 < 0) { y0 = 0; ay = 0.f; }
        if (x0 >= width - 1) { x0 = width - 1; ax = 0.f; }
        if (y0 >= height - 1) { y0 = height - 1; ay = 0.f; }
        const int x1 = min(x0 + 1, width - 1), y1 = min(y0 + 1, height - 1);
        const uint8_t* s00 = src + y0 * pitch + x0 * 3;
        const uint8_t* s01 = src + y0 * pitch + x1 * 3;
        const uint8_t* s10 = src + y1 * pitch + x0 * 3;
        const uint8_t* s11 = src + y1 * pitch + x1 * 3;
        float ch[3];
        #pragma unroll
        for (int c = 0; c < 3; ++c) {
            float v0 = (1.f - ax) * s00[c] + ax * s01[c];
            float v1 = (1.f - ax) * s10[c] + ax * s11[c];
            // Match uchar rounding before 0..1 normalization as closely as possible.
            ch[c] = min(255.f, max(0.f, nearbyintf((1.f - ay) * v0 + ay * v1)));
        }
        b = ch[0]; g = ch[1]; r = ch[2];
    }
    constexpr int PLANE = S * S;
    // For model_bgr=false: BGR camera bytes -> RGB model input.
    dst[p] = static_cast<T>((model_bgr ? b : r) * (1.f / 255.f));
    dst[p + PLANE] = static_cast<T>(g * (1.f / 255.f));
    dst[p + 2 * PLANE] = static_cast<T>((model_bgr ? r : b) * (1.f / 255.f));
}

void launch_letterbox_bgr(const uint8_t* src, int width, int height, int pitch,
                          int new_width, int new_height, int left, int top,
                          bool model_bgr, bool half_output, void* dst, cudaStream_t stream) {
    const int count = 640 * 640;
    const int threads = 256;
    const int blocks = (count + threads - 1) / threads;
    if (half_output)
        letterboxKernel<__half><<<blocks,threads,0,stream>>>(src,width,height,pitch,
            new_width,new_height,left,top,model_bgr,static_cast<__half*>(dst));
    else
        letterboxKernel<float><<<blocks,threads,0,stream>>>(src,width,height,pitch,
            new_width,new_height,left,top,model_bgr,static_cast<float*>(dst));
}

// Direct raw Bayer8 -> normalized planar RGB. This intentionally performs a
// conventional bilinear demosaic; OpenCV's implementation is not bit-identical.
// Never use --gpu-bayer for official accuracy tests before A/B validation.
__device__ __forceinline__ unsigned char bayerRead(const uint8_t* src, int pitch,
                                                   int width, int height, int x, int y) {
    x = max(0, min(width-1, x));
    y = max(0, min(height-1, y));
    return src[y*pitch+x];
}

__device__ __forceinline__ float3 bayerBgrAt(const uint8_t* src, int pitch,
                                             int width, int height,
                                             int x, int y, int pattern) {
    // Pixel pattern: 0 RGGB (R at 0,0), 1 BGGR, 2 GBRG, 3 GRBG.
    const int rx = pattern == 1 || pattern == 3 ? 1 : 0;
    const int ry = pattern == 1 || pattern == 2 ? 1 : 0;
    const int bx = 1-rx, by = 1-ry;
    const int px = x & 1, py = y & 1;
    const float c = float(bayerRead(src,pitch,width,height,x,y));
    const float lr = 0.5f * (float(bayerRead(src,pitch,width,height,x-1,y)) +
                              float(bayerRead(src,pitch,width,height,x+1,y)));
    const float ud = 0.5f * (float(bayerRead(src,pitch,width,height,x,y-1)) +
                              float(bayerRead(src,pitch,width,height,x,y+1)));
    if (px == rx && py == ry) { // red site
        float g = 0.5f*(lr+ud);
        float b = 0.25f*(float(bayerRead(src,pitch,width,height,x-1,y-1))+
                         float(bayerRead(src,pitch,width,height,x+1,y-1))+
                         float(bayerRead(src,pitch,width,height,x-1,y+1))+
                         float(bayerRead(src,pitch,width,height,x+1,y+1)));
        return make_float3(b,g,c);
    }
    if (px == bx && py == by) { // blue site
        float g = 0.5f*(lr+ud);
        float r = 0.25f*(float(bayerRead(src,pitch,width,height,x-1,y-1))+
                         float(bayerRead(src,pitch,width,height,x+1,y-1))+
                         float(bayerRead(src,pitch,width,height,x-1,y+1))+
                         float(bayerRead(src,pitch,width,height,x+1,y+1)));
        return make_float3(c,g,r);
    }
    // Green pixel on the red row or the blue row.
    if (py == ry) return make_float3(ud,c,lr);
    return make_float3(lr,c,ud);
}

// In an exact 2:1 resize, the four demosaiced pixels have equal weight.
__device__ __forceinline__ float primary2x(const uint8_t* src, int pitch,
                                           int width, int height,
                                           int x, int y, int dx, int dy) {
    const int center = bayerRead(src,pitch,width,height,x,y);
    const int horizontal = bayerRead(src,pitch,width,height,x+dx,y);
    const int vertical = bayerRead(src,pitch,width,height,x,y+dy);
    const int diagonal = bayerRead(src,pitch,width,height,x+dx,y+dy);
    return (9*center+3*horizontal+3*vertical+diagonal)*(1.f/16.f);
}

__device__ __forceinline__ float3 bayerBgr2x(const uint8_t* src, int pitch,
                                            int width, int height,
                                            int x, int y, int pattern) {
    const int rx = pattern == 1 || pattern == 3;
    const int ry = pattern == 1 || pattern == 2;
    const int red_x = 2*x+rx, red_y = 2*y+ry;
    const int blue_x = 2*x+1-rx, blue_y = 2*y+1-ry;
    const int outer_x = 2*rx-1, outer_y = 2*ry-1;
    const float r = primary2x(src,pitch,width,height,red_x,red_y,-2*outer_x,-2*outer_y);
    const float b = primary2x(src,pitch,width,height,blue_x,blue_y,2*outer_x,2*outer_y);
    const int green_inside = bayerRead(src,pitch,width,height,blue_x,red_y)
                           + bayerRead(src,pitch,width,height,red_x,blue_y);
    const int green_outside = bayerRead(src,pitch,width,height,red_x+outer_x,red_y)
                            + bayerRead(src,pitch,width,height,red_x,red_y+outer_y)
                            + bayerRead(src,pitch,width,height,blue_x-outer_x,blue_y)
                            + bayerRead(src,pitch,width,height,blue_x,blue_y-outer_y);
    const float g = (6*green_inside+green_outside)*(1.f/16.f);
    return make_float3(nearbyintf(b),nearbyintf(g),nearbyintf(r));
}

template<typename T, bool Downsample2x = false>
__global__ void bayerLetterboxKernel(const uint8_t* __restrict__ src,
                                     int width,int height,int pitch,
                                     int new_width,int new_height,int left,int top,
                                     int pattern,bool model_bgr,T* __restrict__ dst) {
    constexpr int S=640, PLANE=S*S;
    const int p = blockIdx.x*blockDim.x+threadIdx.x;
    if(p>=PLANE) return;
    const int x=p%S,y=p/S, xx=x-left,yy=y-top;
    float3 color=make_float3(114.f,114.f,114.f); // B G R
    if(xx>=0 && yy>=0 && xx<new_width && yy<new_height) {
        if constexpr (Downsample2x) {
            color=bayerBgr2x(src,pitch,width,height,xx,yy,pattern);
        } else {
            const float sx = (xx+0.5f)*float(width)/new_width-0.5f;
            const float sy = (yy+0.5f)*float(height)/new_height-0.5f;
            int x0=int(floorf(sx)),y0=int(floorf(sy));
            float ax=sx-x0,ay=sy-y0;
            if(x0<0){x0=0;ax=0.f;}
            if(y0<0){y0=0;ay=0.f;}
            if(x0>=width-1){x0=width-1;ax=0.f;}
            if(y0>=height-1){y0=height-1;ay=0.f;}
            const int x1=min(x0+1,width-1),y1=min(y0+1,height-1);
            const float3 c00=bayerBgrAt(src,pitch,width,height,x0,y0,pattern);
            const float3 c01=bayerBgrAt(src,pitch,width,height,x1,y0,pattern);
            const float3 c10=bayerBgrAt(src,pitch,width,height,x0,y1,pattern);
            const float3 c11=bayerBgrAt(src,pitch,width,height,x1,y1,pattern);
            color.x=nearbyintf((1.f-ay)*((1.f-ax)*c00.x+ax*c01.x)+ay*((1.f-ax)*c10.x+ax*c11.x));
            color.y=nearbyintf((1.f-ay)*((1.f-ax)*c00.y+ax*c01.y)+ay*((1.f-ax)*c10.y+ax*c11.y));
            color.z=nearbyintf((1.f-ay)*((1.f-ax)*c00.z+ax*c01.z)+ay*((1.f-ax)*c10.z+ax*c11.z));
        }
    }
    constexpr float INV=1.f/255.f;
    dst[p]=static_cast<T>((model_bgr?color.x:color.z)*INV);
    dst[p+PLANE]=static_cast<T>(color.y*INV);
    dst[p+2*PLANE]=static_cast<T>((model_bgr?color.z:color.x)*INV);
}
void launch_letterbox_bayer(const uint8_t* src, int width, int height, int pitch,
                            int new_width, int new_height, int left, int top,
                            int bayer_pattern, bool model_bgr, bool half_output,
                            void* dst, cudaStream_t stream, bool allow_2x) {
    constexpr int threads=256, count=640*640;
    const int blocks=(count+threads-1)/threads;
    if (allow_2x && width == 2*new_width && height == 2*new_height) {
        if (half_output)
            bayerLetterboxKernel<__half,true><<<blocks,threads,0,stream>>>(src,width,height,pitch,
              new_width,new_height,left,top,bayer_pattern,model_bgr,static_cast<__half*>(dst));
        else
            bayerLetterboxKernel<float,true><<<blocks,threads,0,stream>>>(src,width,height,pitch,
              new_width,new_height,left,top,bayer_pattern,model_bgr,static_cast<float*>(dst));
        return;
    }
    if (half_output)
        bayerLetterboxKernel<__half><<<blocks,threads,0,stream>>>(src,width,height,pitch,
          new_width,new_height,left,top,bayer_pattern,model_bgr,static_cast<__half*>(dst));
    else
        bayerLetterboxKernel<float><<<blocks,threads,0,stream>>>(src,width,height,pitch,
          new_width,new_height,left,top,bayer_pattern,model_bgr,static_cast<float*>(dst));
}
