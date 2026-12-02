#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline void deposit(float *output, int width, int height,
                           int x, int y, float depth) {
    if (x < 0 || x >= width || y < 0 || y >= height) {
        return;
    }
    float *cell = output + (size_t)y * width + x;
    if (*cell == 0.0f || depth < *cell) {
        *cell = depth;
    }
}

__declspec(dllexport)
void reproject_depth(const float *depth, const float *rays, size_t count,
                     const float *translation, float fx, float fy, float cx, float cy,
                     float radius_x, float radius_y, int width, int height, float *output) {
    memset(output, 0, (size_t)width * height * sizeof(float));
    for (size_t i = 0; i < count; ++i) {
        float measured = depth[i];
        if (!(measured >= 0.1f && measured <= 10.0f)) {
            continue;
        }
        const float *ray = rays + 3 * i;
        float color_z = ray[2] * measured + translation[2];
        if (!(color_z >= 0.1f && color_z <= 10.0f)) {
            continue;
        }
        float x = (ray[0] * measured + translation[0]) / color_z * fx + cx;
        float y = (ray[1] * measured + translation[1]) / color_z * fy + cy;
        if (!(x >= -1 && x <= width && y >= -1 && y <= height)) {
            continue;
        }
        int left = (int)floorf(x);
        int top = (int)floorf(y);
        float fraction_x = x - left;
        float fraction_y = y - top;
        int use_left = fraction_x <= radius_x;
        int use_right = 1 - fraction_x <= radius_x;
        if (fraction_y <= radius_y) {
            if (use_left) deposit(output, width, height, left, top, color_z);
            if (use_right) deposit(output, width, height, left + 1, top, color_z);
        }
        if (1 - fraction_y <= radius_y) {
            if (use_left) deposit(output, width, height, left, top + 1, color_z);
            if (use_right) deposit(output, width, height, left + 1, top + 1, color_z);
        }
    }
}

__declspec(dllexport)
void stabilize_depth(const float *depth, const uint8_t *motion, size_t count, int64_t ns,
                     float *history, int64_t *last, uint8_t *bits, float *shown, uint8_t *held) {
    for (size_t i=0; i<count; ++i) {
        float current=depth[i];
        int valid=isfinite(current) && current>0;
        int fresh=ns-last[i]<=320000000;
        int same=history[i]>0 && fresh && valid &&
                 fabsf(current-history[i])<=fmaxf(.010f,current*.018f);
        uint8_t evidence=bits[i];
        if (motion[i] || !fresh || (valid && !same)) evidence=0;
        if (valid) {
            history[i]=same && !motion[i] ? (history[i]+current)*.5f : current;
            last[i]=ns;
        }
        held[i]=!valid && (evidence & (evidence-1))!=0;
        shown[i]=valid || held[i] ? history[i] : 0;
        bits[i]=(uint8_t)((evidence<<1)|valid);
    }
}
