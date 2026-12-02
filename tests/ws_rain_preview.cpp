// Offline look-development tool, not a test: runs the new rain model (camera/ws_rain.hpp) and draws it with the same artwork the game uses
// (camera/ws_art.hpp) onto a photo, so the look can be compared with real rain without starting the game. Direct3D is imitated in a simple way:
// a lens drop shows the scene upside down and magnified (and looks up, towards the sky), a small drop is a flat sprite.
//   g++ -std=c++17 -O1 -I.. ws_rain_preview.cpp -o ws_rain_preview && ./ws_rain_preview bg.ppm out.ppm [rain 0..1] [km/h] [seconds] [lookUp] [glassRows]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "../camera/ws_art.hpp"
#include "../camera/ws_rain.hpp"
using namespace ffx::cam;

struct Img { int w = 0, h = 0; std::vector<float> p; float* at(int x, int y) { return &p[3 * ((size_t)y * w + x)]; } };
static bool load(const char* f, Img& im) {
    FILE* fp = std::fopen(f, "rb"); if (!fp) return false; int mx; if (std::fscanf(fp, "P6 %d %d %d", &im.w, &im.h, &mx) != 3) return false; std::fgetc(fp);
    std::vector<unsigned char> b((size_t)im.w * im.h * 3); if (std::fread(b.data(), 1, b.size(), fp) != b.size()) return false; std::fclose(fp);
    im.p.resize(b.size()); for (size_t i = 0; i < b.size(); ++i) im.p[i] = b[i] / 255.f; return true;
}
static void save(const char* f, const Img& im) {
    FILE* fp = std::fopen(f, "wb"); std::fprintf(fp, "P6\n%d %d\n255\n", im.w, im.h);
    for (float v : im.p) std::fputc((int)(std::fmax(0.f, std::fmin(1.f, v)) * 255.f + 0.5f), fp); std::fclose(fp);
}
static Img boxBlur(const Img& s, int r) {                                  // two passes of a box blur: close enough to a Gaussian
    Img a = s, b = s;
    for (int pass = 0; pass < 2; ++pass) {
        for (int y = 0; y < s.h; ++y) for (int c = 0; c < 3; ++c) { double acc = 0; int n = 0;
            for (int x = -r; x < s.w; ++x) { if (x + r < s.w) { acc += a.p[3 * ((size_t)y * s.w + x + r) + c]; ++n; } if (x - r - 1 >= 0) { acc -= a.p[3 * ((size_t)y * s.w + x - r - 1) + c]; --n; } if (x >= 0) b.p[3 * ((size_t)y * s.w + x) + c] = (float)(acc / n); } }
        for (int x = 0; x < s.w; ++x) for (int c = 0; c < 3; ++c) { double acc = 0; int n = 0;
            for (int y = -r; y < s.h; ++y) { if (y + r < s.h) { acc += b.p[3 * ((size_t)(y + r) * s.w + x) + c]; ++n; } if (y - r - 1 >= 0) { acc -= b.p[3 * ((size_t)(y - r - 1) * s.w + x) + c]; --n; } if (y >= 0) a.p[3 * ((size_t)y * s.w + x) + c] = (float)(acc / n); } }
    }
    return a;
}
static void sample(const Img& im, float x, float y, float* o) {
    x = std::fmax(0.f, std::fmin(im.w - 1.001f, x)); y = std::fmax(0.f, std::fmin(im.h - 1.001f, y));
    const int x0 = (int)x, y0 = (int)y; const float fx = x - x0, fy = y - y0;
    const float* a = &im.p[3 * ((size_t)y0 * im.w + x0)]; const float* b = a + 3; const float* c = a + 3 * im.w; const float* d = c + 3;
    for (int i = 0; i < 3; ++i) o[i] = (a[i] * (1 - fx) + b[i] * fx) * (1 - fy) + (c[i] * (1 - fx) + d[i] * fx) * fy;
}
static void overPx(float* dst, const wsl::art::Px& p, float k) { for (int i = 0; i < 3; ++i) dst[i] = p.c[i] * k + dst[i] * (1.f - p.a * k); }

int main(int argc, char** argv) {
    if (argc < 3) { std::printf("usage: ws_rain_preview bg.ppm out.ppm [rain] [km/h] [seconds] [lookUp]\n"); return 1; }
    Img bg; if (!load(argv[1], bg)) { std::printf("cannot read %s\n", argv[1]); return 1; }
    const float rain = argc > 3 ? (float)std::atof(argv[3]) : 0.45f, kmh = argc > 4 ? (float)std::atof(argv[4]) : 60.f, secs = argc > 5 ? (float)std::atof(argv[5]) : 25.f, lookUp = argc > 6 ? (float)std::atof(argv[6]) : 0.22f;
    const int W = bg.w, H = argc > 7 ? std::min(bg.h, std::atoi(argv[7])) : bg.h;      // H: the rows the glass covers; everything is drawn in that area only
    wsr::Glass g; g.aspect = (float)W / (float)H; g.rng.s = 20261202u;
    wsr::Env e; e.rain = rain; e.speedKmh = kmh;
    for (float t = 0; t < secs; t += 1.f / 60.f) g.step(1.f / 60.f, e);
    std::printf("rain %.2f at %.0f km/h after %.0f s: %zu drops (%d running), film max %.2f\n", rain, kmh, secs, g.drops.size(), g.runners(), g.filmMax());

    Img out = bg; const Img blur = boxBlur(bg, std::max(2, H / 140)), blur2 = boxBlur(bg, std::max(4, H / 60));
    // 1. the film: a milky haze, the view behind it softened and lifted a little
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
        const float f = std::fmin(1.f, g.filmAt((x + 0.5f) / W, (y + 0.5f) / H) * 1.1f), k = 0.55f * f;
        float* o = out.at(x, y); const float* b = &blur.p[3 * ((size_t)y * W + x)];
        for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - k) + (b[i] * 0.92f + 0.06f) * k;
    }
    // 2. the fine speckle of tiny droplets
    wsr::Rng rng; rng.s = 77u; const int nMicro = (int)(5600.f * rain * (0.5f + 0.5f * std::fmin(1.f, kmh / 120.f)));
    for (int n = 0; n < nMicro; ++n) {
        const float cx = rng.range(0.02f, 0.98f) * W, cy = rng.range(0.03f, 0.95f) * H, s = std::fmax(1.2f, rng.range(0.0006f, 0.0020f) * H) * 1.25f;
        for (int y = (int)(cy - s); y <= (int)(cy + s); ++y) for (int x = (int)(cx - s); x <= (int)(cx + s); ++x) {
            if (x < 0 || y < 0 || x >= W || y >= H) continue; wsl::art::Px p; wsl::art::micro((x + 0.5f - cx) / s, (y + 0.5f - cy) / s, p); if (p.a > 0.f) overPx(out.at(x, y), p, 0.9f);
        }
    }
    // 3. the drops
    for (const wsr::Drop& d : g.drops) {
        const float rpx = d.r * H, cx = d.x * W, cy = d.y * H;
        const float vlen = std::sqrt(d.vx * d.vx + d.vy * d.vy); const bool moving = vlen > 0.02f;
        const float stretch = moving ? 1.f + std::fmin(0.7f, vlen * 1.6f) : 1.f, rh = std::fmin(rpx, 0.013f * H), hw = rh * 1.08f, hh = hw * stretch;
        const int cell = moving ? 1 : 0; const float R = std::fmax(hw, hh) * 1.05f;
        for (int y = (int)(cy - R); y <= (int)(cy + R); ++y) for (int x = (int)(cx - R); x <= (int)(cx + R); ++x) {
            if (x < 0 || y < 0 || x >= W || y >= H) continue;
            const float u = ((x + 0.5f - cx) / hw) * 0.5f + 0.5f, v = ((y + 0.5f - cy) / hh) * 0.5f + 0.5f; if (u < 0 || u > 1 || v < 0 || v > 1) continue;
            float* o = out.at(x, y);
            if (rpx >= 4.f) {
                const float m = wsl::art::mask(cell, u, v); if (m <= 0.f) continue;
                float c[3]; const float K = 2.0f, big = wsl::art::smooth(6.f, 22.f, rpx), up = lookUp * H * (0.35f + 0.65f * cy / H) * (1.f - 0.75f * big);   // small drops look up at the sky, big ones see more of what is in front
                sample(blur, cx + (cx - (x + 0.5f)) * K, cy + (cy - (y + 0.5f)) * K - up, c);       // upside down, magnified, and looking up at the sky
                for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - m * 0.85f) + c[i] * 0.90f * m * 0.85f;
                wsl::art::Px p; wsl::art::shade(cell, u, v, p); overPx(o, p, 1.f);
            } else { wsl::art::Px p; wsl::art::sprite(((x + 0.5f - cx) / hw), ((y + 0.5f - cy) / hh), p); if (p.a > 0.f) overPx(o, p, 0.9f); }
        }
    }
    save(argv[2], out); return 0;
}
