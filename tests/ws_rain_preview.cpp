// Offline look-development tool, not a test: runs the windscreen layer (camera/ws_glass.hpp) and draws it with the same artwork the game uses
// (camera/ws_art.hpp) onto a photo, so the look can be compared with real rain without starting the game. Direct3D is imitated in a simple way:
// a lens drop shows the scene upside down and magnified (and looks up, towards the sky), a small drop is a flat sprite.
//   g++ -std=c++17 -O2 -I.. ws_rain_preview.cpp -o ws_rain_preview && ./ws_rain_preview bg.ppm out.ppm scenario [km/h] [seconds] [glassRows] [wipers 0/1]
//   scenario: light | heavy | snow | mud (a gravel launch) | mixed [glassRows]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "../camera/ws_art.hpp"
#include "../camera/ws_glass.hpp"
using namespace ffx::cam;
namespace wsg = ffx::cam::wsg;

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
    if (argc < 4) { std::printf("usage: ws_rain_preview bg.ppm out.ppm light|heavy|snow|mud|mixed [km/h] [seconds] [glassRows] [wipers 0/1]\n"); return 1; }
    Img bg; if (!load(argv[1], bg)) { std::printf("cannot read %s\n", argv[1]); return 1; }
    const std::string sc = argv[3]; const float kmh = argc > 4 ? (float)std::atof(argv[4]) : 60.f, secs = argc > 5 ? (float)std::atof(argv[5]) : 25.f;
    const int W = bg.w, H = argc > 6 ? std::min(bg.h, std::atoi(argv[6])) : bg.h; const bool wipers = argc > 7 ? std::atoi(argv[7]) != 0 : false;
    float rain = 0.f, snow = 0.f, mudRate = 0.f;
    if (sc == "light") rain = 0.45f; else if (sc == "heavy") rain = 1.f; else if (sc == "snow") snow = 0.8f; else if (sc == "mud") mudRate = 1.f; else if (sc == "mixed") { rain = 0.45f; mudRate = 0.5f; }
    wsg::Glass g; g.aspect = (float)W / (float)H; g.rng.s = 20261203u; wsg::BladeTracker bt; wsr::Rng rr; rr.s = 99u;
    wsg::Env e; e.rain = rain; e.snow = snow; e.speedKmh = kmh; const float spd = std::fmin(1.f, kmh / 120.f);
    double landedMud = 0;
    for (float t = 0; t < secs; t += 1.f / 60.f) {
        const float dt = 1.f / 60.f;
        if (rain > 0.f) { const float lam = 110.f * rain * (0.25f + 0.75f * spd) * dt; int n = (int)lam; if (rr.next() < lam - n) ++n;
            for (int k = 0; k < n; ++k) { const float u = rr.next(); g.landWater(rr.next(), rr.next(), 0.003f + (0.0075f + 0.0055f * rain) * u * u); }
            const int nm = (int)(rain * (0.4f + 0.6f * spd) * 14.f * dt + rr.next()); for (int k = 0; k < nm; ++k) g.landWater(rr.next(), rr.next(), rr.range(0.0007f, 0.0020f)); }
        if (snow > 0.f) { const float lam = 38.f * snow * (0.2f + 0.8f * spd) * dt; int n = (int)lam; if (rr.next() < lam - n) ++n; for (int k = 0; k < n; ++k) g.landSnow(rr.next(), rr.next(), rr.range(0.003f, 0.008f)); }
        if (mudRate > 0.f) {                                          // spinning front tyres: clods and fine grit from the bottom corners, about as many as the tyre model gives
            const float cl = 5.f * mudRate * dt, fn = 30.f * mudRate * dt; int n = (int)cl; if (rr.next() < cl - n) ++n; int m = (int)fn; if (rr.next() < fn - m) ++m;
            for (int k = 0; k < n; ++k) { const float side = rr.next() < 0.5f ? 0.27f : 0.73f; const float r = rr.range(0.006f, 0.022f); g.landDirt(side + rr.range(-0.2f, 0.2f), 0.45f + 0.5f * rr.next(), r, 0.f, 0.6f, 0.8f); landedMud += r * r * r; }
            for (int k = 0; k < m; ++k) { const float side = rr.next() < 0.5f ? 0.27f : 0.73f; g.landMist(side + rr.range(-0.3f, 0.3f), 0.35f + 0.6f * rr.next(), 8e-8f, 5e-8f, 0.f); } }
        if (wipers && t > 4.f) bt.update(g, 0.5f - 0.5f * std::cos((t - 4.f) * 4.4f));
        g.step(dt, e);
    }
    std::printf("%s at %.0f km/h after %.0f s: %zu bodies (%d running), film max %.2f, dirt max %.2f, water %.2e (ran off %.2e) snow %.2e dirt %.2e\n", sc.c_str(), kmh, secs, g.bodies.size(), g.runners(), g.filmMax(), g.dirtMax(), g.waterVolume(), g.drained, g.snowVolume(), g.dirtVolume());

    Img out = bg; const Img blur = boxBlur(bg, std::max(2, H / 140)), blur2 = boxBlur(bg, std::max(5, H / 45));
    // 1. film and dirt haze: the view behind is softened (and lifted a little for water, dulled and tinted for dirt)
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
        const float f = std::fmin(1.f, g.filmAt((x + 0.5f) / W, (y + 0.5f) / H) * 1.1f), dd = std::fmin(1.f, g.dirtAt((x + 0.5f) / W, (y + 0.5f) / H) * 1.3f);
        float* o = out.at(x, y); const float* b = &blur2.p[3 * ((size_t)y * W + x)];
        const float k = 0.55f * f; for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - k) + (b[i] * 0.92f + 0.06f) * k;
        const float kd = 0.8f * dd; const float mud[3] = {0.36f, 0.29f, 0.21f}; for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - kd) + (b[i] * 0.45f + mud[i] * 0.55f) * kd;
    }
    // 2. the bodies
    for (const wsg::Body& d : g.bodies) {
        const float v = d.vol(), r = std::cbrt(v), rpx = r * H, cx = d.x * W, cy = d.y * H, df = d.d / v, sf = d.s / v;
        const bool moving = std::hypot(d.vx, d.vy) > 0.02f; const float stretch = moving ? 1.f + std::fmin(0.7f, std::hypot(d.vx, d.vy) * 1.6f) : 1.f;
        const float rh = std::fmin(rpx, 0.02f * H), hw = rh * 1.08f, hh = hw * stretch, R = std::fmax(hw, hh) * 1.15f; const int cell = moving ? 1 : 0;
        for (int y = (int)(cy - R); y <= (int)(cy + R); ++y) for (int x = (int)(cx - R); x <= (int)(cx + R); ++x) {
            if (x < 0 || y < 0 || x >= W || y >= H) continue; float* o = out.at(x, y);
            const float u = ((x + 0.5f - cx) / hw) * 0.5f + 0.5f, vv = ((y + 0.5f - cy) / hh) * 0.5f + 0.5f; if (u < 0 || u > 1 || vv < 0 || vv > 1) continue;
            if (df >= 0.4f) {                                       // a clod: dark, with a lighter rim of drying edge
                const float m = wsl::art::mask(0, u, vv); if (m <= 0.f) continue; const float shade = 0.80f + 0.2f * std::fmax(0.f, 1.f - 1.6f * (vv - 0.3f)); const float c[3] = {0.40f * shade, 0.31f * shade, 0.22f * shade};
                for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - 0.92f * m) + c[i] * 0.92f * m; continue; }
            if (sf >= 0.4f) {                                       // snow: a soft white lump
                const float m = wsl::art::mask(0, u, vv); if (m <= 0.f) continue; const float shade = 0.90f + 0.10f * (1.f - vv);
                for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - 0.88f * m) + (0.95f * shade) * 0.88f * m; continue; }
            if (rpx >= 4.f) {                                       // a lens drop: looks up at the sky
                const float m = wsl::art::mask(cell, u, vv); if (m <= 0.f) continue; float c[3]; const float K = 2.f, big = wsl::art::smooth(6.f, 22.f, rpx), up = 0.22f * H * (0.35f + 0.65f * cy / H) * (1.f - 0.75f * big);
                sample(blur, cx + (cx - (x + 0.5f)) * K, cy + (cy - (y + 0.5f)) * K - up, c);
                for (int i = 0; i < 3; ++i) o[i] = o[i] * (1.f - m * 0.85f) + c[i] * 1.0f * m * 0.85f; wsl::art::Px p; wsl::art::shade(cell, u, vv, p); overPx(o, p, 1.f);
            } else { wsl::art::Px p; wsl::art::sprite(((x + 0.5f - cx) / hw), ((y + 0.5f - cy) / hh), p); if (p.a > 0.f) overPx(o, p, 0.9f); }
        }
    }
    save(argv[2], out); return 0;
}
