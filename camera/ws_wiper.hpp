// Weather levels, the game's wiper stroke and where a blade is. No Windows, no Direct3D, so it is unit-tested (tests/ws_wiper_test.cpp).
//
//  * Weather     sky type from the game (3 light rain, 4 heavy rain, 6 light snow, 7 heavy snow) -> a rain or snow level; anything else is dry.
//  * Wiper       the game's own wiper object (CWiperData::Update @ 0x5F8720) keeps two blade angles, their sweep limits and a direction flag.
//                strokePhase() turns those raw numbers into 0 (parked) .. 1 (top of the stroke), the same way the game turns them into its
//                rotation signal, so no guessing from draw calls.
//  * Sweep       what a blade passed over between two frames, and which way it moved there (the water itself is in ws_glass.hpp).
//
// Glass space: x 0..1 across, y 0..1 down. Sizes are fractions of the glass height. 'aspect' = width / height, applied wherever a real distance matters.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ffx {
namespace cam {
namespace wsr {

inline float clamp01(float v) { return !(v > 0.f) ? 0.f : (v > 1.f ? 1.f : v); }      // NaN becomes 0

// ================================================================================================ weather
// The game's sky types (see wsReadGameWeather): 3 light rain, 4 heavy rain. Anything else has no rain on the glass.
inline float rainLevelFromSky(int sky, float light = 0.45f, float heavy = 1.0f) { return sky == 3 ? light : (sky == 4 ? heavy : 0.f); }
inline float snowLevelFromSky(int sky, float light = 0.45f, float heavy = 1.0f) { return sky == 6 ? light : (sky == 7 ? heavy : 0.f); }
// A wet road throws a little spray even when it is not raining (0 dry, 1 damp, 2 wet). Only used as a floor for the film.
inline float sprayFromWetness(int wet) { return wet == 2 ? 0.25f : (wet == 1 ? 0.08f : 0.f); }

// ================================================================================================ wiper
// What the game keeps on the wiper object (offsets from 'this' of CWiperData, read after Update ran).
//   +0x78 / +0x84  running value of blade A / B (a sawtooth between its limits)
//   +0x80 / +0x7c  A's low / high limit      +0x8c / +0x88  B's low / high limit
//   +0x30          direction flag: non-zero = the value is the stroke, zero = the stroke runs backwards (lo + hi - value)
struct WiperRaw { float value = 0.f, lo = 0.f, hi = 0.f; int forward = 1; bool ok = false; };

inline float strokeSpan(const WiperRaw& w) { return w.hi - w.lo; }     // radians the game sweeps (the rotation signal is value - lo)
// 0 at one end of the stroke .. 1 at the other, following the game's own up-and-back.
inline float strokePhase(const WiperRaw& w) {
    const float span = w.hi - w.lo;
    if (!w.ok || !std::isfinite(span) || span < 1e-4f) return 0.f;
    const float v = w.forward ? w.value : (w.lo + w.hi - w.value);
    return clamp01((v - w.lo) / span);
}
inline bool plausible(const WiperRaw& w) {
    return std::isfinite(w.value) && std::isfinite(w.lo) && std::isfinite(w.hi) && w.hi - w.lo > 0.05f && w.hi - w.lo < 7.0f
        && w.value >= w.lo - 0.5f && w.value <= w.hi + 0.5f;
}

// Where a blade is on the glass. The pose is pivot + direction (angle a0 at phase 0, a1 at phase 1, radians, 0 = right, +90 deg = up on screen).
struct Blade {
    float px = 0.3f, py = 1.0f;            // pivot (glass space)
    float len = 0.7f;                      // blade length as a fraction of the glass height
    float a0 = 0.087f, a1 = 1.745f;        // 5 .. 100 degrees
    float inner = 0.25f;                   // where the rubber starts, fraction of the arm
};
struct Seg { float ix, iy, ox, oy; };      // the rubber: inner end to outer end, in aspect-corrected glass space (x * aspect)
inline Seg bladeSeg(const Blade& b, float phase, float aspect) {
    const float a = b.a0 + (b.a1 - b.a0) * clamp01(phase), c = std::cos(a), s = -std::sin(a);   // up on screen = smaller y
    const float X = b.px * aspect, Y = b.py;
    return {X + c * b.len * b.inner, Y + s * b.len * b.inner, X + c * b.len, Y + s * b.len};
}
// Is the point (x, y) (already aspect-corrected) inside the area the rubber swept from 'a' to 'b', with a margin around it?
inline bool swept(const Seg& a, const Seg& b, float x, float y, float margin) {
    // Distance to the quad's four edges, plus a crossing-number inside test.
    const float qx[4] = {a.ix, a.ox, b.ox, b.ix}, qy[4] = {a.iy, a.oy, b.oy, b.iy};
    bool in = false;
    for (int i = 0, j = 3; i < 4; j = i++)
        if (((qy[i] > y) != (qy[j] > y)) && (x < (qx[j] - qx[i]) * (y - qy[i]) / (qy[j] - qy[i] + 1e-12f) + qx[i])) in = !in;
    if (in) return true;
    if (margin <= 0.f) return false;
    for (int i = 0, j = 3; i < 4; j = i++) {
        const float dx = qx[j] - qx[i], dy = qy[j] - qy[i], l2 = dx * dx + dy * dy;
        float t = l2 > 1e-12f ? ((x - qx[i]) * dx + (y - qy[i]) * dy) / l2 : 0.f; t = clamp01(t);
        const float ex = qx[i] + dx * t - x, ey = qy[i] + dy * t - y;
        if (ex * ex + ey * ey <= margin * margin) return true;
    }
    return false;
}

// ================================================================================================ wiping by hand
// One key. Pressed while the blades rest it makes one stroke (up and back); pressed again while they move it keeps them wiping; pressed once more it stops
// after the stroke in progress. Times are in seconds from any steady clock. phase() is 0 at rest and 1 at the top of the stroke, or -1 when it is idle.
struct ManualWiper {
    enum Mode { Idle, Single, Continuous } mode = Idle;
    double t0 = 0.0;
    bool active() const { return mode != Idle; }
    void press(double now) {
        if (mode == Idle) { mode = Single; t0 = now; }
        else if (mode == Single) mode = Continuous;
        else mode = Single;
    }
    void cancel() { mode = Idle; }
    float phase(double now, float period) {
        if (mode == Idle) return -1.f;
        const double p = period > 0.05f ? (double)period : 0.05;
        double e = now - t0;
        if (e < 0.0) { t0 = now; e = 0.0; }
        if (e >= p) {
            if (mode == Continuous) { t0 += std::floor(e / p) * p; e = now - t0; }
            else { mode = Idle; return -1.f; }
        }
        return 0.5f - 0.5f * std::cos(6.2831853f * (float)(e / p));
    }
};

// ================================================================================================ finding a swinging blade
// The car's wipers are an ordinary 3D model, so the plugin looks for the draw whose placement swings back and forth with a regular rhythm. ScanStat follows one
// number (one element of an object's matrix) and measures that rhythm: the time between its reversals.
struct ScanStat { float minV, maxV, hi, lo, hiT, loT, lastRevT, sumHP, sumHP2; int dir, n; bool init, bad; float lastHp, sumFP, sumFP2; int nFP; };
inline void scanUpdate(ScanStat& s, float v, float t) {
    if (!std::isfinite(v) || std::fabs(v) > 1.0e6f) { s.bad = true; return; }
    if (!s.init) { s = ScanStat{}; s.init = true; s.minV = s.maxV = s.hi = s.lo = v; s.hiT = s.loT = t; return; }
    s.minV = std::min(s.minV, v); s.maxV = std::max(s.maxV, v);
    const float thr = std::max(0.10f * (s.maxV - s.minV), 1e-3f);
    auto rev = [&](float at) {
        if (s.lastRevT > 0.f) {
            const float hp = at - s.lastRevT; s.n++; s.sumHP += hp; s.sumHP2 += hp * hp;
            if (s.lastHp > 0.f) { const float fp = hp + s.lastHp; s.nFP++; s.sumFP += fp; s.sumFP2 += fp * fp; }      // a full up-and-back: constant even when the wiper rests at one end
            s.lastHp = hp;
        }
        s.lastRevT = at;
    };
    if (s.dir == 0) {
        s.hi = std::max(s.hi, v); s.lo = std::min(s.lo, v);
        if (s.hi - s.lo > thr) { s.dir = (v >= 0.5f * (s.hi + s.lo)) ? 1 : -1; s.hi = s.lo = v; s.hiT = s.loT = t; }
    } else if (s.dir == 1) {
        if (v > s.hi) { s.hi = v; s.hiT = t; }
        else if (s.hi - v > thr) { rev(s.hiT); s.dir = -1; s.lo = v; s.loT = t; }
    } else {
        if (v < s.lo) { s.lo = v; s.loT = t; }
        else if (v - s.lo > thr) { rev(s.loT); s.dir = 1; s.hi = v; s.hiT = t; }
    }
}
// Is this number swinging like a wiper: at least 4 measured half-strokes, 0.25-4 s each on average, a regular full cycle (cv < 0.25: a wiper that rests at the end of
// each stroke has uneven half-strokes but the same full cycle every time), and a real range. Gives the mean half-stroke, the irregularity of the cycle and the range.
inline bool scanSwings(const ScanStat& s, float& meanHp, float& cv, float& range) {
    if (!s.init || s.bad || s.n < 4 || s.nFP < 3) return false;
    const float mean = s.sumHP / (float)s.n, fpMean = s.sumFP / (float)s.nFP, fpVar = std::max(0.f, s.sumFP2 / (float)s.nFP - fpMean * fpMean);
    meanHp = mean; cv = std::sqrt(fpVar) / std::max(fpMean, 1e-3f); range = s.maxV - s.minV;
    return !(mean < 0.25f || mean > 4.f || cv >= 0.25f || range < 0.08f);
}
// How long the next watching window is. It starts at 6 s, which is enough for a fast wiper (about 0.7 s per half-stroke gives 8 measured half-strokes). A slow wiper
// (2 s or more per half-stroke) shows only 2 or 3 in 6 s and could never be recognised, so while nothing swings the window grows by 6 s up to 30 s (the numbers are
// kept, not restarted). Once something swings, the length that found it is kept so the next window is comparable.
constexpr float kHuntWinStart = 6.f, kHuntWinStep = 6.f, kHuntWinMax = 30.f;
inline float huntWindowNext(float cur, bool anyCandidate) {
    if (anyCandidate) return cur;
    return cur + kHuntWinStep <= kHuntWinMax + 0.01f ? cur + kHuntWinStep : kHuntWinStart;
}
// True when the numbers are kept for the next report (the window grew) rather than cleared (a fresh window).
inline bool huntKeepNumbers(float cur, bool anyCandidate) { return !anyCandidate && cur + kHuntWinStep <= kHuntWinMax + 0.01f; }

// ================================================================================================ random numbers
struct Rng {
    uint32_t s = 2463534242u;
    float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(s & 0xFFFFFF) / 16777216.f; }
    float range(float a, float b) { return a + (b - a) * next(); }
};

// ================================================================================================ what a blade sweeps
// The rubber went from segment a to segment b (aspect-corrected glass space). hit() says whether a thing of radius R at (X, Y) is under it, and
// which way and how far the blade moved there: (dx, dy) is the displacement of that point of the rubber, so the blade's speed is in it.
struct Sweep {
    Seg a, b;
    bool hit(float X, float Y, float R, float& dx, float& dy) const {
        if (!swept(a, b, X, Y, R)) return false;
        const float mix = 0.5f * (a.ix + b.ix), miy = 0.5f * (a.iy + b.iy), mox = 0.5f * (a.ox + b.ox), moy = 0.5f * (a.oy + b.oy);
        const float lx = mox - mix, ly = moy - miy, l2 = lx * lx + ly * ly;
        const float t = l2 > 1e-12f ? clamp01(((X - mix) * lx + (Y - miy) * ly) / l2) : 0.5f;
        dx = (b.ix - a.ix) * (1.f - t) + (b.ox - a.ox) * t; dy = (b.iy - a.iy) * (1.f - t) + (b.oy - a.oy) * t;
        return dx * dx + dy * dy > 1e-12f;
    }
};

}  // namespace wsr
}  // namespace cam
}  // namespace ffx
