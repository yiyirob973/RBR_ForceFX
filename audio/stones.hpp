// What makes one flying stone different from the next. Pure functions, no audio or Windows dependencies; tested in tests/stones_test.cpp.
//
//   size      how big the stone is (0 = grit, 1 = a fist-sized rock). The ground decides how big they tend to be (fine gravel throws grit,
//             coarse gravel throws rocks), the draw decides which one this is. Size sets pitch, level and where on the car it lands.
//   hardness  how hard the ground is (0 = snow, 1 = gravel on a hard base). Soft ground takes the edge off a hit.
//   bursts    a tyre does not throw stones evenly: it flings a handful, then nothing for a while. PlanBurst says how many and how far apart.
//   grains    a stone plays a short slice of its sample, not the whole file, starting at a real hit in it, so a few files give many sounds.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace ffx {
namespace stones {

inline double clamp01(double x) { return !(x > 0.0) ? 0.0 : (x > 1.0 ? 1.0 : x); }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }

// Handed from the trigger to the sink with each stone.
struct StoneInfo { float size = 0.5f; float hardness = 0.7f; };

// ---------------------------------------------------------------- the ground
struct Ground { double grain = 0.5; double hardness = 0.7; };   // grain: 0 fine .. 1 coarse

// From the game's material name (such as "Gravel_Coarse_Deep_Wet"), its class (0 tarmac, 1 loose, 2 rough, 3 slippery) and wetness (0..2).
inline Ground GroundOf(const std::string& name, int cls, int wet) {
    auto has = [&name](const char* w) { return name.find(w) != std::string::npos; };
    Ground g;
    if (has("Coarse")) g.grain = 0.85; else if (has("Medium")) g.grain = 0.5; else if (has("Fine")) g.grain = 0.15;
    else if (has("Dirt")) g.grain = 0.4; else if (has("Snow")) g.grain = 0.3; else if (has("Rough")) g.grain = 0.55; else if (has("Grass")) g.grain = 0.3;
    static const double byClass[4] = {0.9, 0.85, 0.4, 0.2};
    g.hardness = (cls >= 0 && cls < 4) ? byClass[cls] : 0.7;
    if (has("Tarmac") || has("Gravel")) g.hardness = has("Gravel") ? 0.9 : 0.95;
    else if (has("SnowOnIce")) g.hardness = 0.5;
    else if (has("Snow")) g.hardness = 0.2;
    else if (has("Dirt")) g.hardness = has("Soft") ? 0.3 : 0.45;
    else if (has("Grass")) g.hardness = 0.3;
    else if (has("Rough")) g.hardness = 0.5;
    else if (has("Water")) g.hardness = 0.15;
    g.hardness *= 1.0 - 0.2 * (wet < 0 ? 0 : (wet > 2 ? 2 : wet));   // wet ground is duller
    g.hardness = clamp01(g.hardness);
    return g;
}

// Which of `count` samples to play: r picks one at random, but never the one played last (when there is a choice).
inline size_t NextVariant(size_t count, size_t last, uint32_t r1, uint32_t r2) {
    if (count <= 1) return 0;
    size_t k = r1 % count;
    if (k == last) k = (k + 1 + r2 % (count - 1)) % count;
    return k;
}

// Which family of RBR samples a stone is taken from: 0 the ground's own stone sounds (Impact\Grus), 1 the extra stone sounds (Impact\Ranged), 2 the
// medium impacts (Impact\Medium), which only the bigger stones draw from. Families that are not in the sound folder are never picked.
inline int PickPool(bool haveRanged, bool haveMedium, double size, double r1, double r2) {
    const double wRanged = haveRanged ? 0.8 : 0.0;
    const double wMedium = haveMedium ? 0.6 * clamp01((size - 0.65) / 0.35) : 0.0;
    const double total = 1.0 + wRanged + wMedium, pick = clamp01(r1) * total;
    (void)r2;
    if (pick < 1.0) return 0;
    return pick < 1.0 + wRanged ? 1 : 2;
}

// ---------------------------------------------------------------- one stone
// u: a uniform draw in 0..1. Fine ground mostly throws small stones with the odd bigger one; coarse ground throws a fair mix and more big ones.
inline double DrawSize(double grain, double u) {
    u = clamp01(u);
    if (u > 0.96) return clamp01(0.8 + 0.2 * (u - 0.96) / 0.04);                // the rare big one
    const double k = lerp(3.0, 0.7, clamp01(grain));
    return clamp01(std::pow(u / 0.96, k));
}
// Small stones are high and tick; big ones are low and thud.
inline double SizeRate(double size) { return lerp(1.55, 0.62, clamp01(size)); }
// Level by size, before speed.
inline double SizeGain(double size) { return 0.35 + 0.65 * std::pow(clamp01(size), 0.7); }      // most stones are small: even grit has to be heard

// ---------------------------------------------------------------- bursts
struct Burst { int count = 1; double gapS[7] = {0, 0, 0, 0, 0, 0, 0}; };   // gap before stone 2, 3, ... (seconds)
// The average number of stones in a burst at this effort, so the burst rate can be set to keep the overall stone rate.
inline double ExpectedBurstCount(double push) {
    const double meanExtra = lerp(0.5, 3.0, clamp01(push));
    return std::min(8.0, 1.0 + 1.0 / (std::exp(1.0 / meanExtra) - 1.0));
}

// push: how hard the tyre works the ground, 0..1 (wheelspin, slide, throttle). u*: uniform draws.
inline Burst PlanBurst(double push, double u0, double u1, double u2) {
    Burst b;
    const double meanExtra = lerp(0.5, 3.0, clamp01(push));
    const int extra = (int)std::floor(-std::log(std::max(1e-6, 1.0 - clamp01(u0) * 0.999)) * meanExtra);   // geometric-ish: mostly 0..2, sometimes 5
    b.count = std::min(1 + extra, 8);
    uint32_t st = (uint32_t)(clamp01(u1) * 16777215.0) * 2654435761u + (uint32_t)(clamp01(u2) * 16777215.0) + 1u;
    for (int i = 0; i < b.count - 1 && i < 7; ++i) {
        st ^= st << 13; st ^= st >> 17; st ^= st << 5;
        const double r = (st & 0xFFFFFF) / 16777216.0;
        b.gapS[i] = 0.02 + 0.07 * r * r + 0.01 * i;                          // 20 to ~100 ms, mostly short, spreading out
    }
    return b;
}

// ---------------------------------------------------------------- grains
// How a one-shot plays: a slice of its sample, and how it is shaped. Frames are source frames. The default is the whole sample, untouched,
// which is how every other sound (impacts, crashes, creaks) plays.
struct ShotShape {
    double lo = 0.0, hi = -1.0;     // the slice (hi < 0: to the end)
    double fadeIn = 0.0, fadeOut = 0.0;   // frames, measured from where playback starts and ends
    bool reverse = false;           // plays from hi down to lo
    float lpHz = 0.0f;              // low-pass after the pitch change (0 = none): soft ground takes the edge off
};

// The loudness of a sample in 10 ms steps, used to start a slice where something actually happens.
inline std::vector<float> Envelope(const std::vector<float>& d, int win) {
    std::vector<float> env;
    if (win < 1) return env;
    for (size_t i = 0; i < d.size(); i += (size_t)win) {
        double s = 0; size_t e = std::min(d.size(), i + (size_t)win);
        for (size_t k = i; k < e; ++k) s += (double)d[k] * d[k];
        env.push_back((float)std::sqrt(s / (double)(e - i)));
    }
    return env;
}

// The slice for one stone. n: frames in the sample, sr: sample rate, env/win: from Envelope (may be empty), seed: any non-zero number.
inline ShotShape PlanGrain(size_t n, int sr, const std::vector<float>& env, int win, double size, double hardness, uint32_t seed) {
    ShotShape sh;
    uint32_t st = seed ? seed : 1u;
    auto rnd = [&st]() { st ^= st << 13; st ^= st >> 17; st ^= st << 5; return (st & 0xFFFFFF) / 16777216.0; };
    for (int k = 0; k < 3; ++k) rnd();
    const double lenF = lerp(0.035, 0.22, clamp01(size)) * (0.7 + 0.6 * rnd()) * sr;      // small stones are short ticks, big ones ring on
    const double hardF = clamp01(hardness);
    const double last = (double)n - 1.0;
    if (n >= 8) {
        if (lenF < 0.85 * last) {
            double lo = 0.0;
            if (rnd() > 0.3) {                                                             // 30% start at the sample's own attack
                float mx = 0; for (float e : env) mx = std::max(mx, e);
                std::vector<size_t> ok;                                                    // the 10 ms steps where there is sound and room for the slice
                for (size_t w = 0; win > 0 && w < env.size(); ++w) if (env[w] >= 0.25f * mx && mx > 0.0f && (double)(w * (size_t)win) <= last - lenF) ok.push_back(w);
                if (!ok.empty()) lo = std::min(last - lenF, (double)(ok[(size_t)(rnd() * ok.size()) % ok.size()] * (size_t)win) + rnd() * win);
                else if (env.empty() || mx <= 0.0f) lo = rnd() * (last - lenF);            // nothing known about the sample: anywhere
            }
            sh.lo = lo; sh.hi = lo + lenF;
            sh.fadeOut = std::min(0.45 * lenF, 0.045 * sr);
        }
        sh.reverse = size > 0.35 && rnd() < 0.12;
        if (sh.hi > 0.0) sh.fadeIn = (sh.lo > 0.0 || sh.reverse) ? 0.002 * sr : 0.0;   // a cut edge gets a 2 ms ramp; the sample's own attack is left alone
    }
    const double hz = 2500.0 + 16000.0 * std::pow(hardF, 1.5);                              // hard ground: open; dirt: a bit dull; snow: dull
    sh.lpHz = hz >= 17000.0 ? 0.0f : (float)hz;
    return sh;
}

}  // namespace stones
}  // namespace ffx
