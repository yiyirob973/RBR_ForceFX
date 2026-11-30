// The inside of the car, as DSP: what the plugin's own sounds (tyres, road, stones, impacts, water; not the engine, which is the game's)
// turn into when the listener is in the cabin. Pure logic, no Windows or audio access, tested in audio/tests/cabin_test.cpp.
// The design follows a vibro-acoustics report on exterior-to-interior transmission (see cabin.hpp for the numbers):
//
//   tyre and road noise  -> Airborne path:        mass law (about -6 dB/octave above 150 Hz), a coincidence peak, a narrower stereo image
//                        -> Structure-borne path: a steep low-pass at about 230 Hz into the cabin's air modes (71/118/138/149 Hz) and a mild
//                                                 asymmetric waveshaper
//                        -> both feed the Cabin Spatializer: 10 early reflections (1.2 to 14 ms) and a 4x4 feedback delay network
//   stones and impacts   -> Dispersion all-pass cascade (the bending-wave chirp) -> a bank of high-Q resonances of the structure,
//                           and a higher send into the same Cabin Spatializer (+6 dB)
//
// How inside the car the listener is (0 = outside, 1 = the closed cabin) is one parameter. It is not a crossfade between a dry and a wet
// copy of the sound, which would cancel against itself where the two copies are out of phase: the filters themselves move with it (the
// airborne cut-offs slide from 20 kHz down, the peak and the modes grow, the image narrows, the reflections come up and the modes sharpen).
#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <vector>
#include "cabin.hpp"

namespace ffx {

constexpr int kSampleRate = 44100;

namespace dsp {
constexpr double kPi = 3.14159265358979323846;
inline float flush(float v) { return std::fabs(v) < 1e-15f ? 0.0f : v; }         // keeps decaying tails from turning into slow denormals
}  // namespace dsp

struct Biquad {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    float process(float x) { float y = b0 * x + z1; z1 = dsp::flush(b1 * x - a1 * y + z2); z2 = dsp::flush(b2 * x - a2 * y); return y; }
    void set(double B0, double B1, double B2, double A0, double A1, double A2) {
        b0 = (float)(B0 / A0); b1 = (float)(B1 / A0); b2 = (float)(B2 / A0); a1 = (float)(A1 / A0); a2 = (float)(A2 / A0);
    }
    static double w0(double fc) { return 2 * dsp::kPi * std::min(fc, 0.45 * kSampleRate) / kSampleRate; }
    void lowpass(double fc, double q) {
        const double w = w0(fc), c = std::cos(w), al = std::sin(w) / (2 * q);
        set((1 - c) / 2, 1 - c, (1 - c) / 2, 1 + al, -2 * c, 1 - al);
    }
    // A resonance: gain 1 at fc and little anywhere else; the higher q, the narrower and the longer it rings.
    void bandpass(double fc, double q) {
        const double w = w0(fc), c = std::cos(w), al = std::sin(w) / (2 * q);
        set(al, 0.0, -al, 1 + al, -2 * c, 1 - al);
    }
    void peak(double fc, double gainDb, double q) {
        const double A = std::pow(10.0, gainDb / 40), w = w0(fc), c = std::cos(w), al = std::sin(w) / (2 * q);
        set(1 + al * A, -2 * c, 1 - al * A, 1 + al / A, -2 * c, 1 - al / A);
    }
    void lowShelf(double fc, double gainDb) {
        const double A = std::pow(10.0, gainDb / 40), w = w0(fc), c = std::cos(w);
        const double al = std::sin(w) / 2 * std::sqrt(2.0), sa = 2 * std::sqrt(A) * al;
        set(A * ((A + 1) - (A - 1) * c + sa), 2 * A * ((A - 1) - (A + 1) * c), A * ((A + 1) - (A - 1) * c - sa),
            (A + 1) + (A - 1) * c + sa, -2 * ((A - 1) + (A + 1) * c), (A + 1) + (A - 1) * c - sa);
    }
};

struct OnePole {
    float a = 1.0f, z = 0.0f;
    void lowpass(double fc) { a = (float)(1.0 - std::exp(-2.0 * dsp::kPi * std::min(fc, 0.45 * kSampleRate) / kSampleRate)); }
    float process(float x) { z += a * (x - z); z = dsp::flush(z); return z; }
};

// First-order all-pass: the level stays, the phase does not. Its delay is longest below fc, so a cascade of them lets the low end of a
// click arrive after its top: the downward chirp of a bending wave in a plate.
struct AllpassFirst {
    float a = 0.0f, z = 0.0f;
    void set(double fc) { const double t = std::tan(dsp::kPi * std::min(fc, 0.45 * kSampleRate) / kSampleRate); a = (float)((t - 1.0) / (t + 1.0)); }
    float process(float x) { const float y = a * x + z; z = dsp::flush(x - a * y); return y; }
};

// Early reflections and a feedback delay network: the short, dense echo of a small hard room. Mono in, stereo out.
class Spatializer {
public:
    static constexpr int kTaps = 10, kLines = 4;
    void init(const cabin::Profile& p) {
        buf_.assign(kBuf, 0.0f); w_ = 0;
        static const double ms[kTaps] = {1.2, 2.3, 3.4, 4.8, 6.1, 7.7, 9.2, 10.9, 12.4, 14.0};
        static const float sgn[kTaps] = {1, -1, 1, 1, -1, 1, -1, -1, 1, 1};
        for (int i = 0; i < kTaps; ++i) {
            tapN_[i] = std::max(1, (int)std::lround(ms[i] * 0.001 * kSampleRate));
            const float g = sgn[i] * 0.55f * (float)std::exp(-ms[i] / 12.0);        // the reflections weaken with the path
            tapL_[i] = (i % 2 == 0) ? g : 0.45f * g; tapR_[i] = (i % 2 == 0) ? 0.45f * g : g;   // alternate sides: a little width
        }
        erL_ = OnePole(); erR_ = OnePole(); erL_.lowpass(p.erDampHz); erR_.lowpass(p.erDampHz);
        static const int len[kLines] = {367, 541, 769, 997};                    // mutually prime: 8.3 to 22.6 ms
        const double t60 = std::max(0.02, p.t60);
        for (int i = 0; i < kLines; ++i) {
            line_[i].assign((size_t)len[i], 0.0f); pos_[i] = 0; damp_[i] = 0.0f;
            g_[i] = (float)std::pow(10.0, -3.0 * len[i] / (kSampleRate * t60));    // 60 dB down after t60
            dampA_[i] = (float)(1.0 - std::exp(-2.0 * dsp::kPi * std::min(0.8 * p.erDampHz, 0.45 * kSampleRate) / kSampleRate));
        }
    }
    void process(float in, float& l, float& r) {
        buf_[w_] = in;
        float el = 0, er = 0;
        for (int i = 0; i < kTaps; ++i) { const float v = buf_[(w_ + kBuf - (size_t)tapN_[i]) & (kBuf - 1)]; el += tapL_[i] * v; er += tapR_[i] * v; }
        w_ = (w_ + 1) & (kBuf - 1);
        el = erL_.process(el); er = erR_.process(er);
        float v[kLines];
        for (int i = 0; i < kLines; ++i) { const float y = line_[i][pos_[i]]; damp_[i] += dampA_[i] * (y - damp_[i]); damp_[i] = dsp::flush(damp_[i]); v[i] = g_[i] * damp_[i]; }
        const float s0 = 0.5f * (v[0] + v[1] + v[2] + v[3]), s1 = 0.5f * (v[0] - v[1] + v[2] - v[3]),
                    s2 = 0.5f * (v[0] + v[1] - v[2] - v[3]), s3 = 0.5f * (v[0] - v[1] - v[2] + v[3]);   // Hadamard mixing
        const float feed = 0.5f * in, s[kLines] = {s0, s1, s2, s3};
        for (int i = 0; i < kLines; ++i) { line_[i][pos_[i]] = dsp::flush(feed + s[i]); if (++pos_[i] >= line_[i].size()) pos_[i] = 0; }
        l = kEarly * el + kTail * 0.5f * (v[0] + v[2]);
        r = kEarly * er + kTail * 0.5f * (v[1] + v[3]);
    }
private:
    static constexpr size_t kBuf = 1024;                                          // a power of two, longer than 14 ms
    static constexpr float kEarly = 0.30f, kTail = 0.35f;
    std::vector<float> buf_; size_t w_ = 0; int tapN_[kTaps] = {}; float tapL_[kTaps] = {}, tapR_[kTaps] = {};
    OnePole erL_, erR_;
    std::vector<float> line_[kLines]; size_t pos_[kLines] = {}; float g_[kLines] = {}, damp_[kLines] = {}, dampA_[kLines] = {};
};

class CabinFilter {
public:
    bool enabled = false;
    void configure(bool on, const cabin::Profile& p = cabin::Race()) {
        enabled = on; p_ = p;
        for (int c = 0; c < 2; ++c) {
            slp1_[c] = Biquad(); slp2_[c] = Biquad(); slp1_[c].lowpass(cabin::kStructureLowpassHz, 0.5412); slp2_[c].lowpass(cabin::kStructureLowpassHz, 1.3066);   // 4th order
            lp1_[c] = OnePole(); lp2_[c] = OnePole(); coinc_[c] = Biquad();
            for (int k = 0; k < 4; ++k) mode_[c][k] = Biquad();
        }
        air_.init(p); direct_.init(p);
        paramsAmt_ = -1.0f; updateParams(1.0f); paramsAmt_ = -1.0f;
        for (int l = 0; l < kLanes; ++l) { lane_[l] = Lane(); retune(l, 0x9E3779B9u * (uint32_t)(l + 1), cabin::Spot()); }
    }
    // How inside the car the listener is, 0..1 (the camera view): 0 leaves the sound alone, 1 is the full cabin. Safe from any thread.
    void setInside(float a) { target_ = std::min(1.0f, std::max(0.0f, std::isfinite(a) ? a : 1.0f)); }
    float inside() const { return amt_; }

    // Tyre and road noise: the airborne and the structure-borne path, then the reflections. Stereo interleaved.
    void process(float* out, int frames) {
        if (!enabled) return;
        const float tgt = target_.load();
        if (amt_ <= 0.0005f && tgt <= 0.0005f) { amt_ = 0.0f; return; }          // outside the car: the sound is left alone
        const float k = 1.0f - std::exp(-1.0f / (0.12f * (float)kSampleRate));    // a camera switch moves over about a third of a second
        for (int i = 0; i < frames; ++i) {
            amt_ += (tgt - amt_) * k;
            if ((i & 31) == 0 && std::fabs(amt_ - paramsAmt_) > 0.002f) updateParams(amt_);
            const float x[2] = {out[2 * i], out[2 * i + 1]};
            const float m = 0.5f * (x[0] + x[1]), sd = 0.5f * (x[0] - x[1]) * side_;     // the cabin is narrower than the open air
            const float xc[2] = {m + sd, m - sd};
            float proc[2];
            for (int c = 0; c < 2; ++c) {
                const float air = coinc_[c].process(lp2_[c].process(lp1_[c].process(xc[c])));
                const float lf = slp2_[c].process(slp1_[c].process(xc[c]));
                float modes = 0; for (int q = 0; q < 4; ++q) modes += modeG_[q] * mode_[c][q].process(lf);
                proc[c] = air + shape(modes);
            }
            float l, r; air_.process(0.5f * (proc[0] + proc[1]), l, r);
            proc[0] += amt_ * l; proc[1] += amt_ * r;
            const float mix = std::min(1.0f, amt_ * 10.0f);                            // only the last tenth of the way out is a plain blend
            out[2 * i] = x[0] + (proc[0] - x[0]) * mix; out[2 * i + 1] = x[1] + (proc[1] - x[1]) * mix;
        }
    }

    // The sounds that hit the car's own structure (stones, impacts, crashes). Each hit gets a lane of its own, retuned at random when the hit
    // starts (which modes ring, how long, how bright, how big the chirp), so no two stones sound the same: a fixed set of resonances makes
    // every hit ring like the same board. A lane's sound goes through the dispersion all-pass cascade (the bright click first, the low thump a
    // few ms later) into a bank of high-Q resonances, and the sum sends more into the reflections than the airborne sound does.
    // Nothing is done outside the car or with the cabin off: the hits are just added. Same camera view as process(), which must run first.
    static constexpr int kLanes = 6, kModes = 12;
    // The lane for a hit that is starting: the one that has been quiet the longest. Call from the audio thread only.
    int pickLane() {
        int best = 0; for (int l = 1; l < kLanes; ++l) if (lane_[l].tail < lane_[best].tail) best = l;
        lane_[best].tail = kTailSamples; return best;
    }
    // lanes[l]: the stereo interleaved hits of this buffer in lane l (zeros if none); seed[l] != 0: a new hit starts in lane l; wrote[l]: lane l has
    // sound in this buffer. The result is ADDED to out.
    // spots (optional): where on the car each new hit landed (cabin::Spot), which sets how that lane is tuned; null = at random as before.
    void processLanes(float* const lanes[kLanes], const uint32_t seed[kLanes], const bool wrote[kLanes], int frames, float* out, const cabin::Spot* spots = nullptr) {
        if (frames <= 0) return;
        const bool inside = enabled && amt_ > 0.0005f;
        if (!inside) {
            for (int l = 0; l < kLanes; ++l) { lane_[l].tail = 0; if (lanes[l] && wrote[l]) for (int i = 0; i < 2 * frames; ++i) out[i] += lanes[l][i]; }
            return;
        }
        if (proc_.size() < 2 * (size_t)frames) { proc_.assign(2 * (size_t)frames, 0.0f); dry_.assign(2 * (size_t)frames, 0.0f); }
        std::fill(proc_.begin(), proc_.begin() + 2 * (size_t)frames, 0.0f); std::fill(dry_.begin(), dry_.begin() + 2 * (size_t)frames, 0.0f);
        for (int l = 0; l < kLanes; ++l) {
            if (!lanes[l]) continue;
            Lane& L = lane_[l];
            if (seed[l]) retune(l, seed[l], spots ? spots[l] : cabin::Spot());
            if (wrote[l]) L.tail = kTailSamples; else if (L.tail > 0) L.tail -= frames; else continue;
            for (int i = 0; i < frames; ++i) {
                for (int c = 0; c < 2; ++c) {
                    const float x = lanes[l][2 * i + c];
                    float d = x; for (int q = 0; q < 6; ++q) d = L.disp[c][q].process(d);
                    float ring = 0; for (int q = 0; q < kModes; ++q) ring += L.g[q] * L.modal[c][q].process(d);
                    dry_[2 * i + c] += x;
                    proc_[2 * i + c] += L.dry * L.lp[c].process(L.shelf[c].process(d)) + L.mix * ring;
                }
            }
        }
        const float a = amt_;
        for (int i = 0; i < frames; ++i) {
            float l, r; direct_.process((float)cabin::kDebrisSend * 0.5f * (proc_[2 * i] + proc_[2 * i + 1]), l, r);
            const float p0 = proc_[2 * i] + (float)cabin::kDirectRoom * l, p1 = proc_[2 * i + 1] + (float)cabin::kDirectRoom * r;
            out[2 * i] += dry_[2 * i] + (p0 - dry_[2 * i]) * a; out[2 * i + 1] += dry_[2 * i + 1] + (p1 - dry_[2 * i + 1]) * a;
        }
    }
    // One buffer of hits, in place: for a single stream of hits (and the tests). seed != 0 starts a new hit on lane 0.
    void processDirect(float* buf, int frames, uint32_t seed = 0, cabin::Spot spot = cabin::Spot()) {
        if (frames <= 0) return;
        std::vector<float> out(2 * (size_t)frames, 0.0f);
        float* lanes[kLanes] = {buf, nullptr, nullptr, nullptr, nullptr, nullptr};
        uint32_t seeds[kLanes] = {seed, 0, 0, 0, 0, 0}; bool wrote[kLanes] = {true, false, false, false, false, false};
        const cabin::Spot spots[kLanes] = {spot, spot, spot, spot, spot, spot};
        processLanes(lanes, seeds, wrote, frames, out.data(), spots);
        std::copy(out.begin(), out.end(), buf);
    }
    // The next seed for a hit, never 0.
    uint32_t nextSeed() { seedState_ = seedState_ * 1664525u + 1013904223u; return seedState_ | 1u; }

private:
    // A mild, asymmetric waveshaper (slope 1 at rest): sheet metal buzzing when it is driven hard.
    static float shape(float x) {
        constexpr float k = 1.5f, b = 0.1f;
        static const float t0 = std::tanh(k * b), slope = k * (1.0f - t0 * t0);
        return (std::tanh(k * (x + b)) - t0) / slope;
    }
    struct Lane {
        Biquad modal[2][kModes], lp[2], shelf[2]; AllpassFirst disp[2][6];
        float g[kModes] = {}, mix = 0.0f, dry = 1.0f; int tail = 0;
    };
    // Tunes a lane for a new hit, at random from `seed`, and by where on the car it landed (the Spot). The low panel modes are heavily damped
    // (the floor is underseal and plastic: a muted thump, not a ring); the plate modes above 1 kHz ring, each with its own frequency, damping and
    // level; the whole thing varies from hit to hit. The place changes the character itself: which band the modes sit in, how long they ring,
    // how bright the hit stays, how much low end it carries and how big the bending-wave chirp is (a far hit has travelled through more structure).
    struct Recipe {
        double lowLo, lowHi, lowQ0, lowQ1, lowW;       // the 3 low panel modes: frequency range, Q range, weight
        double plLo, plHi, qScale, wScale;             // the plate modes: frequency range, ring (x debrisQ), level
        double topLo, topHi, shelfScale, chirpLo, chirpHi, mixScale;   // how bright, how much low end, the chirp, how much ring is added
    };
    static Recipe recipeFor(const cabin::Spot& s) {
        switch (s.place) {
            //                lowLo lowHi lowQ0 lowQ1 lowW  plLo  plHi   qScale wScale topLo  topHi shelf chirpLo chirpHi mix
            case cabin::Place::Arch:  return {300, 620, 10, 18, 0.45, 1400, 7800, 1.00, 1.00, 7500, 11000, -1.0, 0.65, 1.00, 0.9};   // thin shell beside you: a bright, short tick
            case cabin::Place::Floor: return {150, 360,  6, 11, 1.00,  600, 2600, 0.30, 0.55, 2600,  4600, 4.0, 1.05, 1.40, 0.6};   // thick and heavy: a dull thud, little ring
            case cabin::Place::Sill:  return {380, 900,  9, 16, 0.30,  500, 3200, 1.25, 1.00, 5500,  9000, -0.5, 0.75, 1.15, 1.2};   // a big thin panel: a mid ping that rings
            case cabin::Place::Rear:  return { 85, 210,  5,  9, 1.10,  450, 2400, 0.40, 0.45, 2000,  4200, 4.0, 1.15, 1.50, 0.6};   // boot and bumper, far off: a muffled, boxy knock
            case cabin::Place::Glass: return {900, 1600,14, 24, 0.10, 2200, 9500, 1.80, 1.50, 15000, 19000, -9.0, 0.50, 0.80, 1.0};  // hard and tiny: a sharp tink
            default: break;
        }
        return {260, 520, 8, 16, 0.6, 1100, 7500, 1.00, 1.00, 6500, 11000, 1.0, 0.75, 1.25, 1.0};                                 // not known: as it always was
    }
    void retune(int l, uint32_t seed, const cabin::Spot& spot) {
        Lane& L = lane_[l];
        uint32_t st = seed ? seed : 1u;
        auto rnd = [&st]() { st ^= st << 13; st ^= st >> 17; st ^= st << 5; return (double)(st & 0xFFFFFF) / 16777216.0; };
        for (int k = 0; k < 4; ++k) rnd();                                         // the first few draws of a xorshift are too alike
        const Recipe R = recipeFor(spot);
        const double distNorm = std::min(1.0, std::max(0.0, (double)spot.distance));
        const bool known = spot.place != cabin::Place::Any;
        double f[kModes], q[kModes], w[kModes]; int n = 0;
        for (; n < 3; ++n) { f[n] = R.lowLo * std::pow(R.lowHi / R.lowLo, rnd()); q[n] = R.lowQ0 + (R.lowQ1 - R.lowQ0) * rnd(); w[n] = R.lowW; }   // damped
        for (int tries = 0; n < kModes && tries < 400; ++tries) {
            const double x = R.plLo * std::pow(R.plHi / R.plLo, rnd()); bool ok = true;
            for (int j = 3; j < n; ++j) if (std::fabs(std::log(x / f[j])) < 0.08) ok = false;     // no two plate modes within 8 %
            if (ok) { f[n] = x; q[n] = p_.debrisQ * R.qScale * (0.4 + 0.9 * rnd()); w[n] = R.wScale * (0.5 + 0.5 * rnd()) * std::pow(x / 2000.0, -0.3); ++n; }
        }
        for (; n < kModes; ++n) { f[n] = R.plLo * (1.0 + 0.5 * (n - 3)); q[n] = p_.debrisQ * R.qScale; w[n] = 0.5 * R.wScale; }    // (only if the draws kept clashing)
        const double ear = 1.015 + 0.02 * rnd();                                   // a little different per ear
        for (int c = 0; c < 2; ++c)
            for (int k = 0; k < kModes; ++k) { L.modal[c][k] = Biquad(); L.modal[c][k].bandpass(f[k] * (c ? ear : 1.0), q[k]); }
        for (int k = 0; k < kModes; ++k) L.g[k] = (float)(w[k] * cabin::kModalKappa / std::sqrt(2.0 * f[k] / (q[k] * kSampleRate)));
        L.mix = (float)(cabin::kModalMix * R.mixScale * (0.7 + 0.6 * rnd()));
        const double chirp = (R.chirpLo + (R.chirpHi - R.chirpLo) * rnd()) * (known ? 1.0 + 0.5 * distNorm : 1.0);   // how big the bending-wave chirp is
        const double top = (R.topLo + (R.topHi - R.topLo) * rnd()) * (known ? 1.0 - 0.35 * distNorm : 1.0);
        const double shelfDb = cabin::kDirectShelfDb * R.shelfScale * (0.5 + rnd());
        for (int c = 0; c < 2; ++c) {
            for (int k = 0; k < 6; ++k) { L.disp[c][k] = AllpassFirst(); L.disp[c][k].set(cabin::kDispersionHz[k] * chirp); }
            L.lp[c] = Biquad(); L.lp[c].lowpass(top, 0.7071); L.shelf[c] = Biquad(); L.shelf[c].lowShelf(250.0, shelfDb);
        }
        L.dry = (float)std::pow(10.0, cabin::kDirectGainDb / 20.0);
    }

    // Everything that depends on how inside the car the listener is: the filters move, they do not crossfade.
    void updateParams(float a) {
        const double aa = std::min(1.0, std::max(0.0, (double)a));
        const double top = 0.45 * kSampleRate;
        for (int c = 0; c < 2; ++c) {
            lp1_[c].lowpass(std::pow(top, 1.0 - aa) * std::pow(p_.airLp1Hz, aa));
            lp2_[c].lowpass(std::pow(top, 1.0 - aa) * std::pow(p_.airLp2Hz, aa));
            coinc_[c].peak(p_.coincidenceHz, p_.coincidenceDb * aa, p_.coincidenceQ);
            for (int k = 0; k < 4; ++k) mode_[c][k].bandpass(cabin::kModeHz[k], p_.modeQ * (0.5 + 0.5 * aa));   // a vented cabin rings less
        }
        for (int k = 0; k < 4; ++k) modeG_[k] = (float)((std::pow(10.0, p_.modeDb / 20.0) - 1.0) * aa);
        side_ = (float)(1.0 - (1.0 - p_.sideKeep) * aa);
        paramsAmt_ = a;
    }

    cabin::Profile p_ = cabin::Race();
    OnePole lp1_[2], lp2_[2]; Biquad coinc_[2];                       // airborne
    Biquad slp1_[2], slp2_[2], mode_[2][4]; float modeG_[4] = {0, 0, 0, 0};   // structure-borne
    float side_ = 1.0f, paramsAmt_ = -1.0f;
    Spatializer air_;
    Lane lane_[kLanes]; Spatializer direct_;                          // debris
    std::vector<float> proc_, dry_; uint32_t seedState_ = 12345u;
    static constexpr int kTailSamples = (int)(0.5 * kSampleRate);       // a lane is left alone this long after its last hit
    float amt_ = 1.0f;                                                // until the camera view is known the cockpit is assumed
    std::atomic<float> target_{1.0f};
};

}  // namespace ffx
