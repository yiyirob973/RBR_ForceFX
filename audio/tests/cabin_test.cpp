// Tests for the inside of the car: the camera view deciding how inside the sound is, the cabin filter, and how the controller follows the view. Self-contained; build and run from this folder:
//   g++ -std=c++17 -O1 -I../.. cabin_test.cpp -o cabin_test && ./cabin_test
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <random>
#include "core.hpp"
#include "audio.hpp"
#include "tests/mini_test.hpp"

using namespace ffx;

static const float kNaN = std::numeric_limits<float>::quiet_NaN();

// ---------------------------------------------------------------------------------------------------- the view
TEST(camera_types_inside_the_car_are_the_cockpit_family) {
    CHECK(cabin::ViewOf(5, 3, 6) == 1); CHECK(cabin::ViewOf(3, 3, 6) == 1); CHECK(cabin::ViewOf(6, 3, 6) == 1);
    CHECK(cabin::ViewOf(0, 3, 6) == 0); CHECK(cabin::ViewOf(2, 3, 6) == 0); CHECK(cabin::ViewOf(7, 3, 6) == 0);
    CHECK(cabin::ViewOf(-1, 3, 6) == -1);
    CHECK(cabin::ViewOf(5, 5, 5) == 1 && cabin::ViewOf(4, 5, 5) == 0);                 // the range can be set
}
TEST(inside_starts_inside_and_moves_smoothly_to_outside_and_back) {
    cabin::Inside in; CHECK(in.Value() == 1.0f);
    float prev = 1.0f; float v = 1.0f;
    for (int i = 0; i < 30; ++i) { v = in.Step(0, 1.0 / 60); CHECK(v <= prev + 1e-6f); CHECK(prev - v < 0.2f); prev = v; }   // no jump
    CHECK(v < 0.8f && v > 0.0f);
    for (int i = 0; i < 300; ++i) v = in.Step(0, 1.0 / 60);
    CHECK(v < 0.001f);
    prev = v; for (int i = 0; i < 300; ++i) { v = in.Step(1, 1.0 / 60); CHECK(v >= prev - 1e-6f); prev = v; }
    CHECK(v > 0.999f);
}
TEST(a_view_that_is_not_known_counts_as_inside) {
    cabin::Inside in; for (int i = 0; i < 300; ++i) in.Step(0, 1.0 / 60);
    CHECK(in.Value() < 0.01f);
    for (int i = 0; i < 300; ++i) in.Step(-1, 1.0 / 60);
    CHECK(in.Value() > 0.99f);
}
TEST(inside_survives_bad_time_steps) {
    cabin::Inside in; for (int i = 0; i < 20; ++i) in.Step(0, (double)kNaN); in.Step(0, -1.0); in.Step(0, 1e9);
    CHECK(std::isfinite(in.Value()) && in.Value() >= 0.0f && in.Value() <= 1.0f);
}

// ---------------------------------------------------------------------------------------------------- the cabin filter
static std::vector<float> tone(double hz, int frames) {
    std::vector<float> d(2 * (size_t)frames);
    for (int i = 0; i < frames; ++i) d[2 * i] = d[2 * i + 1] = (float)(0.5 * std::sin(2.0 * 3.14159265358979 * hz * i / kSampleRate));
    return d;
}
static void setupFilter(CabinFilter& f) { f.configure(true); }

TEST(outside_the_car_the_filter_leaves_the_sound_exactly_alone) {
    CabinFilter f; setupFilter(f); f.setInside(0.0f);
    std::vector<float> warm = tone(1000, 44100); f.process(warm.data(), 44100);          // let it settle outside
    std::vector<float> d = tone(3000, 4096), ref = d; f.process(d.data(), 4096);
    for (size_t i = 0; i < d.size(); ++i) CHECK(d[i] == ref[i]);
}
TEST(a_view_switch_crossfades_without_clicks) {
    CabinFilter f; setupFilter(f); f.setInside(1.0f);
    std::vector<float> warm = tone(300, 44100); f.process(warm.data(), 44100);
    f.setInside(0.0f);
    std::vector<float> d = tone(300, 44100); f.process(d.data(), 44100);
    double maxStep = 0; for (size_t i = 2; i < d.size(); i += 2) maxStep = std::max(maxStep, (double)std::fabs(d[i] - d[i - 2]));
    CHECK(maxStep < 0.08);                                   // a 300 Hz tone of 0.5 amplitude moves at most about 0.02 a sample; no jump
    CHECK(f.inside() < 0.01f);
}
TEST(a_disabled_filter_does_nothing_and_it_starts_inside_for_a_view_not_yet_known) {
    CabinFilter off; std::vector<float> d = tone(4000, 2048), ref = d; off.process(d.data(), 2048);
    for (size_t i = 0; i < d.size(); ++i) CHECK(d[i] == ref[i]);
    CabinFilter on; setupFilter(on); CHECK(on.inside() == 1.0f);
    on.setInside(kNaN); std::vector<float> e = tone(4000, 2048); on.process(e.data(), 2048); for (float x : e) CHECK(std::isfinite(x));
}

// ---------------------------------------------------------------------------------------------------- the cabin, as the report describes it
static double gainDb(const cabin::Profile& p, double hz, float inside, bool side = false) {
    CabinFilter f; f.configure(true, p); f.setInside(inside);
    const int n = 2 * kSampleRate; std::vector<float> d(2 * (size_t)n);
    for (int i = 0; i < n; ++i) { const float v = (float)(0.3 * std::sin(2.0 * 3.14159265358979 * hz * i / kSampleRate)); d[2 * i] = v; d[2 * i + 1] = side ? -v : v; }
    std::vector<float> o = d; f.process(o.data(), n);
    double a = 0, b = 0; for (size_t i = (size_t)n; i < o.size(); ++i) { a += (double)o[i] * o[i]; b += (double)d[i] * d[i]; }
    return 10.0 * std::log10(a / b);
}
static double avgGainDb(const cabin::Profile& p, double hz, float inside) {              // a few nearby tones: the reflections make the response ripple
    double a = 0; const double f[5] = {0.92, 0.96, 1.0, 1.04, 1.08}; for (double k : f) a += std::pow(10.0, gainDb(p, hz * k, inside) / 10.0);
    return 10.0 * std::log10(a / 5.0);
}
TEST(inside_the_mass_law_cuts_the_top_and_the_cabin_modes_boost_the_low_end) {
    const cabin::Profile r = cabin::Race();
    CHECK(gainDb(r, 1000, 1.0f) < -3.0 && gainDb(r, 1000, 1.0f) > -14.0);
    CHECK(avgGainDb(r, 8000, 1.0f) < -25.0);                                         // the top is well down
    CHECK(avgGainDb(r, 5000, 1.0f) < avgGainDb(r, 1000, 1.0f) - 6.0);                // and it keeps falling with frequency
    CHECK(gainDb(r, 71, 1.0f) > 6.0 && gainDb(r, 118, 1.0f) > 4.0);                  // the cabin's air modes ring the low end up: boomy
    CHECK(gainDb(r, 71, 1.0f) > gainDb(r, 300, 1.0f) + 6.0);
    for (double hz : {71.0, 118.0, 500.0, 3000.0}) CHECK(std::fabs(gainDb(r, hz, 0.0f)) < 1e-4);   // outside nothing changes
}
TEST(the_coincidence_peak_lets_a_band_through_again) {
    cabin::Profile with = cabin::Race(), without = with; without.coincidenceDb = 0.0;
    CHECK(avgGainDb(with, 3800, 1.0f) > avgGainDb(without, 3800, 1.0f) + 5.0);       // +8 dB at 3.8 kHz
    CHECK(std::fabs(avgGainDb(with, 400, 1.0f) - avgGainDb(without, 400, 1.0f)) < 0.5);   // and nowhere near it
}
TEST(the_cabin_is_narrower_than_the_open_air) {
    const cabin::Profile r = cabin::Race();
    const double mid = avgGainDb(r, 400, 1.0f), side = [&] { double a = 0; for (double k : {0.92, 0.96, 1.0, 1.04, 1.08}) a += std::pow(10.0, gainDb(r, 400 * k, 1.0f, true) / 10.0); return 10.0 * std::log10(a / 5.0); }();
    CHECK(side < mid - 3.0);                                                         // the side signal loses at least 3 dB more than the middle
    CHECK(std::fabs(gainDb(r, 400, 0.0f, true)) < 1e-4);
}
TEST(the_cabin_moves_with_the_view_and_does_not_crossfade_against_itself) {
    // a steady 1 kHz tone while the view goes from outside to inside: it only gets quieter, smoothly, with no dip below where it ends up
    const cabin::Profile r = cabin::Race(); const double finalGain = std::pow(10.0, gainDb(r, 1000, 1.0f) / 20.0);
    CabinFilter f; f.configure(true, r); f.setInside(0.0f);
    std::vector<float> warm(2 * kSampleRate, 0.0f); f.process(warm.data(), kSampleRate);
    f.setInside(1.0f);
    const int n = kSampleRate; std::vector<float> d(2 * (size_t)n);
    for (int i = 0; i < n; ++i) d[2 * i] = d[2 * i + 1] = (float)(0.3 * std::sin(2.0 * 3.14159265358979 * 1000.0 * i / kSampleRate));
    f.process(d.data(), n);
    const int win = kSampleRate / 100;                                                  // 10 ms
    double lowest = 1e9, highest = 0;
    for (int w = 0; w + win <= n; w += win) { double a = 0; for (int i = w; i < w + win; ++i) a += (double)d[2 * i] * d[2 * i]; const double rms = std::sqrt(a / win) / (0.3 / std::sqrt(2.0)); lowest = std::min(lowest, rms); highest = std::max(highest, rms); }
    CHECK(lowest > 0.8 * finalGain);
    CHECK(highest < 1.15);
}
TEST(the_early_reflections_start_at_about_1_ms_and_the_network_decays_in_the_set_time) {
    Spatializer sp; sp.init(cabin::Race());
    std::vector<float> L(kSampleRate), R(kSampleRate); float l, r;
    for (int i = 0; i < kSampleRate; ++i) { sp.process(i == 0 ? 1.0f : 0.0f, l, r); L[i] = l; R[i] = r; }
    int first = -1; for (int i = 0; i < kSampleRate && first < 0; ++i) if (std::fabs(L[i]) + std::fabs(R[i]) > 1e-6f) first = i;
    CHECK(first >= (int)(0.0011 * kSampleRate) && first <= (int)(0.0014 * kSampleRate));    // the first reflection, 1.2 ms
    double early = 0, late = 0; for (int i = 0; i < (int)(0.015 * kSampleRate); ++i) early += (double)L[i] * L[i] + (double)R[i] * R[i];
    for (int i = (int)(0.015 * kSampleRate); i < (int)(0.030 * kSampleRate); ++i) late += (double)L[i] * L[i] + (double)R[i] * R[i];
    CHECK(early > 1e-3 && late > 0.0);                                                   // the early reflections come first; the network follows
    auto t60 = [](const cabin::Profile& p) {
        Spatializer s; s.init(p); std::vector<double> e(kSampleRate); float a, b;
        for (int i = 0; i < kSampleRate; ++i) { s.process(i == 0 ? 1.0f : 0.0f, a, b); e[i] = (double)a * a + (double)b * b; }
        std::vector<double> edc(e.size()); double acc = 0; for (size_t i = e.size(); i-- > 0;) { acc += e[i]; edc[i] = acc; }
        int t5 = -1, t25 = -1; for (size_t i = 0; i < e.size(); ++i) { const double db = 10.0 * std::log10(edc[i] / edc[0] + 1e-30); if (t5 < 0 && db < -5.0) t5 = (int)i; if (t25 < 0 && db < -25.0) { t25 = (int)i; break; } }
        return t25 > t5 && t5 >= 0 ? 3.0 * (t25 - t5) / kSampleRate : -1.0;
    };
    const double race = t60(cabin::Race());
    CHECK(race > 0.10 && race < 0.26);                                                   // a stripped shell: about 0.19 s
}
TEST(the_dispersion_cascade_delays_the_low_end_of_a_click_by_a_few_ms) {
    AllpassFirst ap[6]; for (int k = 0; k < 6; ++k) ap[k].set(cabin::kDispersionHz[k]);
    auto phase = [&](double hz) {
        for (auto& a : ap) a = AllpassFirst();
        for (int k = 0; k < 6; ++k) ap[k].set(cabin::kDispersionHz[k]);
        double sx = 0, cx = 0; const int n = 4 * kSampleRate;
        for (int i = 0; i < n; ++i) { float v = (float)std::sin(2.0 * 3.14159265358979 * hz * i / kSampleRate); for (auto& a : ap) v = a.process(v);
            if (i > kSampleRate) { sx += v * std::sin(2.0 * 3.14159265358979 * hz * i / kSampleRate); cx += v * std::cos(2.0 * 3.14159265358979 * hz * i / kSampleRate); } }
        return std::atan2(cx, sx);
    };
    auto groupDelayMs = [&](double hz) { const double d = 8.0; double dp = phase(hz + d) - phase(hz); while (dp > 3.14159265358979) dp -= 2 * 3.14159265358979; while (dp < -3.14159265358979) dp += 2 * 3.14159265358979; return -1000.0 * dp / (2 * 3.14159265358979 * d); };   // the correlation gives minus the phase
    const double low = groupDelayMs(200.0), high = groupDelayMs(6000.0);
    CHECK(low - high > 1.4 && low - high < 3.2);                                         // the bright click first, the thump 1.5 to 3 ms later
    for (int k = 0; k < 6; ++k) { AllpassFirst a; a.set(cabin::kDispersionHz[k]); CHECK(std::fabs(a.a) < 1.0f); }
}
// A stone: a short burst of noise.
static std::vector<float> burst(int n = 200) { std::vector<float> d(2000, 0.0f); std::mt19937 e(11); std::uniform_real_distribution<float> u(-1.0f, 1.0f); for (int i = 0; i < n; ++i) d[i] = u(e) * std::exp(-(float)i / 40.0f); return d; }
static double ringEnergy(const cabin::Profile& p, float inside, double fromMs, double toMs, uint32_t seed = 0) {
    CabinFilter f; f.configure(true, p); f.setInside(inside);
    std::vector<float> w(2 * kSampleRate, 0.0f); f.process(w.data(), kSampleRate);
    const std::vector<float> b = burst(); const int n = kSampleRate / 2; std::vector<float> d(2 * (size_t)n, 0.0f);
    for (size_t i = 0; i < b.size(); ++i) d[2 * i] = d[2 * i + 1] = 0.8f * b[i];
    f.processDirect(d.data(), n, seed);
    double e = 0; for (int i = (int)(fromMs * 0.001 * kSampleRate); i < (int)(toMs * 0.001 * kSampleRate); ++i) e += (double)d[2 * i] * d[2 * i] + (double)d[2 * i + 1] * d[2 * i + 1];
    return e;
}
static double ringAvg(const cabin::Profile& p, float inside, double fromMs, double toMs) { double a = 0; for (uint32_t k = 1; k <= 12; ++k) a += ringEnergy(p, inside, fromMs, toMs, 0x1234567u * k + 1); return a / 12.0; }
TEST(a_stone_rings_the_structure_longer_in_a_stripped_shell_than_in_a_damped_one) {
    cabin::Profile ringing = cabin::Race(), dead = cabin::Race(); ringing.debrisQ = 300.0; dead.debrisQ = 2.0;   // the ring is kept modest in the real cabin (Q 70), so compare the extremes
    const double a = ringAvg(ringing, 1.0f, 25.0, 90.0), b = ringAvg(dead, 1.0f, 25.0, 90.0);
    CHECK(a > 1.5 * b);                                                                  // the modes are still ringing after the click is over
    CHECK(ringAvg(cabin::Race(), 1.0f, 25.0, 90.0) > 100.0 * ringAvg(cabin::Race(), 0.0f, 25.0, 90.0));   // and outside the car there is no cabin at all
}
// Where the ring's energy sits, as the ratio of two bands (1.5 to 3 kHz against 3 to 7 kHz), for one hit.
static double ringTilt(uint32_t seed) {
    CabinFilter f; f.configure(true); f.setInside(1.0f);
    std::vector<float> w(2 * kSampleRate, 0.0f); f.process(w.data(), kSampleRate);
    const std::vector<float> b = burst(); const int n = kSampleRate / 4; std::vector<float> d(2 * (size_t)n, 0.0f);
    for (size_t i = 0; i < b.size(); ++i) d[2 * i] = d[2 * i + 1] = 0.8f * b[i];
    f.processDirect(d.data(), n, seed);
    Biquad lo, hi; lo.bandpass(2200.0, 0.8); hi.bandpass(4600.0, 0.8);
    double el = 0, eh = 0; for (int i = (int)(0.006 * kSampleRate); i < (int)(0.080 * kSampleRate); ++i) { const double x = d[2 * i]; const double a = lo.process((float)x), c = hi.process((float)x); el += a * a; eh += c * c; }
    return el / (eh + 1e-12);
}
TEST(no_two_hits_ring_the_same_way) {
    // a fixed set of resonances makes every stone ring like the same board: the ring must differ from hit to hit
    std::vector<double> t; for (uint32_t k = 1; k <= 16; ++k) t.push_back(ringTilt(0x9E3779B9u * k + 7));
    double m = 0; for (double x : t) m += x; m /= t.size(); double v = 0; for (double x : t) v += (x - m) * (x - m); v = std::sqrt(v / t.size());
    CHECK(v / m > 0.2);                                                                  // the spread of the tone balance across hits
    CHECK(ringTilt(11) == ringTilt(11));                                                 // the same hit is the same sound
    CHECK(ringTilt(11) != ringTilt(12));
}
// Three kinds of hit: a bright crack, a mid crack, a dull thud.
static std::vector<float> kindOfHit(int kind) {
    std::vector<float> d(6000, 0.0f); std::mt19937 e(100 + kind); std::uniform_real_distribution<float> u(-1.0f, 1.0f); float lp = 0, hp = 0;
    const float a[3] = {0.5f, 0.15f, 0.03f}, tau[3] = {25.0f, 60.0f, 200.0f};
    for (int i = 0; i < 4000; ++i) { const float x = u(e); lp += a[kind] * (x - lp); const float y = kind == 0 ? x - hp : lp; if (kind == 0) hp += 0.3f * (x - hp); d[i] = y * std::exp(-(float)i / tau[kind]); }
    float pk = 0; for (float f : d) pk = std::max(pk, std::fabs(f)); for (float& f : d) f *= 0.5f / pk; return d;
}
static double insideOutsideDb(int kind) {
    const std::vector<float> h = kindOfHit(kind); double sum = 0; const int seeds = 12;
    double outside = 0; { for (float x : h) outside += 2.0 * x * x; }
    for (int k = 1; k <= seeds; ++k) {
        CabinFilter f; f.configure(true); f.setInside(1.0f);
        std::vector<float> w(2 * kSampleRate, 0.0f); f.process(w.data(), kSampleRate);
        std::vector<float> d(2 * 22050, 0.0f); for (size_t i = 0; i < h.size(); ++i) d[2 * i] = d[2 * i + 1] = h[i];
        f.processDirect(d.data(), 22050, 0x2545F491u * k + 3);
        double e = 0; for (float x : d) e += (double)x * x; sum += e;
    }
    return 10.0 * std::log10((sum / seeds) / outside);
}
TEST(levels_a_hit_inside_the_cabin_is_about_as_loud_as_outside_whatever_its_pitch) {
    // this is what keeps one fixed set of levels right: a bright crack, a mid crack and a dull thud all come out within a few dB of the open-air level
    double lo = 1e9, hi = -1e9;
    for (int kind = 0; kind < 3; ++kind) { const double db = insideOutsideDb(kind); lo = std::min(lo, db); hi = std::max(hi, db); CHECK(db > -3.5 && db < 4.5); }
    CHECK(hi - lo < 6.0);                                                                // the low end is favoured a little (it comes through the floor), not by a lot
}
TEST(each_hit_gets_a_lane_of_its_own_while_the_others_are_still_ringing) {
    CabinFilter f; f.configure(true);
    bool seen[CabinFilter::kLanes] = {}; for (int i = 0; i < CabinFilter::kLanes; ++i) { const int l = f.pickLane(); CHECK(l >= 0 && l < CabinFilter::kLanes && !seen[l]); seen[l] = true; }
    CHECK(f.nextSeed() != 0 && f.nextSeed() != f.nextSeed());
}
TEST(the_stone_ring_and_the_reflections_stay_finite_and_bounded) {
    CabinFilter f; f.configure(true); f.setInside(1.0f);
    std::vector<float> d(2 * 4096, 0.0f); for (int k = 0; k < 40; ++k) { for (int i = 0; i < 4096; ++i) d[i] = (k % 7 == 0 && i < 300) ? 1.0f : 0.0f; f.process(d.data(), 2048); f.processDirect(d.data(), 2048);
        for (float x : d) { CHECK(std::isfinite(x)); CHECK(std::fabs(x) < 40.0f); } }
}

// ---------------------------------------------------------------------------------------------------- the controller
struct Sink : IAudioSink {
    float inside = -1; int calls = 0;
    void setWheelLoop(int, int, float, float, float) override {}
    void setSlideLoop(int, int, float, float, float) override {}
    void setSquealLoop(int, int, float, float, float) override {}
    void setRumble(float, float) override {}
    void trigger(SoundEvent, int, float, float, float) override {}
    void silence() override {}
    void setInside(float a) override { inside = a; ++calls; }
};
struct Reader : ISurfaceMemory {
    bool readMaterials(int out[4]) override { for (int i = 0; i < 4; ++i) out[i] = 1; return true; }
    bool configured() const override { return true; }
    std::string statusText() const override { return "fake"; }
};
static TelemetryFrame frame(double t, double groundMs, float rpm, float thr = 0.5f) {
    TelemetryFrame f; f.time = t; f.speed = (float)(groundMs * 3.6 * 1.609); f.throttle = thr; f.velSurge = (float)groundMs; f.rpm = rpm;
    for (auto& w : f.wheels) w.strutForce = -3500.f;
    return f;
}
static void run(AudioController& c, double seconds, double ms, float rpm, double& t) { for (int i = 0, n = (int)(seconds * 60); i < n; ++i) { t += 1.0 / 60; c.onFrame(frame(t, ms, rpm)); } }

TEST(the_camera_view_drives_the_inside_amount) {
    Sink sink; Settings st; AudioController c(st, sink, 5); Reader r; c.setSurfaceMemory(&r); double t = 0;
    c.setCameraType(5); run(c, 3.0, 25.0, 5000.f, t);
    CHECK(sink.inside > 0.99f);
    c.setCameraType(1); run(c, 3.0, 25.0, 5000.f, t);
    CHECK(sink.inside < 0.01f);                                                       // outside once the crossfade has finished
    c.setCameraType(-1); run(c, 3.0, 25.0, 5000.f, t);                              // not known: inside
    CHECK(sink.inside > 0.99f);
}
TEST(a_different_range_of_camera_types_can_count_as_inside) {
    Sink sink; Settings st; st.cabinTypeLo = 8; st.cabinTypeHi = 9; AudioController c(st, sink, 5); Reader r; c.setSurfaceMemory(&r); double t = 0;
    c.setCameraType(5); run(c, 3.0, 25.0, 5000.f, t); CHECK(sink.inside < 0.01f);
    c.setCameraType(8); run(c, 3.0, 25.0, 5000.f, t); CHECK(sink.inside > 0.99f);
}
TEST(the_settings_file_sets_the_range_and_ignores_the_old_cabin_keys) {
    Settings s;
    applySetting(s, "CabinCameraMin", "2"); applySetting(s, "CabinCameraMax", "7");
    CHECK(s.cabinTypeLo == 2 && s.cabinTypeHi == 7);
    applySetting(s, "CabinAmbience", "1.5"); applySetting(s, "CabinEffect", "0"); applySetting(s, "CabinLowpassHz", "100");        // old keys: nothing breaks, nothing changes
    CHECK(s.cabinTypeLo == 2 && s.cabinTypeHi == 7);
}
TEST(the_rpm_is_read_from_the_packet_with_its_scale) {
    PacketLayout L; L.rpm = 136; L.rpmScale = 2.0f;
    std::vector<uint8_t> pk(L.NeededLength(), 0);
    const float v = 3000.0f; std::memcpy(pk.data() + 136, &v, 4);
    TelemetryFrame f; CHECK(parsePacket(pk.data(), pk.size(), 1.0, f, L)); CHECK(std::fabs(f.rpm - 6000.0f) < 1e-3f);
    L.rpm = -1; TelemetryFrame g; CHECK(parsePacket(pk.data(), pk.size(), 1.0, g, L)); CHECK(g.rpm == 0.0f);
}
// ---------------------------------------------------------------------------------------------------- stones and impacts hit the structure
// A stone on the underside: a few milliseconds of bright, sharp click.
static std::vector<float> stoneClick() {
    std::vector<float> d(2000, 0.0f); std::mt19937 e(5); std::uniform_real_distribution<float> u(-1.0f, 1.0f); float hp = 0;
    for (size_t i = 0; i < 200; ++i) { const float x = u(e); const float y = x - hp; hp += 0.35f * y; d[i] = y * std::exp(-(float)i / 40.0f); }   // roughly 1.5 kHz and up
    return d;
}
static float clickPeak(float inside, bool throughMixer) {
    SoundBank bank; bank.add("debris_stone", stoneClick());
    Mixer m; Settings s; m.master = 1.0f; m.total = 1.0f;
    m.cabin.configure(true); m.cabin.setInside(inside);
    float buf[1024], pk = 0; const std::vector<float> c = stoneClick();            // the mixer keeps pointing at it while it plays
    for (int b = 0; b < 100; ++b) m.read(buf, 512);                                 // let the view settle
    if (throughMixer) { MixerSink sink(m, bank, s); sink.trigger(SoundEvent::StoneHit, 0, 0.8f, 0.8f, 1.0f); }
    else m.playOneShot(&c, 0.8f, 0.8f, 1.0f);
    for (int b = 0; b < 20; ++b) { m.read(buf, 512); for (float f : buf) pk = std::max(pk, std::fabs(f)); }
    return pk;
}
TEST(a_stone_on_the_underside_stays_loud_inside_the_cabin) {
    const float outside = clickPeak(0.0f, true), inside = clickPeak(1.0f, true);
    CHECK(outside > 0.1f);
    CHECK(inside > 0.45f * outside);                                                  // before, the 1.2 kHz low-pass left about 3 % of a click like this (peak 0.015 against 0.715)
    CHECK(inside > 0.15f);
}
TEST(tyre_noise_is_still_muffled_inside_the_cabin) {
    // a bright steady noise as a loop: the full cabin still takes the top off it
    auto rms = [](float inside) {
        SoundBank bank; std::vector<float> nz(44100); std::mt19937 e(9); std::uniform_real_distribution<float> u(-1.0f, 1.0f);
        float hp = 0; for (float& x : nz) { const float v = u(e); const float y = v - hp; hp += 0.2f * y; x = y; }
        bank.add("gravel_loop", nz);
        Mixer m; m.master = 1.0f; m.total = 1.0f;
        m.cabin.configure(true); m.cabin.setInside(inside);
        LoopVoice* v = m.addVoice(bank.get("gravel_loop")); v->tgtL = 0.5f; v->tgtR = 0.5f;
        float buf[1024], acc = 0; int n = 0;
        for (int b = 0; b < 100; ++b) { m.read(buf, 512); if (b > 60) for (float f : buf) { acc += f * f; ++n; } }
        return std::sqrt(acc / n);
    };
    CHECK(rms(1.0f) < 0.5f * rms(0.0f));
}
TEST(outside_the_car_the_one_shots_are_left_alone_and_the_cabin_off_changes_nothing) {
    const float a = clickPeak(0.0f, false);
    SoundBank bank; Mixer m; m.master = 1.0f; m.total = 1.0f;                       // cabin never configured: off
    float buf[1024], pk = 0; const std::vector<float> c = stoneClick(); m.playOneShot(&c, 0.8f, 0.8f, 1.0f);
    for (int b = 0; b < 20; ++b) { m.read(buf, 512); for (float f : buf) pk = std::max(pk, std::fabs(f)); }
    CHECK(std::fabs(a - pk) < 0.02f);
}
TEST(the_direct_path_never_makes_nan_or_blows_up) {
    Mixer m; m.master = 1.0f; m.total = 1.0f;
    m.cabin.configure(true); m.cabin.setInside(1.0f);
    const std::vector<float> loud(4000, 1.0f); float buf[1024];
    for (int k = 0; k < 40; ++k) m.playOneShot(&loud, 3.0f, 3.0f, 1.0f);
    for (int b = 0; b < 40; ++b) { m.read(buf, 512); for (float f : buf) { CHECK(std::isfinite(f)); CHECK(std::fabs(f) <= 1.0f); } }
}

TEST(a_nan_or_infinite_gain_or_pitch_never_reaches_the_mixer_and_good_sounds_still_play) {
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    Mixer m; m.cabin.configure(true); m.cabin.setInside(1.0f);
    const std::vector<float> click(2000, 0.5f); float buf[1024];
    m.playOneShot(&click, nan, 1.0f, 1.0f); m.playOneShot(&click, 1.0f, inf, 1.0f); m.playOneShot(&click, 1.0f, 1.0f, nan); m.playOneShot(&click, 1.0f, 1.0f, -inf);
    CHECK(m.activeShots() == 0);                                                          // all four refused
    for (int b = 0; b < 8; ++b) { m.read(buf, 512); for (float f : buf) CHECK(std::isfinite(f) && std::fabs(f) <= 1.0f); }
    m.master = nan; m.total = nan;                                                        // even a bad master gain is not a click
    m.playOneShot(&click, 1.0f, 1.0f, 1.0f);
    for (int b = 0; b < 4; ++b) { m.read(buf, 512); for (float f : buf) CHECK(std::isfinite(f) && std::fabs(f) <= 1.0f); }
    m.master = 0.8f; m.total = 1.0f;
    m.playOneShot(&click, 1.0f, 1.0f, 1.0f);
    double e = 0; for (int b = 0; b < 4; ++b) { m.read(buf, 512); for (float f : buf) { CHECK(std::isfinite(f)); e += (double)f * f; } }
    CHECK(e > 1e-3);                                                                      // the filters were not poisoned: a good sound still comes out
}

// --- where a stone lands changes how it sounds ---------------------------------------------------------------------------------------------------
// The spectral centroid (Hz) of the first 25 ms of a hit's mono sum, found with a log-spaced DFT: where the energy sits, which is what a listener hears as dull or bright.
static double centroidHz(const cabin::Spot& spot, uint32_t seed, double* lowShare = nullptr) {
    CabinFilter f; f.configure(true); f.setInside(1.0f);
    std::vector<float> w(2 * kSampleRate, 0.0f); f.process(w.data(), kSampleRate);
    const std::vector<float> b = burst(); const int n = kSampleRate / 2; std::vector<float> d(2 * (size_t)n, 0.0f);
    for (size_t i = 0; i < b.size(); ++i) d[2 * i] = d[2 * i + 1] = 0.8f * b[i];
    f.processDirect(d.data(), n, seed, spot);
    const int len = (int)(0.025 * kSampleRate); double num = 0, den = 0, low = 0;
    for (int k = 0; k < 64; ++k) {
        const double hz = 80.0 * std::pow(12000.0 / 80.0, k / 63.0), w0 = 2.0 * 3.14159265358979 * hz / kSampleRate; double re = 0, im = 0;
        for (int i = 0; i < len; ++i) { const double m = 0.5 * (d[2 * i] + d[2 * i + 1]); re += m * std::cos(w0 * i); im -= m * std::sin(w0 * i); }
        const double e = re * re + im * im; num += e * hz; den += e; if (hz < 500.0) low += e;
    }
    if (lowShare) *lowShare = den > 0 ? low / den : 0.0;
    return den > 0 ? num / den : 0.0;
}
static double centroidAvg(cabin::Place pl, float distance, double* lowShare = nullptr) {
    double a = 0, lo = 0; const int N = 12;
    for (int k = 1; k <= N; ++k) { double ls = 0; a += centroidHz({pl, distance}, 0x2345u * k + 7, &ls); lo += ls; }
    if (lowShare) *lowShare = lo / N;
    return a / N;
}
TEST(a_stone_sounds_different_depending_on_where_on_the_car_it_lands) {
    const double arch = centroidAvg(cabin::Place::Arch, 0.2f), floor = centroidAvg(cabin::Place::Floor, 0.4f), sill = centroidAvg(cabin::Place::Sill, 0.4f),
                 rear = centroidAvg(cabin::Place::Rear, 0.8f), glass = centroidAvg(cabin::Place::Glass, 0.4f), any = centroidAvg(cabin::Place::Any, 0.3f);
    std::printf("  centroid Hz: floor %.0f rear %.0f sill %.0f any %.0f arch %.0f glass %.0f\n", floor, rear, sill, any, arch, glass);
    CHECK(floor < 0.75 * arch);                                                          // the floor is a thud, the arch a tick
    CHECK(rear < 0.75 * arch);                                                           // the boot, far away and boxy, is duller than the arch beside you
    CHECK(glass > 1.15 * arch);                                                          // glass is the sharpest
    CHECK(sill > floor && sill < glass);
    double lowFloor = 0, lowArch = 0; centroidAvg(cabin::Place::Floor, 0.4f, &lowFloor); centroidAvg(cabin::Place::Arch, 0.2f, &lowArch);
    CHECK(lowFloor > 1.3 * lowArch);                                                     // the floor carries more of its energy in the low end
}
TEST(the_same_place_still_varies_from_hit_to_hit_and_far_is_duller_than_near) {
    double lo = 1e9, hi = 0; for (uint32_t k = 1; k <= 16; ++k) { const double c = centroidHz({cabin::Place::Arch, 0.2f}, 0x777u * k + 3); lo = std::min(lo, c); hi = std::max(hi, c); }
    CHECK(hi > 1.08 * lo);                                                               // no two arch hits are the same
    CHECK(centroidAvg(cabin::Place::Arch, 0.95f) < centroidAvg(cabin::Place::Arch, 0.0f));   // the farther it is, the more of the top is gone
}
TEST(an_unknown_place_is_tuned_exactly_as_before) {
    std::vector<float> a(2000, 0.0f), b(2000, 0.0f); for (int i = 0; i < 300; ++i) a[i] = b[i] = std::sin(0.37f * i) * std::exp(-i / 50.0f);
    CabinFilter f1, f2; f1.configure(true); f2.configure(true);
    f1.processDirect(a.data(), 1000, 0xABCDEu); f2.processDirect(b.data(), 1000, 0xABCDEu, cabin::Spot());
    for (int i = 0; i < 2000; ++i) CHECK(a[i] == b[i]);
}
TEST(stones_land_on_the_side_of_their_tyre_and_the_rear_tyres_hit_the_back_more) {
    int cnt[4][5] = {}; double panSum[4] = {}; const int N = 4000; std::mt19937 e(5); std::uniform_real_distribution<double> u(0.0, 1.0);
    for (int w = 0; w < 4; ++w) for (int k = 0; k < N; ++k) {
        const cabin::StonePick p = cabin::PickStoneSpot(w, u(e), u(e), u(e));
        CHECK(p.pan >= -1.0f && p.pan <= 1.0f); CHECK(p.spot.distance >= 0.0f && p.spot.distance <= 1.0f); CHECK(p.gain > 0.3f && p.gain <= 1.0f);
        CHECK(p.spot.place != cabin::Place::Any);
        CHECK((p.pan > 0.0f) == (p.itdMs < 0.0f) || std::fabs(p.pan) < 1e-6f);        // a sound on the right reaches the left ear later
        ++cnt[w][(int)p.spot.place - 1]; panSum[w] += p.pan;
    }
    CHECK(panSum[0] < -0.2 * N && panSum[2] < -0.1 * N);                                   // left tyres: heard on the left
    CHECK(panSum[1] > 0.2 * N && panSum[3] > 0.1 * N);
    for (int pl = 0; pl < 5; ++pl) CHECK(cnt[0][pl] > 50);                                  // every kind of place does happen
    CHECK(cnt[2][3] > 1.5 * cnt[0][3]);                                                     // rear tyres hit the boot and bumper much more often
    CHECK(cnt[0][4] > cnt[2][4]);                                                           // front tyres flick stones at the glass more often
}
TEST(a_hit_on_one_side_reaches_that_ear_first) {
    Mixer m; m.cabin.configure(true); m.cabin.setInside(0.0f);
    const std::vector<float> click = [] { std::vector<float> d(600, 0.0f); for (int i = 0; i < 40; ++i) d[i] = 1.0f - i / 40.0f; return d; }();
    auto firstAbove = [&](float itdMs) {
        Mixer mm; mm.cabin.configure(false); mm.playOneShot(&click, 1.0f, 1.0f, 1.0f, cabin::Spot(), itdMs);
        float buf[2 * 256]; mm.master = 0.2f; mm.read(buf, 256); int l = -1, r = -1;
        for (int i = 0; i < 256; ++i) { if (l < 0 && std::fabs(buf[2 * i]) > 0.02f) l = i; if (r < 0 && std::fabs(buf[2 * i + 1]) > 0.02f) r = i; }
        return std::make_pair(l, r);
    };
    const auto left = firstAbove(+0.55f), right = firstAbove(-0.55f), centre = firstAbove(0.0f);
    CHECK(left.first >= 0 && left.second - left.first >= 20 && left.second - left.first <= 28);   // positive: the right ear is about 0.55 ms (24 frames) late
    CHECK(right.second >= 0 && right.first - right.second >= 20 && right.first - right.second <= 28);
    CHECK(centre.first == centre.second);
}

// ---------------------------------------------------------------------------------------------------- water splashes come through the air
// A splash is water on the arches and floor, not a hit on the structure: in the cabin it is muffled like the tyre noise instead of ringing like a stone.
static std::vector<float> renderShot(bool airborne, float inside) {
    Mixer m; m.master = 1.0f; m.total = 1.0f; m.cabin.configure(true); m.cabin.setInside(inside);
    float buf[1024]; for (int b = 0; b < 100; ++b) m.read(buf, 512);               // let the view settle
    const std::vector<float> c = stoneClick();
    m.playOneShot(&c, 0.8f, 0.8f, 1.0f, cabin::Spot(), 0.0f, nullptr, airborne);
    std::vector<float> out; for (int b = 0; b < 20; ++b) { m.read(buf, 512); out.insert(out.end(), buf, buf + 1024); }
    return out;
}
static double brightShare(const std::vector<float>& d) {                           // energy of the sample-to-sample change over the energy: high = bright
    double e = 0, de = 0; for (size_t i = 2; i < d.size(); ++i) { e += (double)d[i] * d[i]; const double x = (double)d[i] - d[i - 2]; de += x * x; }
    return e > 1e-12 ? de / e : 0.0;
}
TEST(an_airborne_shot_is_muffled_in_the_cabin_more_than_a_structure_hit) {
    const std::vector<float> air = renderShot(true, 1.0f), hit = renderShot(false, 1.0f);
    CHECK(brightShare(air) < 0.6 * brightShare(hit));
    double e = 0; for (float f : air) e += (double)f * f; CHECK(e > 1e-6);          // still heard
}
TEST(outside_the_car_an_airborne_shot_and_a_structure_hit_sound_the_same) {
    const std::vector<float> a = renderShot(true, 0.0f), b = renderShot(false, 0.0f);
    CHECK(a.size() == b.size()); double d = 0, e = 0; for (size_t i = 0; i < a.size(); ++i) { d += std::fabs((double)a[i] - b[i]); e += std::fabs((double)b[i]); }
    CHECK(e > 0.0 && d < 0.02 * e);
}
TEST(an_airborne_shot_finishes_and_is_removed_and_never_makes_nan) {
    Mixer m; m.master = 1.0f; m.total = 1.0f; m.cabin.configure(true); m.cabin.setInside(1.0f);
    const std::vector<float> loud(4000, 1.0f); float buf[1024];
    for (int k = 0; k < 40; ++k) m.playOneShot(&loud, 3.0f, 3.0f, 1.0f, cabin::Spot(), 0.0f, nullptr, true);
    for (int b = 0; b < 60; ++b) { m.read(buf, 512); for (float f : buf) { CHECK(std::isfinite(f)); CHECK(std::fabs(f) <= 1.0f); } }
    CHECK(m.activeShots() == 0);
}
TEST(airborne_and_structure_shots_can_play_together) {
    Mixer m; m.master = 1.0f; m.total = 1.0f; m.cabin.configure(true); m.cabin.setInside(1.0f);
    const std::vector<float> c = stoneClick(); float buf[1024], pk = 0;
    m.playOneShot(&c, 0.8f, 0.8f, 1.0f, cabin::Spot(), 0.0f, nullptr, true); m.playOneShot(&c, 0.8f, 0.8f, 1.0f);
    CHECK(m.activeShots() == 2);
    for (int b = 0; b < 20; ++b) { m.read(buf, 512); for (float f : buf) pk = std::max(pk, std::fabs(f)); }
    CHECK(pk > 0.1f); CHECK(m.activeShots() == 0);
}

int main() { return mini::RunAll(); }
