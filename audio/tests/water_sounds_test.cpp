// Tests for the water sounds made in code (water_sounds.hpp). Self-contained; build and run from this folder:
//   g++ -std=c++17 -O1 -I../.. water_sounds_test.cpp -o water_sounds_test && ./water_sounds_test
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>
#include "core.hpp"
#include "audio.hpp"
#include "water_sounds.hpp"
#include "tests/mini_test.hpp"

using namespace ffx;

static bool allFinite(const std::vector<float>& d) { for (float x : d) if (!std::isfinite(x)) return false; return true; }
static float peakOf(const std::vector<float>& d) { float p = 0; for (float x : d) p = std::max(p, std::fabs(x)); return p; }
static double rmsOf(const std::vector<float>& d, size_t a, size_t b) { double s = 0; for (size_t i = a; i < b && i < d.size(); ++i) s += (double)d[i] * d[i]; return b > a ? std::sqrt(s / (double)(b - a)) : 0.0; }

TEST(splash_is_finite_bounded_and_about_a_second) {
    for (int v = 0; v < 4; ++v) {
        const std::vector<float> d = wsnd::makeSplash(v);
        CHECK(d.size() == (size_t)kSampleRate);
        CHECK(allFinite(d));
        CHECK(peakOf(d) <= (float)kSplashPeak + 1e-3f);                  // a splash is set by its energy, not its peak: a long noisy burst
        CHECK(rmsOf(d, 0, d.size()) <= kSplashRms + 1e-3);
        CHECK(rmsOf(d, 0, d.size()) > 0.5 * kSplashRms);                // ... but it is not silent either
    }
}

TEST(splash_hits_hard_then_dies_away) {
    const std::vector<float> d = wsnd::makeSplash(0);
    const size_t ms = kSampleRate / 1000;
    const double early = rmsOf(d, 5 * ms, 105 * ms), late = rmsOf(d, 700 * ms, 1000 * ms);
    CHECK(early > 0.05);
    CHECK(late < 0.25 * early);
    CHECK(std::fabs(d[0]) < 0.05f);                                  // starts from silence: no click
    CHECK(std::fabs(d.back()) < 0.05f);
}

TEST(variants_differ_and_the_same_variant_repeats) {
    const std::vector<float> a = wsnd::makeSplash(0), b = wsnd::makeSplash(1), a2 = wsnd::makeSplash(0);
    CHECK(a == a2);
    int diff = 0; for (size_t i = 0; i < a.size(); ++i) if (std::fabs(a[i] - b[i]) > 1e-4f) ++diff;
    CHECK(diff > (int)a.size() / 2);
    CHECK(wsnd::makeWaterHit(0) != wsnd::makeWaterHit(1));
}

TEST(water_hit_is_short_and_bounded) {
    for (int v = 0; v < 4; ++v) {
        const std::vector<float> d = wsnd::makeWaterHit(v);
        CHECK(d.size() == (size_t)(0.2 * kSampleRate));
        CHECK(allFinite(d) && std::fabs(peakOf(d) - 0.6f) < 1e-3f);
        CHECK(rmsOf(d, d.size() * 3 / 4, d.size()) < 0.2 * rmsOf(d, 0, d.size() / 4));
    }
}

TEST(water_loop_is_steady_loud_enough_and_joins_up) {
    const std::vector<float> d = wsnd::makeWaterLoop();
    CHECK(allFinite(d) && d.size() > (size_t)kSampleRate);
    CHECK(peakOf(d) <= 0.95f + 1e-4f);
    const double r = rmsOf(d, 0, d.size());
    CHECK(r > 0.05 && r < 0.4);
    const size_t q = d.size() / 4;                                   // no quarter of the loop is much quieter than another: no gaps
    for (int k = 0; k < 4; ++k) CHECK(rmsOf(d, k * q, (k + 1) * q) > 0.4 * r);
    // the join: the step from the last frame to the first is no bigger than the step between two ordinary neighbours
    double maxStep = 0; for (size_t i = 1; i < d.size(); ++i) maxStep = std::max(maxStep, (double)std::fabs(d[i] - d[i - 1]));
    CHECK(std::fabs(d[0] - d.back()) <= maxStep + 1e-6);
}

TEST(fallbacks_fill_only_what_is_missing) {
    SoundBank empty;
    CHECK(wsnd::addWaterFallbacks(empty) == 3);
    CHECK(empty.get("water_splash") && empty.get("water_splash")->size() == 3);
    CHECK(empty.get("water_loop") && empty.get("water_loop")->size() == 1);
    CHECK(empty.get("water_hit") && empty.get("water_hit")->size() == 4);
    CHECK(wsnd::addWaterFallbacks(empty) == 0);                      // a second call changes nothing
    CHECK(empty.get("water_splash")->size() == 3);

    SoundBank own;
    own.add("water_loop", std::vector<float>(1000, 0.1f));
    own.add("debris_splash", std::vector<float>(1000, 0.1f));
    CHECK(wsnd::addWaterFallbacks(own) == 1);                        // only the hit was missing
    CHECK(own.get("water_loop")->size() == 1 && own.get("water_hit"));
    CHECK(!own.get("water_splash"));                                 // debris_splash counts as the splash

    SoundBank surface;
    surface.add("water_surface_loop", std::vector<float>(1000, 0.1f));
    surface.add("water_surface_hit", std::vector<float>(1000, 0.1f));
    CHECK(wsnd::addWaterFallbacks(surface) == 1);
    CHECK(!surface.get("water_loop") && !surface.get("water_hit"));
}

TEST(splash_is_made_from_rbrs_own_water_sound_when_the_bank_has_it) {
    SoundBank bank;
    std::vector<float> rbr((size_t)(2.0 * kSampleRate));
    wsnd::Noise n(5);
    for (float& x : rbr) x = 0.05f * n.next();                         // RBR's recording: quiet noise
    bank.add("water_loop", rbr);
    bool fromRbr = false;
    CHECK(wsnd::addWaterFallbacks(bank, &fromRbr) == 2);               // the splash and the stone sound; the loop is RBR's own
    CHECK(fromRbr);
    CHECK(bank.get("water_splash") && bank.get("water_splash")->size() == 3);
    CHECK(bank.get("water_loop")->size() == 1);                        // untouched
    for (const std::vector<float>& d : *bank.get("water_splash")) {
        CHECK(allFinite(d) && peakOf(d) <= (float)kSplashPeak + 1e-3f);
        CHECK(rmsOf(d, 0, d.size()) <= kSplashRms + 1e-3 && rmsOf(d, 0, d.size()) > 0.5 * kSplashRms);
        const size_t ms = kSampleRate / 1000;
        CHECK(rmsOf(d, 10 * ms, 110 * ms) > 3.0 * rmsOf(d, 700 * ms, 950 * ms));   // hits hard, fades
        CHECK(std::fabs(d[0]) < 0.05f);
    }
    CHECK((*bank.get("water_splash"))[0] != (*bank.get("water_splash"))[1]);         // different slices
    SoundBank plain;
    bool fromRbr2 = true;
    wsnd::addWaterFallbacks(plain, &fromRbr2);
    CHECK(!fromRbr2);                                                  // no RBR water sound: made from noise
    CHECK((*plain.get("water_splash"))[0] != (*bank.get("water_splash"))[0]);
}

TEST(a_silent_or_tiny_recording_does_not_break_the_splash) {
    SoundBank silent;
    silent.add("water_loop", std::vector<float>(100000, 0.0f));
    wsnd::addWaterFallbacks(silent);
    for (const std::vector<float>& d : *silent.get("water_splash")) CHECK(allFinite(d) && peakOf(d) > 0.1f);   // the thump alone
    SoundBank tiny;
    tiny.add("water_loop", std::vector<float>(10, 0.3f));
    bool fromRbr = true;
    wsnd::addWaterFallbacks(tiny, &fromRbr);
    CHECK(!fromRbr && tiny.get("water_splash") && tiny.get("water_splash")->size() == 3);
}

TEST(water_surface_material_finds_the_water_sounds) {
    SoundBank bank;
    CHECK(wsnd::addWaterFallbacks(bank) == 3);
    bank.add("gravel_loop", std::vector<float>(1000, 0.1f));
    Settings s;
    MaterialTable table;
    SoundSetMap map(bank, table, s);
    const int set = map.forMaterial(157);
    CHECK(set >= 0);
    CHECK(map.info(set).loop == "water_loop");                       // not the gravel loop the class would have given it
    CHECK(map.info(set).hit == "water_hit");
    CHECK(map.forMaterial(41) != set);                               // gravel keeps its own
}

TEST(splash_event_plays_the_splash_sound) {
    SoundBank bank;
    wsnd::addWaterFallbacks(bank);
    Settings s;
    MaterialTable table;
    SoundSetMap map(bank, table, s);
    Mixer mixer;
    MixerSink sink(mixer, bank, s, &map);
    CHECK(mixer.activeShots() == 0);
    sink.trigger(SoundEvent::Splash, 0, 0.5f, 0.5f, 1.0f);
    CHECK(mixer.activeShots() == 1);
    SoundBank none;                                                  // no splash anywhere: nothing plays, nothing breaks
    SoundSetMap map2(none, table, s);
    Mixer mixer2;
    MixerSink sink2(mixer2, none, s, &map2);
    sink2.trigger(SoundEvent::Splash, 0, 0.5f, 0.5f, 1.0f);
    CHECK(mixer2.activeShots() == 0);
}

// ---------------------------------------------------------------- the splash stands out, and tyres in water roll with the water sound
static SoundBank bankWithRbrWater() {
    SoundBank b; std::vector<float> loop(44100 * 3);
    unsigned x = 7; for (size_t i = 0; i < loop.size(); ++i) { x = x * 1664525u + 1013904223u; loop[i] = 0.3f * ((float)((x >> 8) & 0xFFFF) / 32767.5f - 1.0f); }
    b.add("water_loop", loop); wsnd::addWaterFallbacks(b); return b;
}
static float playPeak(Mixer& m, int blocks) { float buf[1024], pk = 0; for (int b = 0; b < blocks; ++b) { m.read(buf, 512); for (float f : buf) pk = std::max(pk, std::fabs(f)); } return pk; }

TEST(a_splash_is_audible_but_not_loud_in_the_cockpit_view_even_for_a_wet_ford) {
    const SoundBank bank = bankWithRbrWater(); Mixer m; Settings s;
    m.master = s.masterVolume; m.total = s.totalGain;
    m.cabin.configure(true); m.cabin.setInside(1.0f);
    MixerSink sink(m, bank, s);
    const float k = 0.55f, g = 1.0f * (0.30f + 0.70f * k);                       // what DynamicAudio::splash sends (kSplashGain = 1.0)
    sink.trigger(SoundEvent::Splash, 0, g * 0.8f, g * 0.8f, 1.15f - 0.30f * k);
    const float pk = playPeak(m, 80);
    CHECK(pk > 0.08f);                                                            // heard over the engine and the road
    CHECK(pk < 0.5f);                                                             // but no louder than a hard stone: it used to be about 11 dB hotter and clipped
}

TEST(tyres_in_the_water_play_the_water_loop_and_silence_stops_it) {
    const SoundBank bank = bankWithRbrWater(); Mixer m; Settings s; m.master = s.masterVolume; m.total = s.totalGain;
    MixerSink sink(m, bank, s);
    playPeak(m, 4);
    CHECK(playPeak(m, 20) < 0.001f);                                              // nothing in the water, nothing heard
    for (int w = 0; w < 4; ++w) sink.setWading(w, 0.4f, 0.4f, 1.0f);
    CHECK(playPeak(m, 40) > 0.05f);                                               // a tyre in the water rolls with the water sound
    sink.silence();
    playPeak(m, 140);   // the release is 110 ms: it takes a good second to be inaudible
    CHECK(playPeak(m, 20) < 0.001f);
}

TEST(wading_needs_a_water_loop_in_the_bank_and_bad_wheels_are_ignored) {
    SoundBank bank; Mixer m; Settings s; MixerSink sink(m, bank, s);              // no water_loop at all
    sink.setWading(0, 0.5f, 0.5f, 1.0f); sink.setWading(-1, 1.f, 1.f, 1.f); sink.setWading(9, 1.f, 1.f, 1.f);
    CHECK(playPeak(m, 20) < 0.001f);
}

TEST(a_splash_file_in_the_sounds_folder_is_brought_to_the_same_loudness_as_the_made_ones) {
    std::vector<float> d(kSampleRate, 0.0f); for (size_t i = 0; i < d.size(); ++i) d[i] = ((i * 7919u) % 200 / 100.0f - 1.0f) * std::exp(-(float)i / 8000.0f);   // a long noisy burst
    CHECK(isSplashKey("water_splash") && isSplashKey("debris_splash") && !isSplashKey("debris_stone") && !isSplashKey("water_loop"));
    normalizeLoudness(d, kSplashRms, kSplashPeak);
    CHECK(rmsOf(d, 0, d.size()) <= kSplashRms + 1e-3 && peakOf(d) <= (float)kSplashPeak + 1e-3f);
}

int main() { return mini::RunAll(); }
