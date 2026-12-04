// Tests for the telemetry-driven stone spray. Self-contained; build and run from this folder:
//   g++ -std=c++17 -O1 -I../.. stones_test.cpp -o stones_test && ./stones_test
#include <cstdio>
#include <functional>
#include <random>
#include <set>
#include <filesystem>
#include <fstream>
#include "core.hpp"
#include "audio.hpp"
#include "tests/mini_test.hpp"

using namespace ffx;

struct FakeSink : IAudioSink {
    int stones = 0, leftStones = 0, rightStones = 0;
    float lastStoneGain = 0, maxStoneGain = 0;
    void setWheelLoop(int, int, float, float, float) override {}
    void setSlideLoop(int, int, float, float, float) override {}
    void setSquealLoop(int, int, float, float, float) override {}
    void setRumble(float, float) override {}
    void trigger(SoundEvent k, int, float gl, float gr, float) override {
        if (k == SoundEvent::StoneHit) { ++stones; if (gl > gr) ++leftStones; else if (gr > gl) ++rightStones; lastStoneGain = gl + gr; maxStoneGain = std::max(maxStoneGain, gl + gr); }
    }
    void silence() override {}
};

// Same frame shape the real game gives: the velocity vector is the ground speed in m/s, the Speed field is the driven-wheel speedometer.
static TelemetryFrame gframe(double t, double groundMs, double drivenMs, float strut, float throttle) {
    TelemetryFrame f; f.time = t; f.speed = (float)(drivenMs * 3.6 * 1.609); f.throttle = throttle; f.velSurge = (float)groundMs;
    for (auto& w : f.wheels) w.strutForce = strut;
    return f;
}

// The settings ForceFX gives the audio: the game surface is trusted even when the suspension is busy on a road it calls tarmac.
static Settings ff() { return Settings(); }

// The game's own material id under each tyre (LF, RF, LB, RB), as the plugin's surface reader would report it.
struct FakeSurface : ISurfaceMemory {
    int ids[4] = {37, 37, 37, 37};
    bool readMaterials(int out[4]) override { for (int i = 0; i < 4; ++i) out[i] = ids[i]; return true; }
    bool configured() const override { return true; }
    std::string statusText() const override { return "fake"; }
};

// Drives for `seconds` at a steady speed. rough = 0 is a smooth strut force (tarmac); rough > 0 adds noise (loose ground).
// mem = null: no game surface, the controller has only the telemetry to go on.
static int run(double groundMs, double drivenMs, float throttle, float rough, double seconds, Settings st = Settings(), uint32_t seed = 1,
               ISurfaceMemory* mem = nullptr, FakeSink* out = nullptr) {
    FakeSink own; FakeSink& sink = out ? *out : own; AudioController c(st, sink, seed); if (mem) c.setSurfaceMemory(mem); double t = 0;
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1);
    for (int i = 0, N = (int)(seconds * 60); i < N; ++i) { t += 1.0 / 60; c.onFrame(gframe(t, groundMs, drivenMs, -3500.f * (1.f + rough * n(g)), throttle)); }
    return sink.stones;
}

TEST(loose_ground_throws_stones_at_low_speed_too) {
    // 14 km/h on rough ground: the old fixed 25 km/h cut-off made this silent
    CHECK(run(4.0, 4.0, 0.5f, 0.5f, 15.0) > 0);
}
TEST(clean_smooth_tarmac_throws_no_stones_at_any_speed) {
    CHECK(run(30.0, 30.0, 0.5f, 0.0f, 15.0) == 0);
    CHECK(run(8.0, 8.0, 0.5f, 0.0f, 15.0) == 0);
}
TEST(stone_rate_grows_smoothly_with_speed) {
    int slow = run(5.0, 5.0, 0.5f, 0.5f, 30.0), mid = run(15.0, 15.0, 0.5f, 0.5f, 30.0), fast = run(30.0, 30.0, 0.5f, 0.5f, 30.0);
    CHECK(slow > 0 && slow < mid && mid < fast);
}
TEST(stones_are_quieter_at_low_surface_speed) {
    FakeSink slow, fast; Settings st;
    AudioController a(st, slow, 3), b(st, fast, 3); double t = 0;
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1);
    for (int i = 0; i < 1800; ++i) {
        t += 1.0 / 60; float strut = -3500.f * (1.f + 0.5f * n(g));
        a.onFrame(gframe(t, 4.0, 4.0, strut, 0.5f)); b.onFrame(gframe(t, 30.0, 30.0, strut, 0.5f));
    }
    CHECK(slow.stones > 0 && fast.stones > 0);
    CHECK(slow.maxStoneGain < fast.maxStoneGain);
}
TEST(standing_wheelspin_still_throws_stones) {
    // car nearly stationary, driven wheels at 14 m/s: the spinning tyre flings material from a standing start
    CHECK(run(1.0, 14.0, 1.0f, 0.5f, 15.0) > 0);
}
TEST(standing_still_with_no_wheelspin_throws_nothing) {
    CHECK(run(0.0, 0.0, 0.0f, 0.5f, 10.0) == 0);
}
TEST(stones_can_be_switched_off) {
    Settings off; off.enableStones = false;
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 15.0, off) == 0);
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 15.0) > 0);
}
TEST(no_per_surface_setting_is_involved) {
    // the same telemetry gives the same stones whatever the sound names say: nothing in Settings maps a surface to a stone level
    Settings a, b; b.surfaceNames[3] = "ice"; b.classVolume[3] = 0.1f;
    CHECK(run(20.0, 20.0, 0.5f, 0.5f, 15.0, a, 5) == run(20.0, 20.0, 0.5f, 0.5f, 15.0, b, 5));
}

// ---------------------------------------------------------------- surface decides what there is to throw
TEST(looseness_comes_from_the_game_material_names) {
    MaterialTable t;
    CHECK(t.looseness(37) == 0.0 && t.looseness(38) == 0.0 && t.looseness(65) == 0.0 && t.looseness(69) == 0.0);   // clean tarmac, dry or damp, any grain
    CHECK(t.looseness(45) > 0.2 && t.looseness(45) < 0.5);                                                          // gravel sprinkled on tarmac
    CHECK(t.looseness(53) > t.looseness(45) && t.looseness(53) < 0.9);                                              // covered in it
    CHECK(t.looseness(1) > 0.7 && t.looseness(35) >= t.looseness(1));                                               // gravel, deeper = more
    CHECK(t.looseness(101) > 0.4 && t.looseness(117) < 0.3);                                                        // snow over gravel throws some, over ice little
    CHECK(t.looseness(113) < 0.5);                                                                                  // grass: clods, not stones
    CHECK(t.looseness(30) == -1.0 && t.looseness(63) == -1.0);                                                      // a tree, a pole: not ground
    CHECK(t.looseness(250) == -1.0 && t.looseness(-1) == -1.0 && t.looseness(999) == -1.0);                        // not in the table at all
}
TEST(looseness_of_an_override_follows_its_class) {
    std::string p = (std::filesystem::temp_directory_path() / "loose_override.csv").string();
    { std::ofstream f(p); f << "250,1,0\n251,0,0\n"; }
    MaterialTable t; CHECK(t.loadOverrides(p));
    CHECK(t.looseness(250) > 0.7);                                         // added as loose ground
    CHECK(t.looseness(251) < 0.2);                                         // added as tarmac
    std::filesystem::remove(p);
}
TEST(clean_tarmac_throws_nothing_however_hard_the_car_works_it) {
    FakeSurface m; for (int& i : m.ids) i = 37;
    CHECK(run(30.0, 30.0, 1.0f, 0.5f, 20.0, ff(), 1, &m) == 0);      // rough telemetry, full throttle, fast
    CHECK(run(2.0, 14.0, 1.0f, 0.5f, 20.0, ff(), 1, &m) == 0);       // wheelspin from a standing start
}
TEST(the_more_gravel_on_the_road_the_more_is_thrown) {
    int counts[4]; int id[4] = {37, 45, 53, 1};                             // clean, sprinkled, covered, gravel
    for (int k = 0; k < 4; ++k) { FakeSurface m; for (int& i : m.ids) i = id[k]; counts[k] = run(25.0, 25.0, 0.5f, 0.5f, 30.0, ff(), 1, &m); }
    CHECK(counts[0] == 0);
    CHECK(counts[1] > 0 && counts[1] < counts[2] && counts[2] < counts[3]);
}
TEST(snow_over_gravel_still_throws_while_snow_over_ice_barely_does) {
    FakeSurface sg, si; for (int& i : sg.ids) i = 102; for (int& i : si.ids) i = 117;
    const int onGravel = run(25.0, 25.0, 0.5f, 0.5f, 30.0, ff(), 1, &sg), onIce = run(25.0, 25.0, 0.5f, 0.5f, 30.0, ff(), 1, &si);
    CHECK(onGravel > 0 && onGravel > 2 * onIce);
}
TEST(an_object_id_gives_no_ground_information_so_the_telemetry_decides) {
    FakeSurface m; for (int& i : m.ids) i = 30;                            // a tree: not ground, nothing to read from it
    CHECK(run(25.0, 25.0, 0.5f, 0.0f, 20.0, ff(), 1, &m) == 0);            // smooth telemetry: no stones
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 20.0, ff(), 1, &m) == run(25.0, 25.0, 0.5f, 0.5f, 20.0, ff(), 1, nullptr));   // rough: same as with no surface at all
}
TEST(gravel_throws_more_with_speed_and_from_wheelspin_at_a_standstill) {
    FakeSurface m; for (int& i : m.ids) i = 1;
    const int slow = run(5.0, 5.0, 0.5f, 0.5f, 30.0, ff(), 1, &m), fast = run(30.0, 30.0, 0.5f, 0.5f, 30.0, ff(), 1, &m);
    CHECK(slow > 0 && fast > 2 * slow);
    CHECK(run(1.0, 14.0, 1.0f, 0.5f, 15.0, ff(), 1, &m) > 0);
    CHECK(run(0.0, 0.0, 0.0f, 0.5f, 10.0, ff(), 1, &m) == 0);        // parked
}
TEST(gravel_spray_is_dense_enough_to_feel_at_rally_speed) {
    // Debris sounded too sparse (about 9 stones a second at 90 km/h, now about 12): coarse gravel at 90 km/h on a moderate throttle must throw a steady spray,
    // and tarmac sprinkled with gravel a lighter one, while clean tarmac stays silent.
    FakeSurface m; for (int& i : m.ids) i = 41;
    const int gravel = run(25.0, 25.0, 0.5f, 0.5f, 20.0, ff(), 1, &m);
    CHECK(gravel > 20 * 10);                                              // more than 10 stones a second on average (it was about 9)
    for (int& i : m.ids) i = 45;
    const int sprinkled = run(25.0, 25.0, 0.5f, 0.5f, 20.0, ff(), 1, &m);
    CHECK(sprinkled > 20 * 4 && sprinkled < gravel);
    for (int& i : m.ids) i = 37;
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 20.0, ff(), 1, &m) == 0);
}
TEST(each_tyre_throws_from_its_own_ground) {
    FakeSurface m; m.ids[0] = 1; m.ids[2] = 1; m.ids[1] = 37; m.ids[3] = 37;   // left tyres on gravel, right tyres on clean tarmac
    FakeSink sink; run(25.0, 25.0, 0.5f, 0.5f, 30.0, ff(), 1, &m, &sink);
    CHECK(sink.stones > 20);
    CHECK(sink.leftStones > 9 * sink.rightStones);                         // the stones come from the left side
}
TEST(without_the_game_surface_the_telemetry_decides_alone) {
    CHECK(run(25.0, 25.0, 0.5f, 0.0f, 20.0) == 0);                          // smooth: nothing
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 20.0) > 0);                           // rough: stones
}
TEST(there_is_no_stone_rate_setting_any_more) {
    std::string p = (std::filesystem::temp_directory_path() / "legacy_rate.ini").string();
    { std::ofstream f(p); f << "StoneRate = 500\nStoneLevel = 3\n"; }
    Settings s = ff(); CHECK(loadSettings(p, s)); CHECK(s.stoneLevel == Settings().stoneLevel);        // the old keys are ignored: loudness is one control, AudioVolume
    FakeSurface m; for (int& i : m.ids) i = 1;
    CHECK(run(25.0, 25.0, 0.5f, 0.5f, 30.0, s, 1, &m) == run(25.0, 25.0, 0.5f, 0.5f, 30.0, s, 1, &m));
    std::filesystem::remove(p);
}
TEST(rough_road_that_the_game_calls_tarmac_keeps_its_surface) {
    // very rough ground: the game says tarmac, the suspension is busy. The audio keeps the surface the reader gave it.
    FakeSurface m; for (int& i : m.ids) i = 77;
    FakeSink sink; Settings st = ff(); AudioController c(st, sink, 1); c.setSurfaceMemory(&m);
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1); double t = 0;
    for (int i = 0; i < 60 * 25; ++i) { t += 1.0 / 60; c.onFrame(gframe(t, 25.0, 25.0, -3500.f * (1.f + 0.8f * n(g)), 0.5f)); }
    CHECK(c.usingMemory());                                                                                   // 25 s of heavy roughness later
    CHECK(c.analyzer.wheels[0].dominant() == Tarmac);
}

// ---------------------------------------------------------------- stone loudness
static void writeTestWav(const std::string& path, int samples, double amp) {     // 16-bit mono PCM, decaying burst
    std::vector<int16_t> d(samples);
    for (int i = 0; i < samples; ++i) d[i] = (int16_t)(32767.0 * amp * std::sin(i * 0.3) * (1.0 - (double)i / samples));
    std::ofstream f(path, std::ios::binary);
    auto w32 = [&](uint32_t v) { f.write((const char*)&v, 4); }; auto w16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    f.write("RIFF", 4); w32(36 + samples * 2); f.write("WAVEfmt ", 8); w32(16); w16(1); w16(1); w32(kSampleRate); w32(kSampleRate * 2); w16(2); w16(16);
    f.write("data", 4); w32(samples * 2); f.write((const char*)d.data(), samples * 2);
}
// Peak output after triggering one stone through a real mixer and sink.
static float stonePeak(double stoneLevel) {
    std::string dir = (std::filesystem::temp_directory_path() / "stone_level_test").string();
    std::filesystem::remove_all(dir); std::filesystem::create_directories(dir);
    writeTestWav(dir + "/debris_stone_1.wav", 4000, 0.8);
    SoundBank bank; bank.load(dir); Settings st; st.stoneLevel = stoneLevel; Mixer mixer; mixer.master = 0.2f;   // low drive keeps the soft limiter linear
    MixerSink sink(mixer, bank, st);
    sink.trigger(SoundEvent::StoneHit, 0, 0.5f, 0.5f, 1.0f);
    std::vector<float> buf(2 * 512); float peak = 0;
    for (int i = 0; i < 4; ++i) { mixer.read(buf.data(), 512); for (float x : buf) peak = std::max(peak, std::fabs(x)); }
    std::filesystem::remove_all(dir);
    return peak;
}
TEST(stone_level_scales_the_stone_loudness) {
    float base = stonePeak(1.0), loud = stonePeak(2.0), off = stonePeak(0.0);
    CHECK(base > 0.001f);
    CHECK(loud > 1.6f * base && loud < 2.4f * base);
    CHECK(off < 1e-6f);
}
TEST(no_two_stones_are_the_same_loudness_and_pitch) {
    std::string dir = (std::filesystem::temp_directory_path() / "stone_vary_test").string();
    std::filesystem::remove_all(dir); std::filesystem::create_directories(dir);
    writeTestWav(dir + "/debris_stone_1.wav", 4000, 0.8);
    SoundBank bank; bank.load(dir); Settings st; Mixer mixer; mixer.master = 0.2f;
    MixerSink sink(mixer, bank, st);
    std::vector<float> buf(2 * 512); float lo = 1e9f, hi = 0.0f; std::vector<size_t> lengths;
    for (int k = 0; k < 40; ++k) {
        sink.trigger(SoundEvent::StoneHit, 0, 0.5f, 0.5f, 1.0f);
        float peak = 0; size_t n = 0;
        for (int i = 0; i < 20 && mixer.activeShots() > 0; ++i) { mixer.read(buf.data(), 512); n += 512; for (float x : buf) peak = std::max(peak, std::fabs(x)); }
        lo = std::min(lo, peak); hi = std::max(hi, peak); lengths.push_back(n);
    }
    CHECK(lo > 0.001f && hi > 1.2f * lo && hi < 1.6f * lo);                              // a little different each time, never wildly
    CHECK(*std::max_element(lengths.begin(), lengths.end()) > *std::min_element(lengths.begin(), lengths.end()));   // and not the same pitch (length)
    std::filesystem::remove_all(dir);
}

// ---------------------------------------------------------------- stone variation: size, ground, bursts, grains
TEST(ground_grain_and_hardness_come_from_the_material_name) {
    const stones::Ground fine = stones::GroundOf("Gravel_Fine_Shallow_Dry", 1, 0), coarse = stones::GroundOf("Gravel_Coarse_Deep_Dry", 1, 0);
    CHECK(fine.grain < 0.3 && coarse.grain > 0.7);
    CHECK(coarse.hardness > 0.8);
    CHECK(stones::GroundOf("Gravel_Coarse_Deep_Wet", 1, 2).hardness < coarse.hardness);          // wet is duller
    CHECK(stones::GroundOf("Snow_Medium", 3, 0).hardness < 0.3);                                   // snow takes the edge off
    CHECK(stones::GroundOf("Dirt_Soft", 1, 0).hardness < stones::GroundOf("Dirt_Medium", 1, 0).hardness);
    CHECK(stones::GroundOf("Tarmac_Fine_Sprinkled_Dry", 0, 0).grain < 0.3);                        // fine grit on tarmac
    const stones::Ground unk = stones::GroundOf("unknown", -2, 0);                                  // nothing known: a middling ground
    CHECK(unk.grain == 0.5 && unk.hardness > 0.5 && unk.hardness < 0.9);
    for (int c = -2; c < 5; ++c) for (int w = -1; w < 4; ++w) { const stones::Ground g = stones::GroundOf("x", c, w); CHECK(g.hardness >= 0.0 && g.hardness <= 1.0); }
}
TEST(stone_sizes_follow_the_grain_of_the_ground) {
    std::mt19937 e(5); double fine = 0, coarse = 0, big = 0; const int N = 20000; double lo = 1, hi = 0;
    for (int i = 0; i < N; ++i) {
        const double u = (e() & 0xFFFFFF) / 16777216.0, a = stones::DrawSize(0.15, u), b = stones::DrawSize(0.85, u);
        fine += a; coarse += b; if (b > 0.75) ++big; lo = std::min(lo, a); hi = std::max(hi, b);
    }
    CHECK(fine / N < 0.30 && coarse / N > 0.42 && coarse / N > fine / N + 0.12);
    CHECK(lo >= 0.0 && hi <= 1.0 && hi > 0.9);                                                      // the rare big one exists
    CHECK(big > 0);
    CHECK(stones::SizeRate(0.0) > 1.5 && stones::SizeRate(1.0) < 0.7);                              // grit is high, rocks are low
    for (double z = 0.1; z <= 1.0; z += 0.1) CHECK(stones::SizeRate(z) < stones::SizeRate(z - 0.1) && stones::SizeGain(z) > stones::SizeGain(z - 0.1));
    CHECK(stones::SizeGain(1.0) <= 1.0001 && stones::SizeGain(0.0) > 0.2);
}
TEST(a_big_stone_lands_on_the_floor_and_sill_grit_on_the_arch_and_glass) {
    std::mt19937 e(11); int small[5] = {}, big[5] = {};
    for (int i = 0; i < 20000; ++i) {
        const double a = (e() & 0xFFFFFF) / 16777216.0, b = (e() & 0xFFFFFF) / 16777216.0, c = (e() & 0xFFFFFF) / 16777216.0;
        ++small[(int)cabin::PickStoneSpot(0, a, b, c, 0.0).spot.place - 1]; ++big[(int)cabin::PickStoneSpot(0, a, b, c, 1.0).spot.place - 1];
    }
    // Place: Any, Arch, Floor, Sill, Rear, Glass
    CHECK(small[0] > big[0] && small[4] > 2 * big[4]);          // arch, glass
    CHECK(big[1] > small[1] && big[2] > small[2]);              // floor, sill
    const cabin::StonePick d = cabin::PickStoneSpot(1, 0.3, 0.5, 0.5), d2 = cabin::PickStoneSpot(1, 0.3, 0.5, 0.5, 0.5);
    CHECK(d.spot.place == d2.spot.place && d.pan == d2.pan);    // no size given: as before
}
TEST(bursts_are_small_when_rolling_and_big_when_the_tyre_is_pushed) {
    std::mt19937 e(3); auto u = [&e]() { return (e() & 0xFFFFFF) / 16777216.0; };
    double calm = 0, hard = 0; int mx = 0; const int N = 20000; double gapLo = 1, gapHi = 0;
    for (int i = 0; i < N; ++i) {
        const stones::Burst a = stones::PlanBurst(0.0, u(), u(), u()), b = stones::PlanBurst(1.0, u(), u(), u());
        calm += a.count; hard += b.count; mx = std::max(mx, b.count);
        for (int k = 0; k < b.count - 1; ++k) { gapLo = std::min(gapLo, b.gapS[k]); gapHi = std::max(gapHi, b.gapS[k]); }
    }
    CHECK(calm / N < 1.5 && hard / N > 2.5 && mx <= 8);
    CHECK(std::fabs(calm / N - stones::ExpectedBurstCount(0.0)) < 0.1 && std::fabs(hard / N - stones::ExpectedBurstCount(1.0)) < 0.25);   // the rate correction matches
    CHECK(gapLo >= 0.02 && gapHi < 0.2);                                                            // a handful of stones tens of ms apart
}
TEST(the_same_sample_never_plays_twice_in_a_row) {
    std::mt19937 e(1); size_t last = 0; int seen[4] = {}; bool repeat = false;
    for (int i = 0; i < 5000; ++i) { const size_t k = stones::NextVariant(4, last, (uint32_t)e(), (uint32_t)e()); if (k == last) repeat = true; last = k; ++seen[k]; }
    CHECK(!repeat);
    for (int c : seen) CHECK(c > 900);                                                              // and all of them get used
    CHECK(stones::NextVariant(1, 0, 7, 9) == 0 && stones::NextVariant(0, 0, 7, 9) == 0);
}
TEST(stones_draw_from_the_extra_rbr_sound_families_when_they_exist) {
    std::mt19937 e(2); auto u = [&e]() { return (e() & 0xFFFFFF) / 16777216.0; };
    int none[3] = {}, all[3] = {}, smallMed = 0, bigMed = 0; const int N = 20000;
    for (int i = 0; i < N; ++i) {
        ++none[stones::PickPool(false, false, 1.0, u(), u())];                                      // only the ground's own stones
        ++all[stones::PickPool(true, true, 0.5, u(), u())];
        if (stones::PickPool(true, true, 0.2, u(), u()) == 2) ++smallMed;
        if (stones::PickPool(true, true, 1.0, u(), u()) == 2) ++bigMed;
    }
    CHECK(none[0] == N && none[1] == 0 && none[2] == 0);
    CHECK(all[0] > 0.45 * N && all[1] > 0.35 * N && all[2] == 0);                                   // a middling stone: the two stone families
    CHECK(smallMed == 0 && bigMed > 0.15 * N);                                                      // only big stones use the medium impacts
    CHECK(stones::PickPool(false, true, 1.0, 0.99, 0.0) == 2 && stones::PickPool(true, false, 1.0, 0.99, 0.0) == 1);
}
TEST(a_grain_is_a_short_slice_that_starts_where_the_sample_has_sound) {
    // a 1.2 s sample that is silent except for two hits, at 0.2 s and 0.8 s
    const size_t n = (size_t)(1.2 * kSampleRate); std::vector<float> d(n, 0.0f);
    for (size_t i = 0; i < 4000; ++i) { d[(size_t)(0.2 * kSampleRate) + i] = 0.8f * std::sin(i * 0.4f); d[(size_t)(0.8 * kSampleRate) + i] = 0.8f * std::sin(i * 0.7f); }
    const int win = kSampleRate / 100; const std::vector<float> env = stones::Envelope(d, win);
    CHECK(env.size() == (n + win - 1) / win);
    int sliced = 0, atStart = 0; std::set<int> starts; bool allOk = true;
    for (uint32_t seed = 1; seed <= 400; ++seed) {
        const stones::ShotShape sh = stones::PlanGrain(n, kSampleRate, env, win, 0.2, 0.9, seed * 2654435761u);
        if (sh.hi < 0) continue;
        ++sliced; if (sh.lo == 0.0) ++atStart; else starts.insert((int)(sh.lo / win));
        const double len = sh.hi - sh.lo;
        if (!(sh.lo >= 0 && sh.hi <= n - 1 && len > 0.02 * kSampleRate && len < 0.2 * kSampleRate)) allOk = false;          // a small stone is a short tick
        if (sh.lo > 0) { const size_t w = (size_t)(sh.lo / win); if (!(env[w] > 0.0f)) allOk = false; }                   // never starts in the silence
        if (!(sh.fadeOut > 0.0 && sh.fadeOut <= 0.46 * len)) allOk = false;
    }
    CHECK(allOk);
    CHECK(sliced > 380);
    CHECK(atStart > 60 && atStart < 180);                                                           // about a third keep the sample's own attack
    CHECK(starts.size() > 8);                                                                       // and the rest start in many different places
}
TEST(a_big_stone_gets_a_longer_slice_and_soft_ground_a_duller_one) {
    const size_t n = 2 * kSampleRate; std::vector<float> d(n, 0.3f); const std::vector<float> env = stones::Envelope(d, 441);
    double smallLen = 0, bigLen = 0; int rev = 0;
    for (uint32_t s = 1; s <= 300; ++s) {
        const stones::ShotShape a = stones::PlanGrain(n, kSampleRate, env, 441, 0.05, 0.9, s * 7919u), b = stones::PlanGrain(n, kSampleRate, env, 441, 0.95, 0.9, s * 7919u);
        smallLen += a.hi - a.lo; bigLen += b.hi - b.lo; if (b.reverse) ++rev; CHECK(!a.reverse);
    }
    CHECK(bigLen > 2.5 * smallLen);
    CHECK(rev > 10 && rev < 70);                                                                    // some are played backwards, never the small ones
    CHECK(stones::PlanGrain(n, kSampleRate, env, 441, 0.5, 0.95, 1).lpHz == 0.0f);                  // hard ground: left open
    const float dirt = stones::PlanGrain(n, kSampleRate, env, 441, 0.5, 0.45, 1).lpHz, snow = stones::PlanGrain(n, kSampleRate, env, 441, 0.5, 0.15, 1).lpHz;
    CHECK(dirt > 4000.0f && dirt < 10000.0f && snow > 2500.0f && snow < dirt);
    const stones::ShotShape tiny = stones::PlanGrain(4, kSampleRate, {}, 441, 0.5, 0.5, 3);        // a sample too short to slice: left whole
    CHECK(tiny.hi < 0 && !tiny.reverse);
}
// A mixer with the cabin off (hits are just added), one hit, rendered to the end: the sound as a vector of mono (left) samples.
static std::vector<float> renderShot(const std::vector<float>& sample, float rate, const stones::ShotShape* shape) {
    Mixer m; m.cabin.configure(false); m.master = 0.1f;
    m.playOneShot(&sample, 1.0f, 1.0f, rate, cabin::Spot(), 0.0f, shape);
    std::vector<float> out, buf(2 * 256);
    for (int i = 0; i < 400 && (i == 0 || m.activeShots() > 0); ++i) { m.read(buf.data(), 256); for (int k = 0; k < 256; ++k) out.push_back(buf[2 * k]); }
    return out;
}
static size_t soundLength(const std::vector<float>& v) { size_t last = 0; for (size_t i = 0; i < v.size(); ++i) if (std::fabs(v[i]) > 1e-4f) last = i; return last; }
TEST(the_mixer_plays_only_the_slice_with_its_fades) {
    std::vector<float> d(40000); for (size_t i = 0; i < d.size(); ++i) d[i] = 0.9f * std::sin(i * 0.05f) + 0.05f;   // never silent
    const std::vector<float> whole = renderShot(d, 1.0f, nullptr);
    CHECK(soundLength(whole) > 39000 && soundLength(whole) < 40100);                               // no shape: the whole sample, as before
    stones::ShotShape sh; sh.lo = 10000; sh.hi = 14000; sh.fadeIn = 200; sh.fadeOut = 800;
    const std::vector<float> cut = renderShot(d, 1.0f, &sh);
    CHECK(soundLength(cut) > 3800 && soundLength(cut) < 4100);
    CHECK(std::fabs(cut[0]) < 0.02f * std::fabs(0.9f));                                            // the 2 ms ramp: no click at the cut
    float tail = 0, mid = 0; for (int i = 3500; i < 3990; ++i) tail = std::max(tail, std::fabs(cut[i])); for (int i = 1000; i < 2000; ++i) mid = std::max(mid, std::fabs(cut[i]));
    CHECK(mid > 0.01f && tail < 0.9f * mid);                                                       // fades out
    const std::vector<float> fast = renderShot(d, 2.0f, &sh);
    CHECK(soundLength(fast) > 1900 && soundLength(fast) < 2100);                                   // twice the pitch: half as long
    stones::ShotShape bad; bad.lo = 1e9; bad.hi = -5; bad.lpHz = std::nanf("");                    // nonsense is made safe
    CHECK(soundLength(renderShot(d, 1.0f, &bad)) > 39000);
}
TEST(a_reversed_grain_plays_backwards_and_the_low_pass_dulls_it) {
    std::vector<float> d(20000, 0.0f); for (size_t i = 0; i < 3000; ++i) d[5000 + i] = 0.8f * (1.0f - i / 3000.0f) * (((i / 3) % 2) ? 1.0f : -1.0f);   // loud at the start, dying away, bright
    stones::ShotShape fwd; fwd.lo = 4000; fwd.hi = 9000;
    stones::ShotShape back = fwd; back.reverse = true;
    const std::vector<float> a = renderShot(d, 1.0f, &fwd), b = renderShot(d, 1.0f, &back);
    float aFirst = 0, aLast = 0, bFirst = 0, bLast = 0;
    for (int i = 1000; i < 1300; ++i) { aFirst = std::max(aFirst, std::fabs(a[i])); bFirst = std::max(bFirst, std::fabs(b[i])); }
    for (int i = 3600; i < 4000; ++i) { aLast = std::max(aLast, std::fabs(a[i])); bLast = std::max(bLast, std::fabs(b[i])); }
    CHECK(aFirst > 3.0f * aLast);                                                                  // forwards: loud, then dying away
    CHECK(bLast > 3.0f * bFirst || (bLast > 0.001f && bFirst < 0.01f));                            // backwards: the other way round
    stones::ShotShape soft = fwd; soft.lpHz = 3000.0f;
    const std::vector<float> c = renderShot(d, 1.0f, &soft);
    double hiA = 0, hiC = 0; for (size_t i = 1; i < a.size() && i < c.size(); ++i) { hiA += std::fabs(a[i] - a[i - 1]); hiC += std::fabs(c[i] - c[i - 1]); }
    CHECK(hiC < 0.6 * hiA);                                                                         // the sharp edges are gone
}

// A sink that remembers each stone: when it came, how big it was and how high it was pitched.
struct SizeSink : FakeSink {
    double now = 0; std::vector<double> times, sizes, rates, hards; std::vector<int> wheels;
    void triggerStone(int cls, float gl, float gr, float rate, int wheel, const stones::StoneInfo& info) override {
        times.push_back(now); sizes.push_back(info.size); rates.push_back(rate); hards.push_back(info.hardness); wheels.push_back(wheel);
        FakeSink::trigger(SoundEvent::StoneHit, cls, gl, gr, rate);
    }
};
static void runSizes(SizeSink& sink, int material, double seconds, double ms = 25.0, float throttle = 0.5f, uint32_t seed = 1) {
    FakeSurface m; for (int& i : m.ids) i = material;
    Settings st = ff(); AudioController c(st, sink, seed); c.setSurfaceMemory(&m);
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1); double t = 0;
    for (int i = 0, N = (int)(seconds * 60); i < N; ++i) { t += 1.0 / 60; sink.now = t; c.onFrame(gframe(t, ms, ms, -3500.f * (1.f + 0.5f * n(g)), throttle)); }
}
TEST(stones_differ_in_size_and_pitch_and_the_ground_sets_the_mix) {
    SizeSink fine, coarse; runSizes(fine, 17, 60.0); runSizes(coarse, 41, 60.0);                    // Gravel_Fine_Shallow_Dry, Gravel_Coarse_Deep_Dry
    CHECK(fine.sizes.size() > 100 && coarse.sizes.size() > 100);
    auto mean = [](const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return s / v.size(); };
    auto sd = [&mean](const std::vector<double>& v) { const double m = mean(v); double s = 0; for (double x : v) s += (x - m) * (x - m); return std::sqrt(s / v.size()); };
    CHECK(mean(coarse.sizes) > mean(fine.sizes) + 0.08);                                            // coarse gravel throws bigger stones
    CHECK(sd(fine.sizes) > 0.12 && sd(coarse.sizes) > 0.2);                                         // and they are not all alike
    CHECK(*std::max_element(coarse.rates.begin(), coarse.rates.end()) / *std::min_element(coarse.rates.begin(), coarse.rates.end()) > 1.8);   // a wide spread of pitch
    for (size_t i = 0; i < coarse.rates.size(); ++i) CHECK(coarse.rates[i] >= 0.6 && coarse.rates[i] <= 1.8);
    CHECK(coarse.hards[0] > 0.8);
}
TEST(stones_come_in_bursts_not_evenly) {
    SizeSink s; runSizes(s, 1, 120.0, 30.0, 0.8f);
    CHECK(s.times.size() > 200);
    // The spread of the gaps between stones: an even random stream has a coefficient of variation of 1; clumps and quiet stretches push it up.
    std::vector<double> gaps; for (size_t i = 1; i < s.times.size(); ++i) gaps.push_back(s.times[i] - s.times[i - 1]);
    double mean = 0, var = 0; for (double g : gaps) mean += g; mean /= gaps.size(); for (double g : gaps) var += (g - mean) * (g - mean); var /= gaps.size();
    CHECK(std::sqrt(var) / mean > 1.3);
    int longGap = 0; for (size_t i = 1; i < s.times.size(); ++i) if (s.times[i] - s.times[i - 1] > 0.6) ++longGap;
    CHECK(longGap > 5);                                                                              // with quiet stretches in between
}
TEST(a_burst_is_a_run_of_stones_from_one_tyre_each_quieter_than_the_last) {
    // wheelspin from a standstill: heavily pushed, so bursts are long
    FakeSurface m; for (int& i : m.ids) i = 1;
    struct GainSink : SizeSink { std::vector<float> gains; void triggerStone(int c, float gl, float gr, float r, int w, const stones::StoneInfo& i) override { gains.push_back(gl + gr); SizeSink::triggerStone(c, gl, gr, r, w, i); } } sink;
    Settings st = ff(); AudioController c(st, sink, 4); c.setSurfaceMemory(&m); double t = 0;
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1);
    for (int i = 0; i < 60 * 30; ++i) { t += 1.0 / 60; sink.now = t; c.onFrame(gframe(t, 25.0, 25.0, -3500.f * (1.f + 0.5f * n(g)), 1.0f)); }
    size_t runs = 0, run = 1;
    for (size_t i = 1; i < sink.times.size(); ++i) {
        if (sink.times[i] - sink.times[i - 1] < 0.15 && sink.wheels[i] == sink.wheels[i - 1]) ++run; else { if (run >= 3) ++runs; run = 1; }
    }
    CHECK(runs > 5);                                                                                 // runs of three or more from one tyre
}
TEST(the_overall_stone_rate_is_a_busy_crackle_on_deep_gravel_and_less_when_slower) {
    // roughly 10 stones a second at 90 km/h on deep gravel with the tyres working (the rate it used to have was too thin to hear as debris);
    // bursts only change how they are spread
    SizeSink s; runSizes(s, 1, 120.0, 25.0, 1.0f, 2);
    const double perSecond = s.times.size() / 120.0;
    CHECK(perSecond > 6.0 && perSecond < 30.0);
    SizeSink slow; runSizes(slow, 1, 120.0, 8.0, 1.0f, 2);
    CHECK(slow.times.size() < s.times.size());
    SizeSink mid; runSizes(mid, 17, 120.0, 11.0, 0.5f, 2);                                           // fine gravel at 40 km/h: still audible, not silent
    CHECK(mid.times.size() / 120.0 > 2.0);
}
// ground speed / driven (wheel) speed in m/s: a launch has the wheels turning much faster than the car moves
struct GainSink : SizeSink { std::vector<double> gain; void triggerStone(int c, float gl, float gr, float r, int w, const stones::StoneInfo& i) override { gain.push_back(std::sqrt((double)gl * gl + (double)gr * gr)); SizeSink::triggerStone(c, gl, gr, r, w, i); } };
static void runSpin(GainSink& sink, int material, double seconds, double groundMs, double drivenMs, float throttle, uint32_t seed = 1) {
    FakeSurface m; for (int& i : m.ids) i = material;
    Settings st = ff(); AudioController c(st, sink, seed); c.setSurfaceMemory(&m);
    std::mt19937 g(9); std::normal_distribution<float> n(0, 1); double t = 0;
    for (int i = 0, N = (int)(seconds * 60); i < N; ++i) { t += 1.0 / 60; sink.now = t; c.onFrame(gframe(t, groundMs, drivenMs, -3500.f * (1.f + 0.5f * n(g)), throttle)); }
}
static double energyOf(const GainSink& s) { double e = 0; for (double g : s.gain) e += g * g; return e; }
TEST(wheelspin_from_a_standing_start_throws_more_and_harder_than_rolling_at_the_same_wheel_speed) {
    GainSink rolling, spinning; runSpin(rolling, 17, 60.0, 12.5, 12.5, 1.0f); runSpin(spinning, 17, 60.0, 1.0, 12.5, 1.0f);   // 45 km/h on the wheels; the car is moving, or it is not
    CHECK(spinning.gain.size() > 1.6 * rolling.gain.size());
    CHECK(energyOf(spinning) > 1.6 * energyOf(rolling));
}
TEST(a_gravel_launch_is_a_barrage_not_a_trickle) {
    GainSink s; runSpin(s, 17, 60.0, 1.0, 12.5, 1.0f);
    CHECK(s.gain.size() / 60.0 > 7.0);                                                                 // used to be about 3 a second
    double mean = 0; for (double g : s.gain) mean += g; mean /= std::max<size_t>(1, s.gain.size());
    CHECK(mean * Settings().stoneLevel > 0.15);                                                        // and each one is heard (used to be 0.09)
}
TEST(a_launch_on_clean_tarmac_still_throws_nothing) {
    GainSink s; runSpin(s, 37, 30.0, 1.0, 12.5, 1.0f); CHECK(s.gain.empty());
}
TEST(wheelspin_on_the_move_throws_more_than_steady_cruising) {
    GainSink cruise, drift; runSpin(cruise, 17, 60.0, 25.0, 25.0, 0.6f); runSpin(drift, 17, 60.0, 14.0, 25.0, 1.0f);   // power oversteer: the wheels are 11 m/s faster than the car
    CHECK(drift.gain.size() > cruise.gain.size());
}
TEST(small_stones_are_heard_too) {
    CHECK(stones::SizeGain(0.0) >= 0.34 && stones::SizeGain(0.14) > 0.45 && stones::SizeGain(1.0) <= 1.0001);
    CHECK(stones::SizeRate(0.0) > 1.5 && stones::SizeRate(0.0) < 1.7);                                 // grit is still high, but not so high it is only a short tick
}
TEST(a_stone_through_the_sink_is_a_slice_and_every_one_makes_a_sound) {
    std::string dir = (std::filesystem::temp_directory_path() / "stone_grain_test").string();
    std::filesystem::remove_all(dir); std::filesystem::create_directories(dir);
    writeTestWav(dir + "/debris_stone_1.wav", 20000, 0.8); writeTestWav(dir + "/debris_stone_2.wav", 24000, 0.8); writeTestWav(dir + "/debris_stone_3.wav", 16000, 0.8);
    SoundBank bank; bank.load(dir); Settings st; Mixer mixer; mixer.master = 0.2f; MixerSink sink(mixer, bank, st);
    std::vector<float> buf(2 * 512); std::set<size_t> lengths; int silent = 0; size_t longest = 0, shortest = 1u << 30;
    for (int k = 0; k < 120; ++k) {
        stones::StoneInfo info; info.size = (float)((k % 10) / 9.0); info.hardness = (k % 3) ? 0.9f : 0.3f;
        sink.triggerStone(0, 0.5f, 0.5f, (float)stones::SizeRate(info.size), k % 4, info);
        float peak = 0; size_t n = 0;
        for (int i = 0; i < 60 && mixer.activeShots() > 0; ++i) { mixer.read(buf.data(), 512); n += 512; for (float x : buf) peak = std::max(peak, std::fabs(x)); }
        if (peak < 1e-4f) ++silent;
        lengths.insert(n); longest = std::max(longest, n); shortest = std::min(shortest, n);
    }
    CHECK(silent < 6);                                                                               // a slice that lands in a quiet part is rare
    CHECK(lengths.size() >= 4);                                                                      // lengths all over the place
    CHECK(longest > 2 * shortest);
    std::filesystem::remove_all(dir);
}

TEST(the_old_level_keys_are_ignored_loudness_is_one_control) {
    std::string p = (std::filesystem::temp_directory_path() / "stone_level.ini").string();
    { std::ofstream f(p); f << "StoneLevel = 3.5\nEventLevel = 0.5\nSqueakLevel = 3\nMasterVolume = 2\nTotalGain = 4\n"; }
    Settings s; CHECK(loadSettings(p, s));
    const Settings d;
    CHECK(s.stoneLevel == d.stoneLevel && s.eventLevel == d.eventLevel && s.squeakLevel == d.squeakLevel && s.masterVolume == d.masterVolume && s.totalGain == d.totalGain);
    std::filesystem::remove(p);
}

TEST(settings_are_read_only_from_the_named_section) {
    std::string p = (std::filesystem::temp_directory_path() / "section.ini").string();
    { std::ofstream f(p);
      f << "[ForceFX]\nSquealStart = 2.5\nSpeedIsKph = 0\n"
           "[Audio]   ; trailing comment\nSquealStart = 1.5\nSlideStart = 2\n"
           "[CameraInput]\nSlideStart = 3\n"; }
    Settings s; CHECK(loadSettings(p, s, "Audio"));
    CHECK(s.squealStart > 1.49 && s.squealStart < 1.51);     // not the 2.5 from [ForceFX]
    CHECK(s.slideStart > 1.99 && s.slideStart < 2.01);       // not the 3 from the next section
    CHECK(s.speedIsKph);                                      // [ForceFX]'s SpeedIsKph=0 is not read here
    Settings t; CHECK(loadSettings(p, t, "audio")); CHECK(t.squealStart > 1.49 && t.squealStart < 1.51);   // names are case-insensitive
    Settings u; CHECK(loadSettings(p, u, "Missing")); CHECK(u.squealStart == Settings().squealStart);       // no such section: defaults
    Settings v; CHECK(loadSettings(p, v)); CHECK(v.slideStart > 2.99 && v.slideStart < 3.01);              // no section named: every line, last one wins
    CHECK(!loadSettings(p + ".nope", s, "Audio"));
    std::filesystem::remove(p);
}

int main() { return mini::RunAll(); }
