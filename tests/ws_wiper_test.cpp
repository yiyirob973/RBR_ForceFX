// Tests for the weather levels, the wiper stroke taken from the game's own numbers, the blade geometry and the swept area (camera/ws_wiper.hpp).
// Needs no Windows or Direct3D. Build it with any C++17 compiler:
//   g++ -std=c++17 -O1 -I.. ws_wiper_test.cpp -o ws_wiper_test && ./ws_wiper_test
#include <cmath>
#include <cstdio>
#include <limits>
#include "../camera/ws_wiper.hpp"
#include "tests/mini_test.hpp"

using namespace ffx::cam::wsr;

static bool near(float a, float b, float e = 0.01f) { return std::fabs(a - b) <= e; }
static WiperRaw raw(float v, float lo, float hi, int fwd) { WiperRaw w; w.value = v; w.lo = lo; w.hi = hi; w.forward = fwd; w.ok = true; return w; }

// ---------------------------------------------------------------- weather
TEST(weather_light_and_heavy_rain_map_to_levels) {
    CHECK(near(rainLevelFromSky(3), 0.45f)); CHECK(near(rainLevelFromSky(4), 1.0f));
}
TEST(weather_every_other_sky_is_dry) {
    for (int s : {0, 1, 2, 5, 6, 7, -1, 99}) CHECK(rainLevelFromSky(s) == 0.f);
}
TEST(weather_wet_road_gives_a_little_spray_dry_none) {
    CHECK(sprayFromWetness(0) == 0.f); CHECK(sprayFromWetness(1) > 0.f); CHECK(sprayFromWetness(2) > sprayFromWetness(1));
}

// ---------------------------------------------------------------- wiper stroke phase
TEST(stroke_forward_is_the_value_between_the_limits) {
    CHECK(near(strokePhase(raw(0.5f, 0.5f, 1.5f, 1)), 0.f)); CHECK(near(strokePhase(raw(1.0f, 0.5f, 1.5f, 1)), 0.5f)); CHECK(near(strokePhase(raw(1.5f, 0.5f, 1.5f, 1)), 1.f));
}
TEST(stroke_backward_runs_the_other_way) {
    CHECK(near(strokePhase(raw(0.5f, 0.5f, 1.5f, 0)), 1.f)); CHECK(near(strokePhase(raw(1.25f, 0.5f, 1.5f, 0)), 0.25f));
}
TEST(stroke_phase_is_clamped_when_the_value_overshoots) {
    CHECK(strokePhase(raw(2.0f, 0.5f, 1.5f, 1)) == 1.f); CHECK(strokePhase(raw(0.0f, 0.5f, 1.5f, 1)) == 0.f);
}
TEST(stroke_phase_is_zero_without_valid_data_or_span) {
    WiperRaw w = raw(1.f, 0.5f, 1.5f, 1); w.ok = false; CHECK(strokePhase(w) == 0.f);
    CHECK(strokePhase(raw(1.f, 1.f, 1.f, 1)) == 0.f);                                      // no span
    CHECK(strokePhase(raw(1.f, 1.5f, 0.5f, 1)) == 0.f);                                    // limits the wrong way round
    CHECK(strokePhase(raw(std::numeric_limits<float>::quiet_NaN(), 0.f, 1.f, 1)) == 0.f);
}
TEST(plausible_rejects_garbage_memory) {
    CHECK(plausible(raw(1.f, 0.f, 1.7f, 1)));
    CHECK(!plausible(raw(1.f, 0.f, 0.f, 1)));                                              // no span
    CHECK(!plausible(raw(1.f, 0.f, 50.f, 1)));                                             // span far beyond a wiper
    CHECK(!plausible(raw(9.f, 0.f, 1.7f, 1)));                                             // value nowhere near the limits
    CHECK(!plausible(raw(std::numeric_limits<float>::infinity(), 0.f, 1.7f, 1)));
}
TEST(blade_points_up_at_phase_one_and_sideways_at_phase_zero) {
    Blade b; b.a0 = 0.f; b.a1 = 1.5707963f; b.px = 0.5f; b.py = 1.f; b.len = 0.5f; b.inner = 0.f;
    const Seg s0 = bladeSeg(b, 0.f, 2.f), s1 = bladeSeg(b, 1.f, 2.f);
    CHECK(near(s0.ox, 1.0f + 0.5f) && near(s0.oy, 1.f));                                   // lying along the bottom
    CHECK(near(s1.ox, 1.0f) && near(s1.oy, 0.5f));                                         // straight up
}
TEST(swept_area_contains_the_middle_and_not_the_outside) {
    const Seg a{0, 1, 0, 0.5f}, b{0.2f, 1, 0.2f, 0.5f};
    CHECK(swept(a, b, 0.1f, 0.75f, 0.f)); CHECK(!swept(a, b, 0.5f, 0.75f, 0.f)); CHECK(!swept(a, b, 0.1f, 0.2f, 0.f));
    CHECK(swept(a, b, 0.21f, 0.75f, 0.02f));                                               // the margin catches a drop that only touches
}
TEST(snow_levels_map_from_the_sky) {
    CHECK(near(snowLevelFromSky(6), 0.45f) && near(snowLevelFromSky(7), 1.0f));
    for (int s : {0, 1, 2, 3, 4, 5, 8, -1}) CHECK(snowLevelFromSky(s) == 0.f);
}
TEST(rain_and_snow_never_overlap) { for (int s = -2; s < 12; ++s) CHECK(rainLevelFromSky(s) == 0.f || snowLevelFromSky(s) == 0.f); }
TEST(sweep_reports_which_way_and_how_far_the_blade_moved) {
    const Sweep sw{Seg{0, 1, 0, 0.5f}, Seg{0.2f, 1, 0.2f, 0.5f}};                          // a vertical blade that moved 0.2 to the right
    float dx = 0, dy = 0; CHECK(sw.hit(0.1f, 0.75f, 0.f, dx, dy)); CHECK(near(dx, 0.2f) && near(dy, 0.f));
    CHECK(!sw.hit(0.8f, 0.75f, 0.f, dx, dy)); CHECK(!sw.hit(0.1f, 0.1f, 0.f, dx, dy));
}
TEST(sweep_of_a_blade_that_did_not_move_hits_nothing) {
    const Sweep sw{Seg{0, 1, 0, 0.5f}, Seg{0, 1, 0, 0.5f}}; float dx, dy; CHECK(!sw.hit(0.0f, 0.75f, 0.01f, dx, dy));
}
TEST(sweep_of_a_turning_blade_moves_the_outer_end_further) {
    const Sweep sw{Seg{0.f, 1.f, 0.f, 0.6f}, Seg{0.0f, 1.f, 0.3f, 0.6f}};                  // pivots about its inner end
    float ix, iy, ox, oy; CHECK(sw.hit(0.01f, 0.95f, 0.02f, ix, iy)); CHECK(sw.hit(0.15f, 0.62f, 0.02f, ox, oy));
    CHECK(std::hypot(ox, oy) > std::hypot(ix, iy));
}


// ================================================================================================ finding a swinging blade (slow wipers too)
// A wiper element for the hunter: swings between -1 and 1 with 'hp' seconds per half-stroke, with an optional rest at the park position, sampled at 60 Hz.
static float wiperValue(float t, float hp, float rest) {
    const float cyc = 2.f * hp + rest, u = std::fmod(t, cyc);
    if (u < hp) return std::cos(3.14159265f * u / hp);                       // up
    if (u < 2.f * hp) return -std::cos(3.14159265f * (u - hp) / hp);         // and back
    return 1.f;                                                              // parked
}
// What wsHuntTick/wsHuntReport do with it: watch for the window, test, and either keep watching longer or start fresh. Returns the seconds it took to see the
// swing, or -1 if it never did within 120 s.
static float timeToRecognise(float hp, float rest) {
    ScanStat st{}; float win = kHuntWinStart, t0 = 0.f;
    for (float t = 0.f; t < 120.f; t += 1.f / 60.f) {
        scanUpdate(st, wiperValue(t, hp, rest), t);
        if (t - t0 < win) continue;
        t0 = t; float m, cv, r; const bool found = scanSwings(st, m, cv, r);
        if (found) return t;
        if (!huntKeepNumbers(win, false)) st = ScanStat{};
        win = huntWindowNext(win, false);
    }
    return -1.f;
}
TEST(a_fast_wiper_is_recognised_in_the_first_window) {
    const float t = timeToRecognise(0.7f, 0.f); CHECK(t > 0.f && t < 6.5f);
}
TEST(a_slow_wiper_with_2_seconds_per_half_stroke_used_to_be_invisible_and_is_now_recognised) {
    ScanStat st{}; for (float t = 0.f; t < 6.f; t += 1.f / 60.f) scanUpdate(st, wiperValue(t, 2.2f, 0.f), t);
    float m, cv, r; CHECK(!scanSwings(st, m, cv, r));                            // one 6 s window is not enough: only 2 half-strokes were measured
    const float t = timeToRecognise(2.2f, 0.f); CHECK(t > 0.f && t <= 24.5f);    // with the window growing it is
}
TEST(a_slow_wiper_that_rests_between_strokes_is_recognised_too) {
    const float t = timeToRecognise(2.0f, 1.5f); CHECK(t > 0.f && t <= 30.5f);
}
TEST(things_that_do_not_swing_regularly_are_never_taken_for_a_wiper) {
    ScanStat steer{}, still{}; uint32_t s = 7; float v = 0.f;
    for (float t = 0.f; t < 30.f; t += 1.f / 60.f) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5; v += ((float)(s & 0xFFFF) / 65536.f - 0.5f) * 0.2f; v = std::max(-1.f, std::min(1.f, v));      // a wandering value, like a steering wheel
        scanUpdate(steer, v, t); scanUpdate(still, 0.5f, t);
    }
    float m, cv, r; CHECK(!scanSwings(steer, m, cv, r)); CHECK(!scanSwings(still, m, cv, r));
    ScanStat nan{}; scanUpdate(nan, 1.f, 0.f); scanUpdate(nan, std::numeric_limits<float>::quiet_NaN(), 0.1f); CHECK(!scanSwings(nan, m, cv, r));
}
TEST(the_hunt_window_grows_while_nothing_swings_keeps_its_length_once_something_does_and_starts_over_at_the_top) {
    float w = kHuntWinStart; const float want[] = {12.f, 18.f, 24.f, 30.f, 6.f};
    for (float x : want) { CHECK(huntKeepNumbers(w, false) == (x != 6.f)); w = huntWindowNext(w, false); CHECK(near(w, x)); }
    CHECK(near(huntWindowNext(12.f, true), 12.f)); CHECK(!huntKeepNumbers(12.f, true));
}

// ================================================================================================ wiping by hand
TEST(one_tap_is_one_stroke_that_starts_and_ends_at_rest) {
    ManualWiper m; CHECK(m.phase(10.0, 1.4f) < 0.f && !m.active());
    m.press(10.0); CHECK(m.active() && near(m.phase(10.0, 1.4f), 0.f));
    CHECK(near(m.phase(10.7, 1.4f), 1.f));                                  // the top of the stroke is half-way
    CHECK(m.phase(10.2, 1.4f) > 0.f && m.phase(10.2, 1.4f) < 0.5f);
    CHECK(m.phase(11.5, 1.4f) < 0.f && !m.active());                        // and then it is idle again
}
TEST(a_second_tap_while_it_moves_keeps_it_wiping_and_a_third_stops_it_after_the_stroke) {
    ManualWiper m; m.press(0.0); (void)m.phase(0.3, 1.0f); m.press(0.3); CHECK(m.mode == ManualWiper::Continuous);
    for (double t = 0.4; t < 10.0; t += 0.05) CHECK(m.phase(t, 1.0f) >= 0.f);   // many strokes without a gap
    CHECK(m.phase(10.5, 1.0f) > 0.99f);                                          // (half-way through a stroke it is at the top)
    m.press(10.6); CHECK(m.mode == ManualWiper::Single);                         // stop: finish this stroke
    CHECK(m.phase(10.7, 1.0f) >= 0.f); CHECK(m.phase(11.2, 1.0f) < 0.f && !m.active());
}
TEST(a_stroke_never_jumps_and_a_clock_that_runs_backwards_does_not_break_it) {
    ManualWiper m; m.press(5.0); float prev = m.phase(5.0, 1.4f);
    for (double t = 5.0; t < 6.3; t += 1.0 / 60.0) { const float p = m.phase(t, 1.4f); if (p < 0.f) break; CHECK(std::fabs(p - prev) < 0.12f); prev = p; }
    ManualWiper b; b.press(100.0); CHECK(b.phase(90.0, 1.4f) >= 0.f);
    ManualWiper z; z.press(0.0); CHECK(z.phase(0.01, 0.f) >= 0.f);              // a nonsense period is clamped
    z.cancel(); CHECK(!z.active() && z.phase(1.0, 1.4f) < 0.f);
}

int main() { return mini::RunAll(); }
