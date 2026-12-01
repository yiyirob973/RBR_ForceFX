// Tests for the rain-on-glass model that needs no Windows or Direct3D (camera/ws_rain.hpp): the weather mapping, the wiper stroke phase
// taken from the game's own numbers, the water on the glass and what a wiper does to it. Build it with any C++17 compiler:
//   g++ -std=c++17 -O1 -I.. ws_rain_test.cpp -o ws_rain_test && ./ws_rain_test
#include <cmath>
#include <cstdio>
#include <limits>
#include "../camera/ws_rain.hpp"
#include "tests/mini_test.hpp"

using namespace ffx::cam::wsr;

static bool near(float a, float b, float e = 0.01f) { return std::fabs(a - b) <= e; }
static Env rainy(float rain, float kmh) { Env e; e.rain = rain; e.speedKmh = kmh; return e; }
static void run(Glass& g, const Env& e, float seconds) { for (float t = 0; t < seconds; t += 1.f / 60.f) g.step(1.f / 60.f, e); }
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

// ---------------------------------------------------------------- the water
TEST(dry_sky_makes_no_drops) {
    Glass g; run(g, rainy(0.f, 100.f), 5.f); CHECK(g.drops.empty()); CHECK(g.filmMax() == 0.f);
}
TEST(rain_makes_drops_and_never_exceeds_the_cap) {
    Glass g; g.cfg.maxDrops = 120; run(g, rainy(1.f, 120.f), 10.f); CHECK(!g.drops.empty()); CHECK((int)g.drops.size() <= 120);
}
TEST(light_rain_is_sparser_and_smaller_than_heavy) {
    Glass a, b; a.rng.s = b.rng.s = 12345u; run(a, rainy(0.45f, 80.f), 6.f); run(b, rainy(1.f, 80.f), 6.f);
    CHECK(a.drops.size() < b.drops.size());
    auto big = [](const Glass& g) { float m = 0; for (const Drop& d : g.drops) m = std::max(m, d.r); return m; };
    CHECK(big(a) <= big(b) + 1e-6f);
}
TEST(standing_still_in_rain_makes_far_fewer_drops_than_driving) {
    Glass a, b; a.rng.s = b.rng.s = 99u; run(a, rainy(1.f, 0.f), 4.f); run(b, rainy(1.f, 120.f), 4.f);
    CHECK(a.drops.size() < b.drops.size());
}
TEST(drops_stay_inside_the_glass) {
    Glass g; run(g, rainy(1.f, 100.f), 8.f);
    for (const Drop& d : g.drops) { CHECK(d.x > -0.06f && d.x < 1.06f); CHECK(d.y < 1.06f); CHECK(d.r > 0.f); }
}
TEST(a_big_bead_breaks_loose_and_runs_down_leaving_a_track) {
    Glass g; Env e = rainy(0.f, 0.f);                                                      // no new drops: only the one we place
    g.drops.push_back({0.5f, 0.2f, g.cfg.rStick * 2.f, 0.f, 0.f, false});
    const float y0 = g.drops[0].y; run(g, e, 1.f);
    CHECK(!g.drops.empty() && g.drops[0].running); CHECK(g.drops[0].y > y0 + 0.05f); CHECK(g.filmAt(0.5f, y0 + 0.05f) > 0.f);
}
TEST(a_tiny_bead_stays_put_in_still_air) {
    Glass g; g.drops.push_back({0.5f, 0.5f, g.cfg.rMin, 0.f, 0.f, false}); run(g, rainy(0.f, 0.f), 3.f);
    CHECK(g.drops.size() == 1); CHECK(near(g.drops[0].y, 0.5f, 0.001f)); CHECK(!g.drops[0].running);
}
TEST(speed_blows_a_big_drop_up_the_glass_not_down) {
    Glass g; g.drops.push_back({0.5f, 0.5f, g.cfg.rStick * 1.3f, 0.f, 0.f, false}); Env e = rainy(0.f, 160.f);
    run(g, e, 1.f); CHECK(g.drops.empty() || g.drops[0].y < 0.5f);
}
TEST(a_runner_swallows_the_bead_in_its_path_and_grows) {
    Glass g; g.drops.push_back({0.5f, 0.2f, g.cfg.rStick * 2.f, 0.f, 0.f, false}); g.drops.push_back({0.5f, 0.45f, g.cfg.rMin * 2.f, 0.f, 0.f, false});
    const float r0 = g.drops[0].r; run(g, rainy(0.f, 0.f), 0.7f);
    CHECK(g.drops.size() == 1); CHECK(g.drops[0].r > r0 * 0.7f);
}
TEST(two_beads_that_touch_merge_into_one_that_keeps_the_area) {
    Glass g; const float r = g.cfg.rMin * 2.f; g.drops.push_back({0.5f, 0.5f, r, 0.f, 0.f, false}); g.drops.push_back({0.5f + r * 0.5f / g.aspect, 0.5f, r, 0.f, 0.f, false});
    g.step(1.f / 60.f, rainy(0.f, 0.f)); CHECK(g.drops.size() == 1); CHECK(near(g.drops[0].r, r * std::sqrt(2.f), 0.0005f));
}
TEST(the_film_dries_by_itself) {
    Glass g; g.addFilm(0.5f, 0.5f, 0.1f, 1.f); const float f0 = g.filmMax(); run(g, rainy(0.f, 0.f), 10.f); CHECK(g.filmMax() < f0 * 0.5f);
}

// ---------------------------------------------------------------- the wiper on the water
TEST(a_wipe_removes_drops_in_the_swept_area_only) {
    Glass g; g.aspect = 1.f; g.drops.push_back({0.1f, 0.75f, 0.004f, 0, 0, false}); g.drops.push_back({0.8f, 0.75f, 0.004f, 0, 0, false});
    g.wipe(0, {0, 1, 0, 0.5f}, {0.2f, 1, 0.2f, 0.5f});
    int left = 0; for (const Drop& d : g.drops) if (d.r > 0.f) ++left;
    CHECK(left == 1); CHECK(near(g.drops[1].x, 0.8f));
}
TEST(a_wipe_leaves_only_a_thin_film_and_fills_the_ridge) {
    Glass g; g.aspect = 1.f; g.addFilm(0.1f, 0.75f, 0.05f, 1.f); const float before = g.filmAt(0.1f, 0.75f);
    g.wipe(0, {0, 1, 0, 0.5f}, {0.2f, 1, 0.2f, 0.5f});
    CHECK(g.filmAt(0.1f, 0.75f) <= before * (g.cfg.filmResidual + 0.01f)); CHECK(g.ridge[0] > 0.f); CHECK(g.ridge[1] == 0.f);
}
TEST(the_ridge_never_exceeds_its_cap) {
    Glass g; g.aspect = 1.f; for (int i = 0; i < 400; ++i) g.drops.push_back({0.1f, 0.75f, 0.01f, 0, 0, false});
    g.wipe(1, {0, 1, 0, 0.5f}, {0.2f, 1, 0.2f, 0.5f}); CHECK(g.ridge[1] <= g.cfg.maxRidge);
}
TEST(end_of_stroke_drops_some_water_and_shrinks_the_ridge) {
    Glass g; g.ridge[0] = 1.f; g.endOfStroke(0, {0.5f, 1.f, 0.5f, 0.4f});
    CHECK(!g.drops.empty()); CHECK(g.ridge[0] < 1.f); CHECK(g.takeDumped(0) == (int)g.drops.size()); CHECK(g.takeDumped(0) == 0);
}
TEST(end_of_stroke_with_an_empty_ridge_drops_at_most_one_bead) {
    Glass g; g.endOfStroke(0, {0.5f, 1.f, 0.5f, 0.4f}); CHECK(g.drops.size() <= 1);
}
TEST(tracker_wipes_the_glass_as_the_game_wiper_moves) {
    Glass g; BladeTracker t; g.addFilm(0.42f, 0.72f, 0.03f, 1.f);                         // a spot the default blade crosses at the middle of its stroke
    const float before = g.filmAt(0.42f, 0.72f); CHECK(before > 0.5f);
    for (int k = 0; k <= 40; ++k) t.update(g, 0, raw(1.7f * (float)k / 40.f, 0.f, 1.7f, 1));
    CHECK(g.filmAt(0.42f, 0.72f) < before * 0.15f); CHECK(g.ridge[0] > 0.f);
}
TEST(tracker_ignores_a_parked_wiper) {
    Glass g; BladeTracker t; g.addFilm(0.4f, 0.6f, 0.05f, 1.f); const float before = g.filmMax();
    for (int k = 0; k < 30; ++k) t.update(g, 0, raw(0.f, 0.f, 1.7f, 1));
    CHECK(near(g.filmMax(), before, 1e-6f)); CHECK(g.ridge[0] == 0.f);
}
TEST(tracker_ignores_garbage_and_recovers_afterwards) {
    Glass g; BladeTracker t; g.addFilm(0.4f, 0.6f, 0.05f, 1.f); const float before = g.filmMax();
    t.update(g, 0, raw(1e9f, 0.f, 1.7f, 1)); t.update(g, 0, raw(std::numeric_limits<float>::quiet_NaN(), 0.f, 1.7f, 1));
    CHECK(near(g.filmMax(), before, 1e-6f)); CHECK(!t.have);
    t.update(g, 0, raw(0.1f, 0.f, 1.7f, 1)); CHECK(t.have);
}
TEST(tracker_does_not_wipe_across_a_jump) {
    Glass g; BladeTracker t; g.addFilm(0.3f, 0.7f, 0.2f, 1.f); const float before = g.filmMax();
    t.update(g, 0, raw(0.05f, 0.f, 1.7f, 1)); t.update(g, 0, raw(1.65f, 0.f, 1.7f, 1));   // one frame, almost the whole stroke: a restart, not a wipe
    CHECK(near(g.filmMax(), before, 1e-6f));
}
TEST(tracker_throws_water_off_when_the_stroke_turns_round) {
    Glass g; BladeTracker t; g.ridge[0] = 1.f;
    for (int k = 0; k <= 20; ++k) t.update(g, 0, raw(1.7f * (float)k / 20.f, 0.f, 1.7f, 1));
    g.ridge[0] = 1.f;
    for (int k = 20; k >= 0; --k) t.update(g, 0, raw(1.7f * (float)k / 20.f, 0.f, 1.7f, 1));
    CHECK(g.takeDumped(0) > 0);
}
TEST(wiping_while_it_rains_clears_the_swept_area_but_not_the_rest) {
    Glass a, b; a.rng.s = b.rng.s = 7u; BladeTracker ta; Env e = rainy(1.f, 80.f);
    const Seg s0 = bladeSeg(ta.blade, 0.f, a.aspect), s1 = bladeSeg(ta.blade, 1.f, a.aspect);
    double wa = 0, wb = 0, ra = 0, rb = 0;
    for (int f = 0; f < 60 * 12; ++f) {
        a.step(1.f / 60.f, e); b.step(1.f / 60.f, e);
        const float ph = 0.5f - 0.5f * std::cos((float)f / 60.f * 4.4f);                    // about 1.4 s per stroke
        ta.update(a, 0, raw(ph * 1.7f, 0.f, 1.7f, 1));
        if (f > 60 * 6) {
            for (const Drop& d : a.drops) (swept(s0, s1, d.x * a.aspect, d.y, 0.f) ? wa : ra) += d.r * d.r;
            for (const Drop& d : b.drops) (swept(s0, s1, d.x * b.aspect, d.y, 0.f) ? wb : rb) += d.r * d.r;
        }
    }
    CHECK(wa < wb * 0.7);                                                                  // the wiped area carries clearly less water
    CHECK(ra > rb * 0.6);                                                                  // the rest of the glass is not affected
}

int main() { return mini::RunAll(); }
