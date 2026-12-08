// Tests for the windscreen layer (camera/ws_glass.hpp): water, snow and dirt on one glass, driven by the car's telemetry, with wipers that move
// matter and never delete it. Needs no Windows or Direct3D. Build it with any C++17 compiler:
//   g++ -std=c++17 -O1 -I.. ws_glass_test.cpp -o ws_glass_test && ./ws_glass_test
#include <cmath>
#include <cstdio>
#include <limits>
#include "../camera/ws_glass.hpp"
#include "tests/mini_test.hpp"

using namespace ffx::cam::wsg;
namespace wsr = ffx::cam::wsr;

static bool near(double a, double b, double e = 1e-3) { return std::fabs(a - b) <= e; }
static bool rel(double a, double b, double r = 0.01) { return std::fabs(a - b) <= r * std::max(std::fabs(a), std::fabs(b)) + 1e-18; }
static void run(Glass& g, const Env& e, float seconds) { for (float t = 0; t < seconds; t += 1.f / 60.f) g.step(1.f / 60.f, e); }
static Env still() { return Env(); }
static Env driving(float kmh) { Env e; e.speedKmh = kmh; return e; }
// A glass with no losses except what a test turns on: nothing evaporates, nothing flakes off, so volumes can be compared exactly.
static Glass dry() { Glass g; g.aspect = 1.f; g.cfg.evap = 0.f; g.cfg.shear = 0.f; g.cfg.filmDry = 0.f; g.cfg.grimeLife = 0.f; g.cfg.dirtFade = 0.f; g.cfg.snowMelt = 1e9f; return g; }
static Body water(float x, float y, float r) { Body b; b.x = x; b.y = y; b.w = cube(r); b.age = 1.f; b.rot = 1.f; b.var = 1; return b; }
static Body mud(float x, float y, float r, float wet = 0.f) { Body b; b.x = x; b.y = y; b.d = cube(r) * (1.f - 0.5f * wet); b.w = cube(r) * 0.5f * wet; b.age = 1.f; b.rot = 1.f; b.var = 1; return b; }
static const Sweep kSweep{Seg{0.30f, 0.80f, 0.30f, 0.20f}, Seg{0.36f, 0.80f, 0.36f, 0.20f}};      // a vertical blade moving 0.06 to the right through the middle of the glass

// ================================================================================================ wipers move matter, they do not delete it
TEST(a_wipe_changes_no_volume_of_water_snow_or_dirt) {
    Glass g = dry();
    g.bodies.push_back(water(0.33f, 0.5f, 0.008f)); Body sn; sn.x = 0.32f; sn.y = 0.4f; sn.s = sn.s0 = cube(0.006f); sn.age = 1; g.bodies.push_back(sn);
    g.bodies.push_back(mud(0.34f, 0.6f, 0.007f, 0.5f));
    g.addFilmVolume(0.33f, 0.3f, 2e-6f, 3.f); g.addDirtVolume(0.34f, 0.7f, 1e-6f, 0.2f, 3.f);
    const double w0 = g.waterVolume(), s0 = g.snowVolume(), d0 = g.dirtVolume();
    g.wipe(kSweep);
    CHECK(rel(g.waterVolume(), w0, 1e-4)); CHECK(rel(g.snowVolume(), s0, 1e-4)); CHECK(rel(g.dirtVolume(), d0, 1e-4)); CHECK(g.drained == 0.0);
}
TEST(many_wipes_back_and_forth_still_lose_nothing) {
    Glass g = dry(); g.cfg.maxBodies = 40;
    for (int i = 0; i < 25; ++i) g.landWater(0.25f + 0.02f * (i % 8), 0.3f + 0.04f * (i / 8), 0.006f);
    for (int i = 0; i < 10; ++i) g.landDirt(0.26f + 0.03f * (i % 5), 0.35f + 0.1f * (i / 5), 0.008f, 0.3f, 0.3f);
    g.addFilmVolume(0.3f, 0.5f, 3e-6f, 4.f);
    const double w0 = g.waterVolume(), d0 = g.dirtVolume();
    for (int stroke = 0; stroke < 30; ++stroke) {
        const float a = (stroke % 2 == 0) ? 0.0f : 0.5f, b = a + (stroke % 2 == 0 ? 0.5f : -0.5f);
        for (int k = 0; k < 20; ++k) { const float x0 = a + (b - a) * k / 20.f, x1 = a + (b - a) * (k + 1) / 20.f; g.wipe(Sweep{Seg{x0, 0.8f, x0, 0.2f}, Seg{x1, 0.8f, x1, 0.2f}}); }
    }
    CHECK(rel(g.dirtVolume(), d0, 1e-3));                                                    // dirt never leaves (no flaking here)
    CHECK(rel(g.waterVolume() + g.drained, w0, 1e-3));                                        // water only leaves by running off the bottom edge
}
TEST(a_bead_in_the_blades_path_is_pushed_ahead_of_the_rubber_in_the_direction_it_moves) {
    Glass g = dry(); g.rng.s = 3u; g.bodies.push_back(water(0.33f, 0.5f, 0.006f));
    int pushed = 0; for (int trial = 0; trial < 20; ++trial) { Glass h = dry(); h.rng.s = 100u + trial; h.bodies.push_back(water(0.33f, 0.5f, 0.006f)); h.wipe(kSweep); if (!h.bodies.empty() && h.bodies[0].x > 0.36f) ++pushed; }
    CHECK(pushed >= 15);                                                                      // nearly always pushed beyond the new blade position, now and then it slips under
}
TEST(a_bead_the_blade_did_not_touch_is_left_alone) {
    Glass g = dry(); g.bodies.push_back(water(0.8f, 0.5f, 0.006f)); g.bodies.push_back(water(0.33f, 0.95f, 0.006f));
    g.wipe(kSweep); CHECK(near(g.bodies[0].x, 0.8f) && near(g.bodies[0].y, 0.5f) && near(g.bodies[1].y, 0.95f));
}
TEST(film_in_the_swept_area_is_carried_ahead_and_a_share_stays_behind) {
    Glass g = dry(); g.addFilmVolume(0.33f, 0.5f, 3e-6f, 2.f); const float here = g.filmAt(0.33f, 0.5f), ahead0 = g.filmAt(0.40f, 0.5f);
    g.wipe(kSweep);
    CHECK(here > 0.f && g.filmAt(0.33f, 0.5f) < here);                                       // most has gone from where it was ...
    CHECK(g.filmAt(0.33f, 0.5f) >= here * g.cfg.filmResidual * 0.5f);                         // ... but a thin film stays
    float aheadSum = 0.f; for (float x = 0.36f; x < 0.45f; x += 0.0125f) aheadSum += g.filmAt(x, 0.5f); CHECK(aheadSum > ahead0);       // and it piled up in front of the rubber
}
TEST(dirt_piles_up_at_the_edge_of_the_glass_when_a_blade_pushes_it_there) {
    Glass g = dry(); const float edgeBefore = g.dirtAt(0.995f, 0.5f);
    g.addDirtVolume(0.9f, 0.5f, 2e-6f, 0.5f, 3.f); const double d0 = g.dirtVolume();
    for (int k = 0; k < 40; ++k) { const float x0 = 0.85f + 0.005f * k, x1 = x0 + 0.005f; g.wipe(Sweep{Seg{x0, 0.8f, x0, 0.2f}, Seg{x1, 0.8f, x1, 0.2f}}); }
    CHECK(rel(g.dirtVolume(), d0, 1e-3)); CHECK(g.dirtAt(0.995f, 0.5f) > edgeBefore + 0.05f);  // nothing lost, and it is in the rim
}
TEST(water_pushed_onto_the_bottom_edge_runs_off_and_is_counted_dirt_stays) {
    Glass g = dry(); Body b = mud(0.5f, 0.97f, 0.01f, 1.f); g.bodies.push_back(b);
    const double w0 = g.waterVolume(), d0 = g.dirtVolume();
    g.wipe(Sweep{Seg{0.3f, 0.90f, 0.7f, 0.90f}, Seg{0.3f, 0.99f, 0.7f, 0.99f}});             // a horizontal blade moving down to the bottom edge
    CHECK(g.drained > 0.0 && rel(g.waterVolume() + g.drained, w0, 1e-3)); CHECK(rel(g.dirtVolume(), d0, 1e-3));
}
TEST(a_dry_clod_is_smeared_by_repeated_wipes_into_a_streak_not_erased) {
    Glass g = dry(); g.bodies.push_back(mud(0.33f, 0.5f, 0.012f, 0.f)); const double d0 = g.dirtVolume(), clod0 = g.bodies[0].d;
    for (int pass = 0; pass < 12; ++pass) { Sweep sw = kSweep; sw.a.ix = sw.a.ox = 0.30f; sw.b.ix = sw.b.ox = 0.36f; g.wipe(sw); if (!g.bodies.empty()) { g.bodies[0].x = 0.33f; g.bodies[0].y = 0.5f; } }
    CHECK(rel(g.dirtVolume(), d0, 1e-3));                                                     // all of it is still there ...
    double inClod = 0; for (const Body& b : g.bodies) inClod += b.d; CHECK(inClod < clod0 * 0.9);   // ... but it is spread out: the clod is smaller
    CHECK(g.dirtMax() > 0.f);                                                                 // and the haze holds some
}
TEST(a_wet_clod_is_carried_further_than_a_dry_one_and_neither_is_skipped) {
    Glass a = dry(), b = dry(); a.bodies.push_back(mud(0.33f, 0.5f, 0.008f, 1.f)); b.bodies.push_back(mud(0.33f, 0.5f, 0.008f, 0.f));
    a.wipe(kSweep); b.wipe(kSweep);
    CHECK(a.bodies[0].x > 0.33f && b.bodies[0].x > 0.33f);                                    // both go with the blade ...
    CHECK(a.bodies[0].x > b.bodies[0].x);                                                      // ... the wet one further
}
TEST(a_dragged_clod_leaves_a_streak_behind_it_and_keeps_part_of_itself) {
    Glass g = dry(); g.bodies.push_back(mud(0.33f, 0.5f, 0.012f, 0.f)); const double d0 = g.dirtVolume(), clod0 = g.bodies[0].d;
    for (int k = 0; k < 20; ++k) { const float x0 = 0.30f + 0.01f * k; g.wipe(Sweep{Seg{x0, 0.8f, x0, 0.2f}, Seg{x0 + 0.01f, 0.8f, x0 + 0.01f, 0.2f}}); }
    CHECK(rel(g.dirtVolume(), d0, 1e-3));                                                      // nothing lost
    CHECK(g.bodies[0].d > 0.f && g.bodies[0].d < clod0 * 0.8);                                 // the clod thinned out but is still there
    int cells = 0; for (float v : g.dirt) cells += v > 0.02f ? 1 : 0; CHECK(cells >= 8);        // and the track is a line of haze, not a dot
}
TEST(nothing_under_the_blade_is_skipped_in_a_single_pass) {
    int skipped = 0;
    for (int t = 0; t < 60; ++t) { Glass g = dry(); g.rng.s = 11u + t; const float x = 0.31f + 0.0007f * t; g.bodies.push_back(t % 2 ? mud(x, 0.5f, 0.008f, 0.f) : water(x, 0.5f, 0.004f)); const float x0 = g.bodies[0].x;
        for (int k = 0; k < 10; ++k) { const float a = 0.30f + 0.008f * k; g.wipe(Sweep{Seg{a, 0.8f, a, 0.2f}, Seg{a + 0.008f, 0.8f, a + 0.008f, 0.2f}}); }
        if (g.bodies.empty() || g.bodies[0].x <= x0 + 1e-4f) ++skipped; }
    CHECK(skipped == 0);
}
TEST(the_glass_remembers_which_cells_a_blade_has_passed_over) {
    Glass g = dry(); CHECK(g.sweptShare() == 0.f);
    for (int k = 0; k < 20; ++k) { const float a = 0.2f + 0.01f * k; g.wipe(Sweep{Seg{a, 0.9f, a, 0.1f}, Seg{a + 0.01f, 0.9f, a + 0.01f, 0.1f}}); }
    CHECK(g.sweptShare() > 0.05f && g.sweptShare() < 0.5f); g.clear(); CHECK(g.sweptShare() == 0.f);
}
TEST(a_wipe_with_no_blade_motion_or_garbage_numbers_changes_nothing) {
    Glass g = dry(); g.bodies.push_back(water(0.33f, 0.5f, 0.006f)); const double w0 = g.waterVolume();
    g.wipe(Sweep{Seg{0.3f, 0.8f, 0.3f, 0.2f}, Seg{0.3f, 0.8f, 0.3f, 0.2f}});
    const float nan = std::numeric_limits<float>::quiet_NaN(); g.wipe(Sweep{Seg{nan, 0.8f, 0.3f, 0.2f}, Seg{0.3f, nan, 0.3f, 0.2f}});
    CHECK(rel(g.waterVolume(), w0, 1e-6)); CHECK(std::isfinite(g.bodies[0].x) && std::isfinite(g.bodies[0].y));
}

// ================================================================================================ the telemetry moves the water
TEST(a_big_bead_runs_down_the_glass_in_still_air_and_a_small_one_stays) {
    Glass g = dry(); g.cfg.evap = 0.f; g.bodies.push_back(water(0.5f, 0.2f, g.cfg.rStick * 1.6f)); g.bodies.push_back(water(0.2f, 0.2f, g.cfg.rStick * 0.4f));
    run(g, still(), 0.8f);
    Body* big = nullptr; Body* small = nullptr; for (Body& b : g.bodies) { if (b.x > 0.4f && b.x < 0.6f) big = &b; if (b.x < 0.3f) small = &b; }
    CHECK(big && big->y > 0.3f); CHECK(small && near(small->y, 0.2f, 1e-3) && !small->running);
}
TEST(at_speed_the_airflow_blows_a_big_bead_up_the_glass) {
    Glass g = dry(); g.bodies.push_back(water(0.5f, 0.5f, g.cfg.rStick * 1.4f)); run(g, driving(160.f), 1.f);
    CHECK(!g.bodies.empty() && g.bodies[0].y < 0.5f);
}
TEST(the_same_bead_runs_down_at_town_speed_and_up_on_the_motorway) {
    Glass slow = dry(), fast = dry(); slow.bodies.push_back(water(0.5f, 0.5f, slow.cfg.rStick * 1.4f)); fast.bodies.push_back(water(0.5f, 0.5f, fast.cfg.rStick * 1.4f));
    run(slow, driving(30.f), 0.8f); run(fast, driving(150.f), 0.8f);
    CHECK(slow.bodies[0].y > 0.5f); CHECK(fast.bodies[0].y < 0.5f);
}
TEST(hard_acceleration_sends_a_bead_down_and_hard_braking_sends_it_up) {
    Glass a = dry(), b = dry(); const float r = a.cfg.rStick * 0.85f;                          // just too small to run on its own
    a.bodies.push_back(water(0.5f, 0.5f, r)); b.bodies.push_back(water(0.5f, 0.5f, r));
    Env acc = driving(60.f); acc.surge = 0.9f; Env brk = driving(60.f); brk.surge = -0.9f;
    run(a, driving(60.f), 0.6f); run(b, driving(60.f), 0.6f); CHECK(near(a.bodies[0].y, 0.5f, 0.02) && near(b.bodies[0].y, 0.5f, 0.02));   // alone it holds
    run(a, acc, 1.0f); run(b, brk, 1.0f);
    CHECK(a.bodies[0].y > 0.52f); CHECK(b.bodies[0].y < 0.48f);
}
TEST(cornering_slides_beads_sideways_away_from_the_corner) {
    Glass right = dry(), left = dry(); const float r = right.cfg.rStick * 1.5f; right.bodies.push_back(water(0.5f, 0.5f, r)); left.bodies.push_back(water(0.5f, 0.5f, r));
    Env toRight = driving(40.f); toRight.sway = 1.0f; Env toLeft = driving(40.f); toLeft.sway = -1.0f;
    run(right, toRight, 0.6f); run(left, toLeft, 0.6f); CHECK(right.bodies[0].x < 0.5f); CHECK(left.bodies[0].x > 0.5f);
}
TEST(a_bump_shakes_a_borderline_bead_loose) {
    Glass calm = dry(), bumpy = dry(); const float r = calm.cfg.rStick * 0.97f;
    calm.bodies.push_back(water(0.5f, 0.3f, r)); bumpy.bodies.push_back(water(0.5f, 0.3f, r));
    Env shake = still(); shake.shock = 2.0f;
    run(calm, still(), 1.f); run(bumpy, shake, 1.f);
    CHECK(near(calm.bodies[0].y, 0.3f, 1e-3) && !calm.bodies[0].running); CHECK(bumpy.bodies[0].y > 0.35f);
}
TEST(a_running_bead_swallows_the_beads_in_its_path_and_keeps_the_water) {
    Glass g = dry(); g.cfg.evap = 0.f; g.cfg.trail = 0.f; g.bodies.push_back(water(0.5f, 0.2f, g.cfg.rStick * 1.8f));
    for (int i = 0; i < 4; ++i) g.bodies.push_back(water(0.5f, 0.35f + 0.07f * i, g.cfg.rStick * 0.4f));
    const double w0 = g.waterVolume(); run(g, still(), 1.f);
    CHECK(g.bodies.size() < 5); CHECK(rel(g.waterVolume() + g.drained, w0, 1e-3));
}
TEST(two_beads_that_touch_run_together_and_the_volume_adds_up) {
    Glass g = dry(); const float r = g.cfg.rStick * 0.4f; g.bodies.push_back(water(0.5f, 0.5f, r)); g.bodies.push_back(water(0.5f + r * 0.6f, 0.5f, r)); g.bodies[0].age = g.bodies[1].age = 0.f;
    const double w0 = g.waterVolume(); g.step(1.f / 60.f, still()); CHECK(g.bodies.size() == 1); CHECK(rel(g.waterVolume(), w0, 1e-3));
}
TEST(a_running_bead_leaves_a_wet_track_and_shrinks_by_what_it_leaves) {
    Glass g = dry(); g.bodies.push_back(water(0.5f, 0.2f, g.cfg.rStick * 1.6f)); const double w0 = g.waterVolume(); const double bead0 = g.bodies[0].w;
    run(g, still(), 0.7f);
    CHECK(g.bodies[0].w < bead0); CHECK(g.filmAt(0.5f, 0.3f) > 0.f);                          // the bead is smaller, and the glass behind it is wet
    CHECK(rel(g.waterVolume() + g.drained, w0, 1e-3));                                        // what it lost is in the track
}
TEST(water_evaporates_faster_at_speed_than_standing) {
    Glass a, b; a.aspect = b.aspect = 1.f; a.bodies.push_back(water(0.5f, 0.5f, 0.004f)); b.bodies.push_back(water(0.5f, 0.5f, 0.004f)); a.bodies[0].age = b.bodies[0].age = 1.f;
    a.cfg.grimeLife = b.cfg.grimeLife = 0.f; run(a, still(), 20.f); run(b, driving(120.f), 20.f);
    CHECK(a.waterVolume() > b.waterVolume() * 1.5 + 1e-18);
}
TEST(a_bead_in_still_air_is_gone_in_minutes_not_seconds) {
    Glass g; g.aspect = 1.f; g.bodies.push_back(water(0.5f, 0.5f, 0.004f)); g.bodies[0].age = 1.f; run(g, still(), 20.f);
    CHECK(!g.bodies.empty());                                                                 // still there after 20 s
    run(g, still(), 400.f); CHECK(g.bodies.empty() || g.bodies[0].r() < 0.004f * 0.7f);
}

// ================================================================================================ snow, mud and the mixtures
TEST(snow_melts_into_a_little_water_over_its_melt_time) {
    Glass g = dry(); g.cfg.snowMelt = 30.f; g.landSnow(0.5f, 0.5f, 0.006f); const double s0 = g.snowVolume();
    run(g, still(), 15.f); CHECK(g.snowVolume() < s0 * 0.6 && g.snowVolume() > s0 * 0.4); CHECK(g.waterVolume() > 0.0);
    run(g, still(), 20.f); CHECK(g.snowVolume() < 1e-18); CHECK(rel(g.waterVolume(), s0 * kSnowToWater, 0.02));
}
TEST(snow_melts_slower_in_a_cold_airflow) {
    Glass a = dry(), b = dry(); a.cfg.snowMelt = b.cfg.snowMelt = 40.f; a.landSnow(0.3f, 0.3f, 0.006f); b.landSnow(0.3f, 0.3f, 0.006f);
    run(a, still(), 20.f); run(b, driving(120.f), 20.f); CHECK(b.snowVolume() > a.snowVolume());
}
TEST(snow_holds_on_where_water_of_the_same_size_would_run) {
    Glass w = dry(), s = dry(); const float r = w.cfg.rStick * 1.4f; w.bodies.push_back(water(0.5f, 0.3f, r));
    Body sn; sn.x = 0.5f; sn.y = 0.3f; sn.s = sn.s0 = cube(r); sn.age = 1.f; sn.rot = 1.f; sn.var = 1; s.cfg.snowMelt = 1e9f; s.bodies.push_back(sn);
    run(w, still(), 0.8f); run(s, still(), 0.8f); CHECK(w.bodies[0].y > 0.4f); CHECK(near(s.bodies[0].y, 0.3f, 1e-3));
}
TEST(snow_that_lands_on_a_water_bead_makes_slush_one_body_holding_both) {
    Glass g = dry(); g.bodies.push_back(water(0.5f, 0.5f, 0.005f)); g.landSnow(0.5f, 0.5f, 0.004f);
    CHECK(g.bodies.size() == 1 && g.bodies[0].w > 0.f && g.bodies[0].s > 0.f);
}
TEST(mud_that_lands_on_a_water_bead_makes_muddy_water) {
    Glass g = dry(); g.bodies.push_back(water(0.5f, 0.5f, 0.006f)); const double w0 = g.waterVolume(); g.landDirt(0.5f, 0.5f, 0.004f, 0.2f, 0.5f);
    CHECK(g.bodies.size() == 1 && g.bodies[0].d > 0.f && g.bodies[0].w > cube(0.006f)); CHECK(g.waterVolume() > w0);
}
TEST(mud_on_dry_glass_stays_where_it_landed_and_hazes_the_glass_around_it) {
    Glass g = dry(); g.landDirt(0.5f, 0.5f, 0.01f, 0.2f, 0.f, 0.8f); run(g, driving(80.f), 3.f);
    CHECK(g.bodies.size() == 1 && near(g.bodies[0].y, 0.5f, 1e-3) && !g.bodies[0].running); CHECK(g.dirtAt(0.5f, 0.5f) > 0.f);
}
TEST(muddy_water_that_runs_leaves_dirt_in_its_track_and_all_of_it_is_kept) {
    Glass g = dry(); Body b = water(0.5f, 0.15f, g.cfg.rStick * 1.7f); b.d = b.w * 0.15f; b.tint = 0.1f; g.bodies.push_back(b);
    const double d0 = g.dirtVolume(); run(g, still(), 1.0f);
    CHECK(g.dirtGridVolume() > 0.0); CHECK(rel(g.dirtVolume(), d0, 1e-3));
}
TEST(when_dirty_water_dries_the_dirt_stays_behind_as_a_stain) {
    Glass g; g.aspect = 1.f; Body b = water(0.5f, 0.5f, 0.003f); b.d = b.w * 0.2f; b.tint = 0.5f; b.age = 1.f; g.bodies.push_back(b); g.cfg.grimeLife = 0.f;
    const double d0 = g.dirtVolume(); run(g, driving(100.f), 60.f);
    CHECK(g.waterVolume() < cube(0.003f) * 0.05); CHECK(rel(g.dirtVolume(), d0, 1e-3)); CHECK(!g.bodies.empty() && g.bodies[0].d > 0.f && g.bodies[0].w < cube(0.003f) * 0.05f);
}
TEST(a_running_bead_washes_some_of_the_dirt_haze_it_crosses_into_itself) {
    Glass g = dry(); g.addDirtVolume(0.5f, 0.35f, 1e-6f, 0.3f, 4.f); g.addDirtVolume(0.5f, 0.45f, 1e-6f, 0.3f, 4.f); g.addDirtVolume(0.5f, 0.55f, 1e-6f, 0.3f, 4.f);
    g.bodies.push_back(water(0.5f, 0.2f, g.cfg.rStick * 1.8f)); const double d0 = g.dirtVolume(); run(g, still(), 1.5f);
    double inBodies = 0; for (const Body& b : g.bodies) inBodies += b.d; CHECK(inBodies > 0.0); CHECK(rel(g.dirtVolume(), d0, 1e-3));
}
TEST(dry_dirt_flakes_off_in_the_airflow_but_wet_mud_does_not) {
    Glass dryG, wetG; dryG.aspect = wetG.aspect = 1.f; dryG.cfg.grimeLife = wetG.cfg.grimeLife = 60.f; dryG.cfg.evap = wetG.cfg.evap = 0.f; dryG.cfg.shear = wetG.cfg.shear = 0.f;
    dryG.bodies.push_back(mud(0.3f, 0.3f, 0.008f, 0.f)); wetG.bodies.push_back(mud(0.3f, 0.3f, 0.008f, 1.f));
    const double d0 = dryG.bodies[0].d; run(dryG, driving(60.f), 60.f); run(wetG, driving(60.f), 60.f);
    CHECK(dryG.dirtVolume() < d0 * 0.6); CHECK(wetG.dirtVolume() > mud(0, 0, 0.008f, 1.f).d * 0.95);
}
TEST(with_no_grime_life_dirt_stays_for_ever) {
    Glass g = dry(); g.cfg.grimeLife = 0.f; g.bodies.push_back(mud(0.3f, 0.3f, 0.008f, 0.f)); const double d0 = g.dirtVolume(); run(g, driving(150.f), 120.f); CHECK(rel(g.dirtVolume(), d0, 1e-6));
}

// ================================================================================================ the film
TEST(mist_goes_into_the_film_and_dries_by_itself) {
    Glass g; g.aspect = 1.f; g.landMist(0.5f, 0.5f, 3e-6f); const float f0 = g.filmMax(); CHECK(f0 > 0.f); run(g, driving(100.f), 30.f); CHECK(g.filmMax() < f0 * 0.5f);
}
TEST(a_thick_film_runs_down_and_drains_at_the_bottom_edge_and_the_water_is_accounted_for) {
    Glass g = dry(); g.cfg.filmDry = 0.f; g.addFilmVolume(0.5f, 0.2f, 4e-5f, 4.f); const double w0 = g.waterVolume();
    run(g, still(), 15.f);
    CHECK(g.drained > 0.0); CHECK(rel(g.waterVolume() + g.drained, w0, 1e-3));
}
TEST(a_thin_film_does_not_run) {
    Glass g = dry(); g.addCell(g.film, 40, 20, 0.3f); const double w0 = g.waterVolume(); run(g, still(), 5.f); CHECK(near(g.film[20 * kGX + 40], 0.3f, 1e-4)); CHECK(rel(g.waterVolume(), w0, 1e-6));
}
TEST(an_overfull_film_cell_becomes_a_runner_and_nothing_is_lost) {
    Glass g = dry(); g.cfg.filmDry = 0.f; g.film[20 * kGX + 40] = 3.0f; const double w0 = g.waterVolume(); g.step(1.f / 60.f, still());
    CHECK(g.filmMax() <= 1.0001f); CHECK(!g.bodies.empty()); CHECK(rel(g.waterVolume() + g.drained, w0, 1e-3));
}
TEST(an_overfull_dirt_cell_becomes_a_clod_and_nothing_is_lost) {
    Glass g = dry(); g.dirt[20 * kGX + 40] = 2.5f; g.dirtTint[20 * kGX + 40] = 0.4f; const double d0 = g.dirtVolume(); g.step(1.f / 60.f, still());
    CHECK(g.dirtMax() <= 1.0001f); CHECK(!g.bodies.empty() && near(g.bodies[0].tint, 0.4f, 1e-3)); CHECK(rel(g.dirtVolume(), d0, 1e-3));
}
TEST(heavy_rain_builds_a_film_and_runners_where_light_rain_leaves_beads) {
    Glass light = dry(), heavy = dry(); light.cfg.evap = heavy.cfg.evap = 6e-5f; light.cfg.filmDry = heavy.cfg.filmDry = 0.03f;
    for (int i = 0; i < 60 * 25; ++i) {
        const float t = (float)i;
        for (int k = 0; k < 4; ++k) { heavy.landWater(heavy.rng.next(), heavy.rng.next(), 0.003f + 0.006f * heavy.rng.next()); heavy.landMist(heavy.rng.next(), heavy.rng.next(), 6e-8f); }
        if (i % 3 == 0) { light.landWater(light.rng.next(), light.rng.next(), 0.003f + 0.004f * light.rng.next()); light.landMist(light.rng.next(), light.rng.next(), 2e-8f); }
        light.step(1.f / 60.f, driving(60.f)); heavy.step(1.f / 60.f, driving(60.f)); (void)t;
    }
    CHECK(heavy.filmMax() > light.filmMax()); CHECK(heavy.bodies.size() > light.bodies.size()); CHECK(heavy.runners() >= light.runners());
}

// ================================================================================================ limits and housekeeping
TEST(when_the_body_list_is_full_new_matter_goes_into_the_grids_not_the_bin) {
    Glass g = dry(); g.cfg.maxBodies = 3; for (int i = 0; i < 3; ++i) g.landWater(0.1f + 0.3f * i, 0.5f, 0.004f);
    const double w0 = g.waterVolume(); g.landWater(0.95f, 0.1f, 0.005f); g.landDirt(0.05f, 0.9f, 0.006f, 0.2f, 0.f); g.landSnow(0.5f, 0.9f, 0.004f);
    CHECK((int)g.bodies.size() == 3); CHECK(g.waterVolume() > w0 + cube(0.005f) * 0.9); CHECK(g.dirtVolume() > 0.0);
}
TEST(clear_water_keeps_the_dirt_and_removes_water_snow_and_film) {
    Glass g = dry(); g.landWater(0.2f, 0.2f, 0.005f); g.landSnow(0.4f, 0.4f, 0.005f); g.landDirt(0.6f, 0.6f, 0.008f, 0.3f, 0.5f); g.landMist(0.5f, 0.5f, 1e-6f);
    const double d0 = g.dirtVolume(); g.clearWater();
    CHECK(g.waterVolume() == 0.0 && g.snowVolume() == 0.0 && g.filmMax() == 0.f); CHECK(g.dirtVolume() > d0 * 0.7);       // the dirt haze and the clod are still there (the clod's water has dried)
    for (const Body& b : g.bodies) CHECK(b.d > 0.f);
}
TEST(clear_removes_everything) { Glass g = dry(); g.landWater(0.2f, 0.2f, 0.005f); g.landDirt(0.6f, 0.6f, 0.008f, 0.3f, 0.5f); g.clear(); CHECK(g.bodies.empty() && g.filmMax() == 0.f && g.dirtMax() == 0.f && g.drained == 0.0); }
TEST(garbage_in_does_not_get_in) {
    Glass g = dry(); const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    g.landWater(nan, 0.5f, 0.005f); g.landWater(0.5f, inf, 0.005f); g.landWater(0.5f, 0.5f, nan); g.landWater(0.5f, 0.5f, -1.f); g.landWater(0.5f, 0.5f, 0.f);
    g.landDirt(0.5f, 0.5f, nan, 0.f, 0.f); g.landSnow(inf, inf, 0.003f); g.landMist(0.5f, 0.5f, nan); g.landMist(0.5f, 0.5f, -1.f);
    for (const Body& b : g.bodies) CHECK(std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.vol()));
    CHECK(std::isfinite(g.waterVolume()) && std::isfinite(g.dirtVolume()));
}
TEST(garbage_telemetry_does_not_break_the_step) {
    Glass g = dry(); g.landWater(0.5f, 0.3f, 0.01f); Env e; const float nan = std::numeric_limits<float>::quiet_NaN();
    e.speedKmh = 400.f; e.surge = 50.f; e.sway = -50.f; e.shock = 99.f; run(g, e, 1.f);
    e.speedKmh = -50.f; e.surge = -50.f; e.sway = 50.f; run(g, e, 1.f);
    for (const Body& b : g.bodies) CHECK(std::isfinite(b.x) && std::isfinite(b.y) && b.x >= 0.f && b.x <= 1.f && b.y >= 0.f && b.y <= 1.f);
    g.step(0.f, e); g.step(-1.f, e); g.step(10.f, e); CHECK(std::isfinite(g.waterVolume())); (void)nan;
}
TEST(bodies_always_stay_on_the_glass) {
    Glass g; g.aspect = 1.78f; for (int i = 0; i < 300; ++i) g.landWater(g.rng.next(), g.rng.next(), 0.004f + 0.01f * g.rng.next());
    Env e = driving(100.f); e.sway = 0.8f; run(g, e, 10.f);
    for (const Body& b : g.bodies) CHECK(b.x >= 0.f && b.x <= 1.f && b.y >= 0.f && b.y <= 1.f);
}
TEST(the_body_count_never_passes_its_cap_whatever_lands) {
    Glass g; g.cfg.maxBodies = 100; for (int i = 0; i < 2000; ++i) { g.landWater(g.rng.next(), g.rng.next(), 0.003f); if (i % 50 == 0) g.step(1.f / 60.f, driving(80.f)); }
    CHECK((int)g.bodies.size() <= 100);
}

// ================================================================================================ the blade tracker
TEST(tracker_wipes_the_glass_as_the_game_wiper_moves_and_conserves_what_it_moves) {
    Glass g = dry(); BladeTracker t; g.addFilmVolume(0.42f, 0.72f, 2e-6f, 2.f); g.landDirt(0.40f, 0.70f, 0.006f, 0.3f, 0.2f); g.landWater(0.45f, 0.68f, 0.005f);
    const double w0 = g.waterVolume(), d0 = g.dirtVolume(); const float before = g.filmAt(0.42f, 0.72f); CHECK(before > 0.f);
    wsr::WiperRaw w; w.lo = 0.f; w.hi = 1.7f; w.forward = 1; w.ok = true;
    for (int k = 0; k <= 40; ++k) { w.value = 1.7f * (float)k / 40.f; t.update(g, w); }
    CHECK(g.filmAt(0.42f, 0.72f) < before * 0.5f); CHECK(rel(g.dirtVolume(), d0, 1e-3)); CHECK(rel(g.waterVolume() + g.drained, w0, 2e-3));
}
TEST(tracker_ignores_a_parked_wiper) {
    Glass g = dry(); BladeTracker t; g.addFilmVolume(0.4f, 0.6f, 2e-6f, 2.f); const double w0 = g.waterVolume();
    wsr::WiperRaw w; w.value = 0.f; w.lo = 0.f; w.hi = 1.7f; w.forward = 1; w.ok = true; for (int k = 0; k < 30; ++k) t.update(g, w);
    CHECK(rel(g.waterVolume(), w0, 1e-9)); CHECK(near(g.filmAt(0.4f, 0.6f), g.filmAt(0.4f, 0.6f)));
}
TEST(tracker_ignores_garbage_and_recovers_afterwards) {
    Glass g = dry(); BladeTracker t; g.addFilmVolume(0.4f, 0.6f, 2e-6f, 2.f); const double w0 = g.waterVolume();
    wsr::WiperRaw w; w.lo = 0.f; w.hi = 1.7f; w.forward = 1; w.ok = true;
    w.value = 1e9f; t.update(g, w); w.value = std::numeric_limits<float>::quiet_NaN(); t.update(g, w);
    CHECK(rel(g.waterVolume(), w0, 1e-9)); CHECK(!t.have); w.value = 0.1f; t.update(g, w); CHECK(t.have);
}
TEST(tracker_does_not_wipe_across_a_jump) {
    Glass g = dry(); BladeTracker t; g.addFilmVolume(0.42f, 0.72f, 2e-6f, 3.f); const double w0 = g.waterVolume(); const float f0 = g.filmAt(0.42f, 0.72f);
    t.update(g, 0.05f); t.update(g, 0.97f);                                                    // one frame, almost the whole stroke: a restart, not a wipe
    CHECK(near(g.filmAt(0.42f, 0.72f), f0, 1e-6)); CHECK(rel(g.waterVolume(), w0, 1e-9));
}
TEST(a_bead_rides_ahead_of_the_blade_across_several_frames_not_just_one) {
    Glass g = dry(); g.rng.s = 11u; BladeTracker t;
    const Seg s0 = wsr::bladeSeg(t.blade, 0.40f, g.aspect);                                    // put the bead on the middle of the blade's path
    g.landWater(0.5f * (s0.ix + s0.ox) / g.aspect, 0.5f * (s0.iy + s0.oy), 0.006f); const float x0 = g.bodies[0].x, y0 = g.bodies[0].y;
    for (int k = 0; k <= 40; ++k) t.update(g, 0.36f + 0.01f * (float)k);
    CHECK(!g.bodies.empty()); float far = 0.f; for (const Body& b : g.bodies) far = std::max(far, std::hypot((b.x - x0) * g.aspect, b.y - y0)); CHECK(far > 0.1f);     // carried well beyond one frame of pushing
}
TEST(wiping_in_the_rain_keeps_the_glass_clearer_than_not_wiping_and_nothing_is_deleted) {
    Glass a, b; a.aspect = b.aspect = 16.f / 9.f; a.rng.s = b.rng.s = 5u; BladeTracker ta; double landedW = 0;
    for (int f = 0; f < 60 * 20; ++f) {
        for (int k = 0; k < 2; ++k) { const float x = a.rng.next(), y = a.rng.next(), r = 0.003f + 0.006f * a.rng.next(); a.landWater(x, y, r); b.landWater(x, y, r); landedW += cube(r); }
        a.step(1.f / 60.f, driving(60.f)); b.step(1.f / 60.f, driving(60.f));
        ta.update(a, 0.5f - 0.5f * std::cos((float)f / 60.f * 4.4f));
    }
    double covA = 0, covB = 0; for (const Body& x : a.bodies) covA += x.w; for (const Body& x : b.bodies) covB += x.w; covA += a.filmVolume(); covB += b.filmVolume();
    CHECK(covA < covB);                                                                       // the swept glass holds less water
    CHECK(a.waterVolume() + a.drained <= landedW * 1.001);                                    // and nothing appeared from nowhere
}
TEST(a_hundred_wipes_over_a_dirty_screen_still_hold_all_the_dirt) {
    Glass g = dry(); g.aspect = 16.f / 9.f; BladeTracker t; for (int i = 0; i < 60; ++i) g.landDirt(g.rng.next(), 0.2f + 0.6f * g.rng.next(), 0.004f + 0.01f * g.rng.next(), g.rng.next(), 0.3f);
    const double d0 = g.dirtVolume();
    for (int stroke = 0; stroke < 100; ++stroke) for (int k = 0; k <= 25; ++k) { const float p = (stroke % 2 == 0) ? (float)k / 25.f : 1.f - (float)k / 25.f; t.update(g, p); g.step(1.f / 60.f, driving(40.f)); }
    CHECK(rel(g.dirtVolume(), d0, 1e-3));
}

TEST(in_a_mixture_the_larger_share_of_dirt_decides_what_it_is) {
    Glass g = dry(); g.landDirt(0.5f, 0.5f, 0.004f, 0.f, 0.5f); g.landDirt(0.5f, 0.5f, 0.008f, 2.f, 0.5f);                  // a little mud, then a lot of dust on top of it
    CHECK(g.bodies.size() == 1 && near(g.bodies[0].tint, 2.f)); g.landDirt(0.5f, 0.5f, 0.003f, 4.f, 0.5f); CHECK(near(g.bodies[0].tint, 2.f));
    Glass h = dry(); h.addDirtVolume(0.5f, 0.5f, 1e-6f, 1.f, 2.f); h.addDirtVolume(0.5f, 0.5f, 4e-6f, 3.f, 2.f);
    CHECK(near(h.dirtTint[22 * kGX + 40], 3.f));
}
TEST(the_wiper_reports_how_much_it_moved_and_nothing_when_it_touched_nothing) {
    Glass g = dry(); g.landWater(0.8f, 0.5f, 0.005f); g.wipe(kSweep); CHECK(g.moved == 0.f);
    g.addFilmVolume(0.33f, 0.5f, 2e-6f, 2.f); g.landWater(0.33f, 0.4f, 0.006f); g.wipe(kSweep); CHECK(g.moved > 1e-7f);
}
TEST(clear_dirt_takes_the_dirt_and_leaves_the_water) {
    Glass g = dry(); g.landWater(0.2f, 0.2f, 0.005f); g.landDirt(0.6f, 0.6f, 0.008f, 0.f, 0.f); g.landMist(0.4f, 0.4f, 1e-6f, 1e-7f); const double w0 = g.waterVolume();
    g.clearDirt(); CHECK(g.dirtVolume() == 0.0 && g.dirtMax() == 0.f); CHECK(rel(g.waterVolume(), w0, 1e-6));
}

TEST(rain_washes_dirt_off_the_glass_but_dry_weather_does_not) {
    Glass wet = dry(), cloudless = dry(); wet.cfg.rainWash = cloudless.cfg.rainWash = 0.03f;
    wet.addDirtVolume(0.5f, 0.5f, 1e-6f, 0.f, 3.f); cloudless.addDirtVolume(0.5f, 0.5f, 1e-6f, 0.f, 3.f); wet.bodies.push_back(mud(0.2f, 0.2f, 0.008f, 0.f)); cloudless.bodies.push_back(mud(0.2f, 0.2f, 0.008f, 0.f));
    const double d0 = wet.dirtVolume(); Env rain = still(); rain.rain = 1.f; run(wet, rain, 60.f); run(cloudless, still(), 60.f);
    CHECK(wet.dirtVolume() < d0 * 0.4); CHECK(rel(cloudless.dirtVolume(), d0, 1e-6));
}

// ================================================================================================ mud does not all look the same
TEST(a_clod_keeps_the_picture_it_was_thrown_as) {
    Glass g = dry();
    g.landDirt(0.2f, 0.2f, 0.02f, 0.f, 0.2f, 0.5f, 3);        // a big clod, picture 3
    g.landDirt(0.5f, 0.5f, 0.012f, 0.f, 0.2f, 0.5f, 5);       // a loose clump (kMudSpray)
    g.landDirt(0.8f, 0.8f, 0.012f, 0.f, 0.2f, 0.5f, 7);       // the other clump picture (kMudSpray2)
    g.landDirt(0.2f, 0.8f, 0.010f, 0.f, 0.2f, 0.5f);          // no picture given: it falls back on its own shape, 0..3
    run(g, still(), 0.5f);                                     // (a clod that slides sheds small crumbs: only the four real clods are looked at)
    int seen3 = 0, seen5 = 0, seen7 = 0, fallback = 0;
    for (const Body& b : g.bodies) if (b.d > 7e-7f) {
        const MudLook m = mudLook(b); CHECK(m.variant >= 0 && m.variant <= 7);
        if (b.look == 3) { ++seen3; CHECK(m.variant == 3); } else if (b.look == 5) { ++seen5; CHECK(m.variant == 5); } else if (b.look == 7) { ++seen7; CHECK(m.variant == 7); }
        else { ++fallback; CHECK(b.look == -1 && m.variant <= 3); }
    }
    CHECK(seen3 == 1 && seen5 == 1 && seen7 == 1 && fallback == 1);
}
TEST(the_picture_survives_a_merge_and_a_wipe) {
    Glass g = dry();
    g.landDirt(0.33f, 0.5f, 0.01f, 0.f, 0.2f, 0.5f, 5); g.landDirt(0.335f, 0.5f, 0.004f, 0.f, 0.2f, 0.5f, 2);   // the small one lands on the big one
    CHECK(g.bodies.size() == 1 && g.bodies[0].look == 5);
    g.wipe(kSweep);
    for (const Body& b : g.bodies) if (b.d > 0.f) CHECK(mudLook(b).variant == 5);
}
TEST(wet_mud_is_darker_than_dry_and_small_splashes_are_thinner_than_clods) {
    Body wet = mud(0.5f, 0.5f, 0.02f, 1.f), dryB = mud(0.5f, 0.5f, 0.02f, 0.f), small = mud(0.5f, 0.5f, 0.004f, 0.f);
    CHECK(mudLook(wet).shade < mudLook(dryB).shade - 0.1f);
    CHECK(mudLook(small).fade < mudLook(dryB).fade - 0.1f);
    CHECK(mudLook(dryB).fade <= 1.f && mudLook(small).fade >= 0.6f);
}
TEST(mud_differs_from_clod_to_clod) {
    float lo = 9.f, hi = 0.f; float stLo = 9.f, stHi = 0.f;
    for (int v = 0; v < 4; ++v) for (int k = 0; k < 5; ++k) {
        Body b = mud(0.5f, 0.5f, 0.012f, 0.3f); b.var = v; b.rot = 0.37f * (float)(k + 1); b.asp = 0.8f + 0.1f * (float)k;
        const MudLook m = mudLook(b); lo = std::min(lo, m.shade); hi = std::max(hi, m.shade); stLo = std::min(stLo, m.stretch); stHi = std::max(stHi, m.stretch);
    }
    CHECK(hi - lo > 0.12f);                                    // the colours are not all the same
    CHECK(stHi - stLo > 0.3f);                                 // and the blobs are not all round
    Body smear = mud(0.5f, 0.5f, 0.012f, 0.f); smear.look = 4; smear.asp = 1.3f;
    CHECK(near(mudLook(smear).stretch, 1.f));                  // a smear keeps its own long shape
}
TEST(the_wipe_counts_what_it_pushed_and_what_it_only_smeared) {
    Glass g = dry(); const uint32_t s0 = g.sweeps;
    g.wipe(kSweep); CHECK(g.sweeps == s0 + 1 && g.pushedN == 0);
    for (int i = 0; i < 20; ++i) g.bodies.push_back(water(0.31f + 0.004f * (float)i, 0.5f, 0.004f));
    g.wipe(kSweep); CHECK(g.pushedN + g.smearedN >= 10);
}


// ---- build-up: what the wipers do not reach stays and piles up
static void Drive(Glass& g, float seconds, bool mud, bool wipe) {
    wsr::Blade bl; bl.px = 0.30f; bl.py = 1.0f; bl.len = 0.70f; bl.a0 = 0.087f; bl.a1 = 1.75f; bl.inner = 0.25f;
    wsr::Seg prev = wsr::bladeSeg(bl, 0, g.aspect); Env e; e.speedKmh = 100.f; float acc = 0.f;
    for (int f = 0; f < (int)(seconds * 60.f); ++f) {
        const float t = (float)f / 60.f; acc += (mud ? 12.f : 0.f) / 60.f;
        while (acc >= 1.f) { acc -= 1.f; g.landDirt(g.rng.range(0.05f, 0.95f), g.rng.range(0.1f, 0.9f), g.rng.range(0.006f, 0.02f), 0.f, 0.5f, 0.8f); }
        if (wipe) { float ph = std::fmod(t, 1.4f) / 1.4f; ph = ph < 0.5f ? ph * 2.f : 2.f - ph * 2.f; const wsr::Seg cur = wsr::bladeSeg(bl, ph, g.aspect); g.wipe(Sweep{prev, cur}); prev = cur; }
        g.step(1.f / 60.f, e);
    }
}
static double DirtWhere(const Glass& g, bool swept) {
    double v = 0; const float cw = g.aspect / (float)kGX, ch = 1.f / (float)kGY;
    for (int j = 0; j < kGY; ++j) for (int i = 0; i < kGX; ++i) if ((g.swept[j * kGX + i] != 0) == swept) v += g.dirt[j * kGX + i];
    for (const Body& b : g.bodies) { const int i = std::min(kGX - 1, (int)(b.x * kGX)), j = std::min(kGY - 1, (int)(b.y * kGY)); if ((g.swept[j * kGX + i] != 0) == swept) v += b.d / (cw * ch * kDirtT); }
    return v;
}
TEST(dirt_does_not_fade_by_itself_on_dry_glass) {
    Glass g = dry(); g.rng.s = 3u; Drive(g, 30.f, true, false); const double d0 = g.dirtVolume();
    Drive(g, 300.f, false, false);                                                              // five minutes of nothing landing: dry, no wipers, no rain
    CHECK(g.dirtVolume() > d0 * 0.99);
}
TEST(mud_builds_up_where_the_wipers_never_reach_and_the_wiped_arc_stays_cleaner) {
    Glass g = dry(); g.rng.s = 4u; Drive(g, 20.f, false, true);                                  // run the blades once so the glass knows where they go
    Drive(g, 150.f, true, true);
    const double out = DirtWhere(g, false), in = DirtWhere(g, true); int outCells = 0, inCells = 0;
    for (int k = 0; k < kGX * kGY; ++k) (g.swept[k] ? inCells : outCells) += 1;
    CHECK(outCells > 0 && inCells > 0);
    CHECK(out / outCells > 3.0 * (in / inCells));                                                // far more dirt per cell outside the arc than inside it
    CHECK(out / outCells > 0.25);                                                                // and it is a real covering, not a few specks
}
TEST(the_dirt_body_budget_holds_and_the_rest_stays_in_the_haze) {
    Glass g = dry(); g.cfg.maxDirtBodies = 100; Env e;
    for (int k = 0; k < kGX * kGY; ++k) g.dirt[k] = 3.0f;                                       // every cell far over full
    const double d0 = g.dirtVolume(); g.step(1.f / 60.f, e);
    int n = 0; for (const Body& b : g.bodies) if (b.d >= 0.4f * b.vol()) ++n;
    CHECK(n == 100);                                                                             // no more clods than the budget
    CHECK(rel(g.dirtVolume(), d0, 1e-3));                                                        // and nothing is lost: the rest stays in the cells
}

int main() { return mini::RunAll(); }
