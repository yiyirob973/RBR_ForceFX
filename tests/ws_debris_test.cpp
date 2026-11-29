// Tests for how wipers move dirt (camera/ws_debris.hpp): lumps are pushed, merged and piled up, the film is carried along, and nothing is lost on the way.
// Build it with any C++17 compiler:
//   g++ -std=c++17 -O1 -I.. ws_debris_test.cpp -o ws_debris_test && ./ws_debris_test
#include <cmath>
#include <cstdio>
#include <vector>
#include "../camera/ws_debris.hpp"
#include "tests/mini_test.hpp"

using namespace ffx::cam::wsl;

static bool near(float a, float b, float e = 0.01f) { return std::fabs(a - b) <= e; }

struct Lump { float x = 0, y = 0, r = 0, fade = 1, age = 1, dur = 0, stretch = 1, shade = 1, rot = 0; int tint = 0, variant = 0; };
static Lump lump(float x, float y, float r, int tint = 0, int variant = 0) { Lump l; l.x = x; l.y = y; l.r = r; l.tint = tint; l.variant = variant; return l; }

// A simple repeatable random source for the tests.
struct Rng { uint32_t s = 12345u; float operator()() { s = s * 1664525u + 1013904223u; return (float)(s >> 8) / 16777216.f; } };

constexpr int GX = 80, GY = 45;
constexpr float W = 1920.f, H = 1080.f;

// ---------------------------------------------------------------- lumps
TEST(lump_area_and_radius_go_both_ways) {
    CHECK(near(lumpRadius(lumpArea(0.03f)), 0.03f, 1e-6f));
    CHECK(near(lumpRadius(-1.f), 0.f, 1e-6f));
}
TEST(a_pushed_lump_moves_with_the_blade) {
    float x = 0.5f, y = 0.5f; const Glass g;
    pushLump(x, y, 96.f, -54.f, W, H, 1.f, g);                         // 96 px right, 54 px up
    CHECK(near(x, 0.55f, 1e-5f)); CHECK(near(y, 0.45f, 1e-5f));
}
TEST(a_pushed_lump_rides_a_little_ahead_of_the_blade) {
    float x1 = 0.5f, y1 = 0.5f, x2 = 0.5f, y2 = 0.5f; const Glass g;
    pushLump(x1, y1, 50.f, 0.f, W, H, 1.0f, g); pushLump(x2, y2, 50.f, 0.f, W, H, 1.15f, g);
    CHECK(x2 > x1);
}
TEST(the_glass_edge_stops_a_lump_and_it_slides_along_the_edge) {
    float x = 0.95f, y = 0.5f; const Glass g;
    pushLump(x, y, 500.f, 100.f, W, H, 1.f, g);                        // pushed into the right edge and down
    CHECK(near(x, g.x1, 1e-6f));                                       // stopped there
    CHECK(y > 0.5f);                                                   // but still slid down along the edge
    float a = 0.5f, b = 0.5f; pushLump(a, b, -5000.f, 5000.f, W, H, 1.f, g);
    CHECK(near(a, g.x0, 1e-6f)); CHECK(near(b, g.y1, 1e-6f));          // a corner
}
TEST(a_lump_leaves_nothing_behind_when_leave_is_zero_or_it_does_not_move) {
    CHECK(near(leftBehind(300.f, 0.f, H), 0.f, 1e-9f)); CHECK(near(leftBehind(0.f, 0.3f, H), 0.f, 1e-9f)); CHECK(near(leftBehind(-5.f, 0.3f, H), 0.f, 1e-9f));
}
TEST(the_share_left_behind_is_the_setting_for_a_push_of_0_6_heights) {
    CHECK(near(leftBehind(0.6f * H, 0.3f, H), 0.3f, 1e-4f));
    CHECK(leftBehind(0.3f * H, 0.3f, H) < 0.3f);
    CHECK(leftBehind(1.2f * H, 0.3f, H) > 0.3f && leftBehind(1.2f * H, 0.3f, H) < 1.f);
}
TEST(what_is_left_behind_does_not_depend_on_the_frame_rate) {
    const float whole = leftBehind(100.f, 0.4f, H), a = leftBehind(50.f, 0.4f, H), b = leftBehind(25.f, 0.4f, H);
    float kept = (1.f - a) * (1.f - a);
    CHECK(near(1.f - kept, whole, 1e-5f));
    kept = 1.f; for (int i = 0; i < 4; ++i) kept *= 1.f - b;
    CHECK(near(1.f - kept, whole, 1e-5f));
}
TEST(a_leave_setting_out_of_range_is_held_in_range) {
    CHECK(leftBehind(1e6f, 5.f, H) <= 1.f); CHECK(near(leftBehind(300.f, -1.f, H), 0.f, 1e-9f));
}
TEST(shedding_keeps_the_area) {
    float r = 0.04f; const float before = lumpArea(r), shed = shedFromLump(r, 200.f, 0.3f, H);
    CHECK(shed > 0.f); CHECK(near(lumpArea(r) + shed, before, 1e-7f)); CHECK(r < 0.04f);
}

// ---------------------------------------------------------------- merging
TEST(touching_lumps_run_together_and_keep_their_total_area) {
    std::vector<Lump> v = {lump(0.50f, 0.5f, 0.02f), lump(0.51f, 0.5f, 0.02f)};
    const float before = lumpArea(v[0].r) + lumpArea(v[1].r);
    const int n = mergeTouching(v, {0, 1}, H / W, 0.075f);
    CHECK(n == 1); CHECK(v[1].fade == 0.f); CHECK(v[0].fade > 0.f);
    CHECK(near(lumpArea(v[0].r), before, 1e-7f));
}
TEST(the_merged_lump_sits_between_them_towards_the_bigger_one) {
    std::vector<Lump> v = {lump(0.50f, 0.5f, 0.03f), lump(0.52f, 0.5f, 0.01f)};
    mergeTouching(v, {0, 1}, H / W, 0.075f);
    CHECK(v[0].x > 0.50f && v[0].x < 0.51f);
}
TEST(lumps_that_do_not_touch_stay_apart) {
    std::vector<Lump> v = {lump(0.2f, 0.5f, 0.02f), lump(0.8f, 0.5f, 0.02f)};
    CHECK(mergeTouching(v, {0, 1}, H / W, 0.075f) == 0); CHECK(v[0].fade > 0.f && v[1].fade > 0.f);
}
TEST(different_kinds_of_dirt_do_not_merge) {
    std::vector<Lump> v = {lump(0.50f, 0.5f, 0.02f, 0), lump(0.505f, 0.5f, 0.02f, 2)};
    CHECK(mergeTouching(v, {0, 1}, H / W, 0.075f) == 0);
}
TEST(a_pile_does_not_grow_into_one_huge_disc) {
    std::vector<Lump> v = {lump(0.50f, 0.5f, 0.06f), lump(0.51f, 0.5f, 0.06f)};
    CHECK(mergeTouching(v, {0, 1}, H / W, 0.075f) == 0);               // together they would be 0.085: they stay two lumps
    CHECK(v[0].fade > 0.f && v[1].fade > 0.f);
}
TEST(several_lumps_in_a_row_all_end_up_in_one) {
    std::vector<Lump> v = {lump(0.500f, 0.5f, 0.015f), lump(0.508f, 0.5f, 0.015f), lump(0.516f, 0.5f, 0.015f)};
    float before = 0; for (const Lump& l : v) before += lumpArea(l.r);
    mergeTouching(v, {0, 1, 2}, H / W, 0.075f);
    float after = 0; int alive = 0; for (const Lump& l : v) if (l.fade > 0.f) { after += lumpArea(l.r); ++alive; }
    CHECK(alive == 1); CHECK(near(after, before, 1e-7f));
}
TEST(only_the_listed_lumps_merge) {
    std::vector<Lump> v = {lump(0.50f, 0.5f, 0.02f), lump(0.51f, 0.5f, 0.02f), lump(0.505f, 0.5f, 0.02f)};
    mergeTouching(v, {0, 1}, H / W, 0.075f);
    CHECK(v[2].fade > 0.f && near(v[2].r, 0.02f, 1e-6f));
}
TEST(weathering_spares_big_lumps) {
    CHECK(weatherResist(0.002f) > 0.9f); CHECK(weatherResist(0.012f) < 0.55f); CHECK(weatherResist(0.06f) < 0.05f);
    CHECK(weatherResist(0.002f) > weatherResist(0.02f));
}

// ---------------------------------------------------------------- film
TEST(film_arrivals_stop_at_the_cap_and_leave_a_pile_alone) {
    std::vector<float> g(GX * GY, 0.f);
    for (int k = 0; k < 20; ++k) fieldAddPeak(g.data(), GX, GY, 0.5f, 0.5f, 3.f, 0.5f, 1.f);
    float mx = 0; for (float c : g) mx = std::max(mx, c);
    CHECK(near(mx, 1.f, 1e-5f));
    g[22 * GX + 40] = 3.f; fieldAddPeak(g.data(), GX, GY, 0.5f, 0.5f, 3.f, 0.5f, 1.f);
    CHECK(near(g[22 * GX + 40], 3.f, 1e-6f));                          // a pile is neither topped up nor flattened
}
TEST(film_added_in_total_is_exactly_that_much) {
    std::vector<float> g(GX * GY, 0.f);
    fieldAddTotal(g.data(), GX, GY, 0.5f, 0.5f, 3.f, 7.5f);
    CHECK(near(fieldTotal(g.data(), GX, GY), 7.5f, 1e-3f));
}
TEST(film_added_at_the_edge_or_off_the_grid_is_not_lost) {
    std::vector<float> g(GX * GY, 0.f);
    fieldAddTotal(g.data(), GX, GY, 0.0f, 0.0f, 3.f, 2.f); fieldAddTotal(g.data(), GX, GY, 1.0f, 1.0f, 3.f, 3.f);
    fieldAddTotal(g.data(), GX, GY, 1.4f, -0.3f, 3.f, 4.f);
    CHECK(near(fieldTotal(g.data(), GX, GY), 9.f, 1e-3f));
    fieldAddTotal(g.data(), GX, GY, 0.5f, 0.5f, 3.f, 0.f); fieldAddTotal(g.data(), GX, GY, 0.5f, 0.5f, 3.f, -1.f);
    CHECK(near(fieldTotal(g.data(), GX, GY), 9.f, 1e-3f));
}
TEST(the_cell_window_is_the_glass) {
    const Glass gl; const CellWin w = cellWindow(gl, GX, GY);
    CHECK(w.i0 >= 1 && w.i1 <= GX - 2 && w.j0 >= 1 && w.j1 <= GY - 3);
    CHECK(((float)w.i0 + 0.5f) / GX >= gl.x0 && ((float)w.i1 + 0.5f) / GX <= gl.x1);
}
TEST(weathering_takes_only_the_thin_part_of_the_film) {
    std::vector<float> g = {0.5f, 1.f, 3.f, 0.f};
    fieldWeather(g.data(), 4, 0.5f);
    CHECK(near(g[0], 0.25f, 1e-6f)); CHECK(near(g[1], 0.5f, 1e-6f)); CHECK(near(g[2], 2.5f, 1e-6f)); CHECK(g[3] == 0.f);
    fieldWeather(g.data(), 4, 1.f); CHECK(near(g[2], 2.5f, 1e-6f));    // keep = 1: nothing weathers
}
TEST(film_and_lump_amounts_convert_both_ways) {
    const float a = lumpArea(0.03f);
    CHECK(near(filmToArea(areaToFilm(a, W, H, GX, GY), W, H, GX, GY), a, 1e-7f));
    CHECK(areaToFilm(a, W, H, GX, GY) > 4.f && areaToFilm(a, W, H, GX, GY) < 8.f);       // a 32 px splat covers about 5-6 cells of 24 px
}

// A blade pivoting at the bottom of the screen, rubber from 25% out to the tip (like the plugin's emulated blade), angle in degrees (90 = straight up).
static Seg blade(float deg) {
    const float a = deg * 0.0174533f, c = std::cos(a), s = -std::sin(a), px = 0.30f * W, py = 1.0f * H, L = 0.70f * H, in = 0.25f;
    return {px + c * L * in, py + s * L * in, px + c * L, py + s * L};
}

// Plays a stroke of the blade from angle a to angle b in steps of 'step' degrees, calling f(prev, cur) every step.
template <class F> static void stroke(float a, float b, float step, F&& f) {
    const float dir = b >= a ? 1.f : -1.f; Seg prev = blade(a);
    for (float t = a + dir * step; dir * (b - t) >= -1e-4f; t += dir * step) { const Seg cur = blade(t); f(prev, cur); prev = cur; }
}

TEST(plowing_moves_film_and_loses_none_of_it) {
    std::vector<float> g(GX * GY, 0.f), scratch(GX * GY, 0.f);
    const CellWin win = cellWindow(Glass(), GX, GY);
    for (int j = win.j0; j <= win.j1; ++j) for (int i = win.i0; i <= win.i1; ++i) g[j * GX + i] = 0.2f + 0.6f * (float)((i * 7 + j * 13) % 10) / 10.f;
    const float before = fieldTotal(g.data(), GX, GY);
    float moved = 0.f;
    stroke(5.f, 100.f, 0.5f, [&](const Seg& p, const Seg& c) { moved += fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
    stroke(100.f, 5.f, 0.5f, [&](const Seg& p, const Seg& c) { moved += fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
    CHECK(moved > 0.f);
    CHECK(near(fieldTotal(g.data(), GX, GY), before, before * 1e-4f));
    for (float c : g) CHECK(c >= 0.f);
}
TEST(plowing_keeps_film_on_the_glass) {
    std::vector<float> g(GX * GY, 0.f), scratch(GX * GY, 0.f);
    const CellWin win = cellWindow(Glass(), GX, GY);
    for (int j = win.j0; j <= win.j1; ++j) for (int i = win.i0; i <= win.i1; ++i) g[j * GX + i] = 0.5f;
    stroke(5.f, 100.f, 0.5f, [&](const Seg& p, const Seg& c) { fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
    float outside = 0.f;
    for (int j = 0; j < GY; ++j) for (int i = 0; i < GX; ++i) if (i < win.i0 || i > win.i1 || j < win.j0 || j > win.j1) outside += g[j * GX + i];
    CHECK(near(outside, 0.f, 1e-6f));
}
TEST(plowing_drags_film_along_the_stroke_and_gathers_it_into_a_ridge) {
    std::vector<float> g(GX * GY, 0.f), scratch(GX * GY, 0.f);
    const CellWin win = cellWindow(Glass(), GX, GY);
    // a band of film on the glass to the right of the blade's pivot, in the blade's way
    for (int j = win.j0; j <= win.j1; ++j) for (int i = 30; i <= 50; ++i) g[j * GX + i] = 0.6f;
    // where the film is, as an angle round the pivot (the blade turns anticlockwise on screen, so the angle rises during the stroke)
    auto meanAngle = [&]() {
        double a = 0, w = 0;
        for (int j = 0; j < GY; ++j) for (int i = 0; i < GX; ++i) { const float c = g[j * GX + i]; if (c <= 0.f) continue; a += c * std::atan2(-(((float)j + 0.5f) / GY * H - H), ((float)i + 0.5f) / GX * W - 0.30f * W); w += c; }
        return (float)(a / w);
    };
    const float before = meanAngle();
    stroke(5.f, 100.f, 0.5f, [&](const Seg& p, const Seg& c) { fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
    CHECK(meanAngle() > before + 0.02f);                               // the film has been carried the way the blade went
    float mx = 0; for (float c : g) mx = std::max(mx, c);
    CHECK(mx > 0.6f);                                                  // somewhere it was gathered into a ridge thicker than the film it started as
}
TEST(film_pushed_against_the_edge_of_the_glass_stays_there_as_a_pile) {
    std::vector<float> g(GX * GY, 0.f), scratch(GX * GY, 0.f);
    const CellWin win = cellWindow(Glass(), GX, GY);
    for (int j = win.j0; j <= win.j1; ++j) for (int i = win.i0; i <= win.i1; ++i) g[j * GX + i] = 0.5f;
    const float before = fieldTotal(g.data(), GX, GY);
    // several strokes up and back
    for (int k = 0; k < 6; ++k) {
        stroke(5.f, 100.f, 0.5f, [&](const Seg& p, const Seg& c) { fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
        stroke(100.f, 5.f, 0.5f, [&](const Seg& p, const Seg& c) { fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, 0.3f); });
    }
    CHECK(near(fieldTotal(g.data(), GX, GY), before, before * 1e-4f));
    float mx = 0; for (float c : g) mx = std::max(mx, c);
    CHECK(mx > 1.5f);                                                  // piles well above the original film
}
TEST(a_blade_that_has_not_moved_plows_nothing) {
    std::vector<float> g(GX * GY, 0.4f), scratch(GX * GY, 0.f);
    const CellWin win = cellWindow(Glass(), GX, GY);
    CHECK(fieldPlow(g.data(), scratch.data(), GX, GY, win, blade(50.f), blade(50.f), W, H, 7.f, 0.3f) == 0.f);
    for (float c : g) CHECK(near(c, 0.4f, 1e-6f));
}
TEST(a_higher_leave_share_leaves_more_film_behind) {
    float after[2];
    for (int k = 0; k < 2; ++k) {
        std::vector<float> g(GX * GY, 0.f), scratch(GX * GY, 0.f); const CellWin win = cellWindow(Glass(), GX, GY);
        for (int j = win.j0; j <= win.j1; ++j) for (int i = 20; i <= 30; ++i) g[j * GX + i] = 0.6f;
        stroke(5.f, 100.f, 0.5f, [&](const Seg& p, const Seg& c) { fieldPlow(g.data(), scratch.data(), GX, GY, win, p, c, W, H, 7.f, k == 0 ? 0.1f : 0.8f); });
        float s = 0; for (int j = 0; j < GY; ++j) for (int i = 20; i <= 30; ++i) s += g[j * GX + i]; after[k] = s;
    }
    CHECK(after[1] > after[0]);
}

// ---------------------------------------------------------------- the whole thing: lumps and film together
struct Scene {
    std::vector<Lump> lumps; std::vector<float> film, scratch; CellWin win; Glass gl; WipeParams p; Rng rng;
    Scene() : film(GX * GY, 0.f), scratch(GX * GY, 0.f), win(cellWindow(Glass(), GX, GY)) {}
    float total() const {                                              // everything on the glass, as an area
        float t = filmToArea(fieldTotal(film.data(), GX, GY), W, H, GX, GY);
        for (const Lump& l : lumps) if (l.fade > 0.f) t += lumpArea(l.r);
        return t;
    }
    void wipe(const Seg& prev, const Seg& cur) {
        std::vector<Lump> smears;
        wipeLumps(lumps, prev, cur, W, H, p, gl, film.data(), GX, GY, [&]() { return rng(); }, smears);
        for (const Lump& s : smears) lumps.push_back(s);
        fieldPlow(film.data(), scratch.data(), GX, GY, win, prev, cur, W, H, p.half, p.leave);
    }
    void sweep(float a, float b) { stroke(a, b, 0.5f, [&](const Seg& pr, const Seg& cu) { wipe(pr, cu); }); }
    int alive() const { int n = 0; for (const Lump& l : lumps) if (l.fade > 0.f) ++n; return n; }
};
static Scene muddyGlass() {
    Scene s; Rng r;
    for (int k = 0; k < 24; ++k) s.lumps.push_back(lump(0.10f + 0.80f * r(), 0.12f + 0.70f * r(), 0.010f + 0.030f * r(), 0, (int)(r() * 4.f) & 3));
    fieldAddPeak(s.film.data(), GX, GY, 0.5f, 0.4f, 12.f, 0.5f, 1.f);
    return s;
}
TEST(a_wiper_stroke_loses_no_dirt) {
    Scene s = muddyGlass(); const float before = s.total();
    s.sweep(5.f, 100.f); s.sweep(100.f, 5.f);
    CHECK(near(s.total(), before, before * 2e-3f));
}
TEST(many_strokes_lose_no_dirt) {
    Scene s = muddyGlass(); const float before = s.total();
    for (int k = 0; k < 10; ++k) { s.sweep(5.f, 100.f); s.sweep(100.f, 5.f); }
    CHECK(near(s.total(), before, before * 5e-3f));
    CHECK(s.alive() > 0);
}
TEST(wiping_with_streaks_off_loses_no_dirt_either) {
    Scene s = muddyGlass(); s.p.smear = false; const float before = s.total();
    for (int k = 0; k < 4; ++k) { s.sweep(5.f, 100.f); s.sweep(100.f, 5.f); }
    CHECK(near(s.total(), before, before * 5e-3f));
}
TEST(dirt_never_ends_up_off_the_glass) {
    Scene s = muddyGlass();
    for (int k = 0; k < 8; ++k) { s.sweep(5.f, 100.f); s.sweep(100.f, 5.f); }
    for (const Lump& l : s.lumps) if (l.fade > 0.f) CHECK(l.x >= s.gl.x0 - 1e-5f && l.x <= s.gl.x1 + 1e-5f && l.y >= s.gl.y0 - 1e-5f && l.y <= s.gl.y1 + 1e-5f);
}
TEST(a_lump_in_the_way_is_carried_in_the_direction_of_the_stroke) {
    Scene s; s.p.slip = 0.f; s.lumps.push_back(lump(0.46f, 0.50f, 0.03f));
    // the lump is at about 40 degrees round the pivot (0.30W, H); sweeping upwards (angle rising) carries it anticlockwise on screen
    auto ang = [&](const Lump& l) { return std::atan2(-(l.y * H - H), l.x * W - 0.30f * W); };
    const float before = ang(s.lumps[0]);
    s.sweep(5.f, 100.f);
    CHECK(ang(s.lumps[0]) > before + 0.05f);
}
TEST(a_lump_is_pushed_to_the_end_of_the_stroke_and_left_there) {
    Scene s; s.p.slip = 0.f; s.lumps.push_back(lump(0.46f, 0.50f, 0.03f));
    auto deg = [&](const Lump& l) { return std::atan2(-(l.y * H - H), l.x * W - 0.30f * W) * 57.2958f; };
    s.sweep(5.f, 100.f);
    const float atEnd = deg(s.lumps[0]);
    CHECK(atEnd > 99.f && atEnd < 110.f);                              // it rode ahead of the blade to the end of its reach and stopped just beyond it
    s.sweep(100.f, 5.f); s.sweep(5.f, 100.f);
    CHECK(near(deg(s.lumps[0]), atEnd, 0.5f));                         // the blade turned back and did not take it with it: it is a pile now
    CHECK(s.lumps[0].fade > 0.f);
}
TEST(a_lump_shrinks_as_it_is_pushed_and_the_haze_behind_it_grows) {
    Scene s; s.p.slip = 0.f; s.p.smear = false; s.lumps.push_back(lump(0.46f, 0.50f, 0.04f));
    const float r0 = s.lumps[0].r;
    s.sweep(5.f, 100.f);
    CHECK(s.lumps[0].r < r0);
    CHECK(fieldTotal(s.film.data(), GX, GY) > 0.f);
}
TEST(lumps_that_slip_under_the_rubber_stay_put) {
    Scene s; s.p.slip = 1.f; s.lumps.push_back(lump(0.46f, 0.50f, 0.03f));
    s.sweep(5.f, 100.f);
    CHECK(near(s.lumps[0].x, 0.46f, 1e-6f) && near(s.lumps[0].y, 0.50f, 1e-6f) && near(s.lumps[0].r, 0.03f, 1e-6f));
}
TEST(streaks_are_left_behind_a_pushed_lump) {
    Scene s; s.p.slip = 0.f; s.p.leave = 0.8f; s.lumps.push_back(lump(0.46f, 0.50f, 0.05f));
    s.sweep(5.f, 100.f);
    int streaks = 0; for (const Lump& l : s.lumps) if (l.variant == s.p.smearVariant) ++streaks;
    CHECK(streaks > 0);
}
TEST(spray_and_streaks_leave_only_film_behind) {
    Scene s; s.p.slip = 0.f; s.p.leave = 0.8f; s.lumps.push_back(lump(0.46f, 0.50f, 0.03f, 0, 6)); s.lumps.push_back(lump(0.50f, 0.55f, 0.03f, 0, 4));
    s.lumps[1].stretch = 2.6f;
    s.sweep(5.f, 100.f);
    CHECK(s.lumps.size() == 2);                                        // no new streaks from either
}
TEST(lumps_still_flying_or_not_landed_are_not_wiped) {
    Scene s; s.p.slip = 0.f;
    Lump a = lump(0.46f, 0.50f, 0.03f); a.age = -0.1f; Lump b = lump(0.46f, 0.50f, 0.03f); b.dur = 0.5f; b.age = 0.1f;
    s.lumps = {a, b}; s.sweep(5.f, 100.f);
    CHECK(near(s.lumps[0].x, 0.46f, 1e-6f) && near(s.lumps[1].x, 0.46f, 1e-6f));
}
TEST(lumps_pushed_together_by_the_blade_make_a_pile) {
    Scene s; s.p.slip = 0.f; s.p.smear = false;
    for (int k = 0; k < 8; ++k) s.lumps.push_back(lump(0.42f + 0.012f * (float)k, 0.50f + 0.004f * (float)k, 0.012f));
    const int before = s.alive();
    s.sweep(5.f, 100.f);
    CHECK(s.alive() < before);
}
TEST(an_untouched_lump_does_not_change) {
    Scene s; s.lumps.push_back(lump(0.95f, 0.15f, 0.02f));             // far from where the blade sweeps
    s.sweep(5.f, 100.f);
    CHECK(near(s.lumps[0].x, 0.95f, 1e-6f) && near(s.lumps[0].r, 0.02f, 1e-6f));
}
TEST(an_empty_glass_is_fine) {
    Scene s; s.sweep(5.f, 100.f); CHECK(s.lumps.empty()); CHECK(near(fieldTotal(s.film.data(), GX, GY), 0.f, 1e-9f));
}

int main() { return mini::RunAll(); }
