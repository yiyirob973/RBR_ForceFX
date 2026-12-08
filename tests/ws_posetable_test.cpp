// Tests for the learned wiper animation (camera/ws_posetable.hpp): the rubber's place at every point of the stroke, kept from when the blade was seen.
//   g++ -std=c++17 -O1 -I.. ws_posetable_test.cpp -o ws_posetable_test && ./ws_posetable_test
#include <cmath>
#include <cstdio>
#include "../camera/ws_glass.hpp"
#include "../camera/ws_posetable.hpp"
#include "tests/mini_test.hpp"

using namespace ffx::cam::wsr; namespace wsg = ffx::cam::wsg;

// A wiper whose angle is NOT linear in the stroke phase, and that comes back by a different way than it went out (as real ones do).
static Seg Truth(int dir, float ph, float asp) {
    Blade b; b.px = 0.2f; b.py = 1.0f; b.len = 0.8f; b.a0 = 0.05f; b.a1 = 1.6f;
    const float p = dir == 0 ? std::pow(ph, 1.4f) : 1.f - std::pow(1.f - ph, 0.8f);
    return bladeSeg(b, p, asp);
}
static PoseSeg Norm(const Seg& s, float asp) { return {s.ix / asp, s.iy, s.ox / asp, s.oy}; }
static Seg Denorm(const PoseSeg& s, float asp) { return {s.ix * asp, s.iy, s.ox * asp, s.oy}; }
static void Teach(PoseTable& t, float asp, int strokes, unsigned seed = 1) {
    unsigned r = seed;
    for (int s = 0; s < strokes; ++s) for (int dir = 0; dir < 2; ++dir) {
        const int frames = 40 + (int)((r = r * 1664525u + 1013904223u) >> 28);          // the frame rate wobbles, so the strokes do not land on the same phases
        for (int f = 0; f <= frames; ++f) { const float ph = dir == 0 ? (float)f / frames : 1.f - (float)f / frames; t.observe(dir, ph, Norm(Truth(dir, ph, asp), asp)); }
    }
}
static float Err(const Seg& a, const Seg& b) { return std::max(std::max(std::fabs(a.ix - b.ix), std::fabs(a.iy - b.iy)), std::max(std::fabs(a.ox - b.ox), std::fabs(a.oy - b.oy))); }

TEST(an_empty_table_knows_nothing) {
    PoseTable t; PoseSeg s{}; CHECK(!t.ready()); CHECK(!t.at(0, 0.5f, s)); CHECK(!t.at(1, 0.5f, s)); CHECK(t.fill(0) == 0.f);
}
TEST(after_a_few_strokes_it_gives_the_rubber_at_any_phase_both_ways) {
    const float asp = 16.f / 9.f; PoseTable t; Teach(t, asp, 3);
    CHECK(t.ready());
    float worst = 0.f;
    for (int dir = 0; dir < 2; ++dir) for (int i = 0; i <= 200; ++i) { const float ph = (float)i / 200.f; PoseSeg s{}; CHECK(t.at(dir, ph, s)); worst = std::max(worst, Err(Denorm(s, asp), Truth(dir, ph, asp))); }
    CHECK(worst < 0.02f);                                                                          // within 2% of the glass height, nonlinear and different on the way back
}
TEST(one_slow_direction_alone_is_not_ready) {
    const float asp = 16.f / 9.f; PoseTable t; for (int f = 0; f <= 80; ++f) { const float ph = (float)f / 80.f; t.observe(0, ph, Norm(Truth(0, ph, asp), asp)); }
    CHECK(t.fill(0) > 0.6f && t.fill(1) == 0.f && !t.ready());
}
TEST(bad_numbers_are_ignored) {
    PoseTable t; const float nan = std::nanf(""); t.observe(0, nan, {0, 0, 1, 1}); t.observe(0, 0.5f, {nan, 0, 1, 1}); t.observe(5, 0.5f, {0, 0, 1, 1}); t.observe(-1, 0.5f, {0, 0, 1, 1});
    CHECK(t.fill(0) == 0.f && t.fill(1) == 0.f); PoseSeg s{}; CHECK(!t.at(0, nan, s));
}
TEST(it_survives_a_save_and_a_load_and_keeps_each_car_and_blade_apart) {
    const float asp = 16.f / 9.f; PoseTable a, b; Teach(a, asp, 3);
    std::string file = a.save("Ford Escort", 0); file += a.save("Fiat|131\nAbarth", 1);
    CHECK(b.load(file, "Ford Escort", 0) > 0 && b.ready());
    PoseSeg x{}, y{}; CHECK(a.at(0, 0.4f, x) && b.at(0, 0.4f, y)); CHECK(Err(Denorm(x, asp), Denorm(y, asp)) < 1e-3f);
    PoseTable c; CHECK(c.load(file, "Ford Escort", 1) == 0);                                       // blade 2 of the Escort was never saved
    PoseTable d; CHECK(d.load(file, "Fiat|131\nAbarth", 1) > 0 && d.ready());                      // the awkward car name came through
    PoseTable e; CHECK(e.load(file, "Lancia", 0) == 0);
    CHECK(PoseTable::without(file, "Ford Escort").find("Ford Escort") == std::string::npos && PoseTable::without(file, "Ford Escort").size() > 10);
}
TEST(a_garbled_file_gives_nothing_and_does_not_crash) {
    PoseTable t; CHECK(t.load("x|0|0|0|1|2\n||||\nx|0|0|0|9|nan|1|1\nx|0|99|0|1|1|1|1\n\n", "x", 0) == 0); CHECK(!t.ready());
}
TEST(a_new_observation_pulls_the_stored_pose_gently) {
    PoseTable t; for (int i = 0; i < 10; ++i) t.observe(0, 0.5f, {0.1f, 0.9f, 0.5f, 0.2f}); t.observe(0, 0.5f, {0.2f, 0.9f, 0.5f, 0.2f});
    PoseSeg s{}; CHECK(t.at(0, 0.5f, s)); CHECK(s.ix > 0.1f && s.ix < 0.13f);
}
TEST(wiping_from_the_table_clears_as_well_as_following_the_real_blade) {
    const float asp = 16.f / 9.f; PoseTable t; Teach(t, asp, 3);
    int nTrue = 0, nTable = 0, total = 0;
    for (int use = 0; use < 2; ++use) {
        wsg::Glass g; g.aspect = asp; g.rng.s = 21u; wsg::Env e;
        for (int i = 0; i < 400; ++i) g.landWater(g.rng.range(0.03f, 0.97f), g.rng.range(0.1f, 0.9f), g.rng.range(0.003f, 0.009f));
        for (int k = 0; k < 40; ++k) g.step(1.f / 60.f, e);
        std::vector<wsg::Body> before = g.bodies;
        Seg prevT = Truth(0, 0.f, asp); PoseSeg ps{}; t.at(0, 0.f, ps); Seg prevP = Denorm(ps, asp);
        for (int dir = 0; dir < 2; ++dir) for (int f = 1; f <= 42; ++f) {
            const float ph = dir == 0 ? (float)f / 42.f : 1.f - (float)f / 42.f;
            Seg cur = Truth(dir, ph, asp), prev = prevT; PoseSeg q{}; t.at(dir, ph, q); const Seg curP = Denorm(q, asp);
            if (use == 0) g.wipe(Sweep{prev, cur}); else g.wipe(Sweep{prevP, curP});
            prevT = cur; prevP = curP; g.step(1.f / 60.f, e);
        }
        // what was inside the true sweep: how many bodies are still at their old place
        int still = 0, tot = 0;
        for (const wsg::Body& b : before) {
            const float X = b.x * asp, Y = b.y; bool inside = false;
            for (int dir = 0; dir < 2 && !inside; ++dir) for (int f = 0; f < 42 && !inside; ++f) { const float p0 = (float)f / 42.f, p1 = (float)(f + 1) / 42.f; inside = swept(Truth(dir, p0, asp), Truth(dir, p1, asp), X, Y, 0.0f); }
            if (!inside) continue; ++tot;
            bool found = false; for (const wsg::Body& c : g.bodies) if (std::fabs(c.x - b.x) < 1e-4f && std::fabs(c.y - b.y) < 1e-4f) { found = true; break; }
            if (found) ++still;
        }
        (use == 0 ? nTrue : nTable) = still; total = tot;
    }
    CHECK(total > 50);
    CHECK(nTable <= nTrue + std::max(3, total / 25));                                              // clearing from the table is as good as from the real positions (within 4%)
}
int main() { return mini::RunAll(); }
