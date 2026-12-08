// A ground id the game's table does not list (131, 139 on wet gravel stages) says nothing about how wet the ground is. It used to read as dry, so every
// return to the wet gravel looked like driving into a ford: a full-strength splash on the wheel and the windscreen every second or so.
//   g++ -std=c++17 -O1 -I.. synth_water_ground_test.cpp -o synth_water_ground_test && ./synth_water_ground_test
#include <cstdarg>
#include <cstdio>
#include "core/synth.hpp"
#include "tests/mini_test.hpp"
namespace ForceFX { void Logf(const char*, ...) {} }
using namespace ForceFX;

static unsigned Splashes(int between, int wet) {
    Config c; c.fxWater = true; Synth sy; Signals s; s.speed = 40.f; s.rpm = 5000.f; int mag[S_COUNT]; float hz[S_COUNT];
    double t = 0;
    for (int i = 0; i < 3000; ++i, t += 0.01) {                          // 30 s at 144 km/h; every half second the tyres flick onto `between` for a tenth of a second
        const int id = (i % 50) >= 45 ? between : wet;
        for (int w = 0; w < 4; ++w) s.mat[w] = id;
        sy.Run(c, s, t, 0.01f, 1.0f, mag, hz);
    }
    return sy.waterEvents;
}
TEST(wet_gravel_flickering_with_ids_the_table_does_not_list_is_no_ford) {
    CHECK(Splashes(131, 23) == 0);
    CHECK(Splashes(139, 35) == 0);
}
TEST(a_real_dry_patch_between_wet_ground_still_makes_fords) {
    CHECK(Splashes(1, 23) > 0);                                           // id 1 is dry gravel in the table
}
int main() { return mini::RunAll(); }
