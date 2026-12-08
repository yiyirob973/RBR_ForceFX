// Checks on the water-drop artwork (camera/ws_art.hpp): no heavy dark fill, standing drops that are flat-bottomed domes (not balls), a dark crescent on top and no bright ring or highlight, runners without a tail.
//   g++ -std=c++17 -O1 -I.. ws_art_test.cpp -o ws_art_test && ./ws_art_test
#include <cmath>
#include <cstdio>
#include "../camera/ws_art.hpp"
using namespace ffx::cam::wsl::art;
static int g_fail = 0, g_checks = 0;
#define CHECK(c) do { ++g_checks; if (!(c)) { ++g_fail; std::printf("  FAIL line %d  %s\n", __LINE__, #c); } } while (0)
int main() {
    const int N = 64;
    // the standing drop is a dome: wider than tall (about 1.2 to 1.6 times), not a ball
    for (int cell = 0; cell < 2; ++cell) {
        int minx = N, maxx = -1, miny = N, maxy = -1; double area = 0;
        for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x)
            if (height(cell, (x + .5f) / N, (y + .5f) / N) > 0.2f) { minx = std::min(minx, x); maxx = std::max(maxx, x); miny = std::min(miny, y); maxy = std::max(maxy, y); area += 1; }
        const float w = (float)(maxx - minx + 1), h = (float)(maxy - miny + 1);
        std::printf("cell %d: %.0f x %.0f px, area %.0f\n", cell, w, h, area);
        if (cell == 0) CHECK(w / h > 1.15f && w / h < 1.6f);
        else CHECK(h / w > 1.1f && h / w < 1.9f);                      // a runner is longer than wide, but not a streak
    }
    // a runner has no tail: its width at 10 percent from the top is at least 40 percent of its widest part
    { float widest = 0, top = 0;
      for (int x = 0; x < N; ++x) { for (int y = 0; y < N; ++y) { const float h = height(1, (x + .5f) / N, (y + .5f) / N); (void)h; } }
      auto rowWidth = [&](int y) { int n = 0; for (int x = 0; x < N; ++x) if (height(1, (x + .5f) / N, (y + .5f) / N) > 0.05f) ++n; return (float)n; };
      int y0 = N, y1 = -1; for (int y = 0; y < N; ++y) if (rowWidth(y) > 0) { y0 = std::min(y0, y); y1 = std::max(y1, y); }
      for (int y = y0; y <= y1; ++y) widest = std::max(widest, rowWidth(y));
      top = rowWidth(y0 + (y1 - y0) / 6);
      std::printf("runner: widest %.0f, near the top %.0f\n", widest, top);
      CHECK(top > 0.4f * widest); }
    // the shading adds no body colour: in the middle of the drop it is almost transparent, so the refracted view is not darkened or greyed
    { Px p; shade(0, 0.5f, 0.55f, p); CHECK(p.a < 0.08f); }
    // the edge: a dark crescent on the upper side, only a faint light edge on the lower side (found by walking down the middle of the dome)
    { float upA = 0, upL = 1, dnA = 0, dnL = 0;
      for (int y = 0; y < N; ++y) { Px p; shade(0, 0.5f, (y + .5f) / N, p); if (p.a < 1e-4f) continue; const float l = (p.c[0] + p.c[1] + p.c[2]) / 3.f / p.a;
          if ((y + .5f) / N < 0.5f) { if (p.a > upA) { upA = p.a; upL = l; } } else { if (p.a > dnA) { dnA = p.a; dnL = l; } } }
      std::printf("edge: top crescent alpha %.2f colour %.2f, lower edge alpha %.2f colour %.2f\n", upA, upL, dnA, dnL);
      CHECK(upL < 0.25f && upA > 0.4f);                                 // dark, and clearly there
      CHECK(dnL > 0.8f && dnA < 0.25f);                                 // light, and faint
      CHECK(upA < 0.95f); }
    // no bright ring and no highlight dot anywhere on the lens shading (that is what made the drops look like soap bubbles)
    { float worst = 0; for (int cell = 0; cell < 2; ++cell) for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x) {
          Px p; shade(cell, (x + .5f) / N, (y + .5f) / N, p); if (p.a < 1e-4f) continue;
          const float lum = (p.c[0] + p.c[1] + p.c[2]) / 3.f / p.a; if (lum > 0.8f) worst = std::max(worst, p.a); }
      std::printf("strongest light feature on the lens: alpha %.2f\n", worst);
      CHECK(worst < 0.25f); }
    // the plain sprite for small drops has the same crescent on top and is faint overall
    { Px up, dn, mid; sprite(0.f, -0.56f, up); sprite(0.f, 0.46f, dn); sprite(0.f, 0.0f, mid);
      CHECK(up.a > 0.25f && (up.c[0] + up.c[1] + up.c[2]) / 3.f / up.a < 0.3f); CHECK(mid.a < 0.2f); CHECK(dn.a < 0.35f); }
    // a tiny droplet is a faint speck, not a sparkle
    { float worst = 0; for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x) { Px p; micro(((x + .5f) / N) * 2.f - 1.f, ((y + .5f) / N) * 2.f - 1.f, p); worst = std::max(worst, p.a); }
      std::printf("brightest tiny droplet point: alpha %.2f\n", worst); CHECK(worst < 0.5f && worst > 0.1f); }
    // outside the drop nothing is drawn
    { Px p; shade(0, 0.02f, 0.02f, p); CHECK(p.a == 0.f); CHECK(mask(0, 0.02f, 0.02f) == 0.f); }
    // the lens is nearly opaque inside
    CHECK(mask(0, 0.5f, 0.5f) > 0.9f);
    // sprite and micro stay inside their unit circle
    { Px p; sprite(0.99f, 0.99f, p); CHECK(p.a == 0.f); Px q; micro(0.99f, 0.99f, q); CHECK(q.a == 0.f); }
    std::printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
