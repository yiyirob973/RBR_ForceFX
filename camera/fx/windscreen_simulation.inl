// Part of camera_fx.hpp: included from inside its anonymous namespace (ffx::cam), in the order listed there. Not a header on its own.
// ---- simulation ----
// ---- what lands on the glass goes into the one glass layer (ws_glass.hpp); the drop and mud lists the renderer draws are rebuilt from it every frame ----
// How many of each kind are on the glass now: the caps in the ini (Drops, Micro, SnowMax, Mud) bound what is drawn, as they always did. Counted once a frame and
// kept up to date as things land. What would go over a cap is not lost: it wets or dirties the glass as film or haze instead.
struct WsCounts { int water = 0, micro = 0, snow = 0, dirt = 0, speckle = 0; } g_wsCnt;
void wsCountBodies() {
    g_wsCnt = WsCounts();
    const float mv = g_wsGlass.cfg.rMicro * g_wsGlass.cfg.rMicro * g_wsGlass.cfg.rMicro;      // volume of the biggest tiny droplet
    for (const wsg::Body& b : g_wsGlass.bodies) {
        const float v = b.vol(); if (!(v > 0.f)) continue;
        if (b.d >= 0.4f * v) { if (b.r() < wsg::kSpeckleR) ++g_wsCnt.speckle; else ++g_wsCnt.dirt; } else if (b.s >= 0.4f * v) ++g_wsCnt.snow; else if (v < mv) ++g_wsCnt.micro; else ++g_wsCnt.water;
    }
}
void wsAddWater(float x, float y, float r, float, int cap) {
    if (g_wsCnt.water >= cap) { g_wsGlass.landMist(x, y, r * r * r); return; }
    g_wsGlass.landWater(x, y, r); ++g_wsCnt.water;
}
void wsAddMicro(float x, float y, float r, int cap) {                    // tiny droplets: they stick and never run
    if (cap <= 0) return;
    r = std::min(r, g_wsGlass.cfg.rMicro * 0.95f);
    if (g_wsCnt.micro >= cap) { g_wsGlass.landMist(x, y, r * r * r); return; }
    g_wsGlass.landWater(x, y, r); ++g_wsCnt.micro;
}
void wsAddFlake(float x, float y, float r, int cap) {
    if (g_wsCnt.snow >= cap) { g_wsGlass.landMist(x, y, r * r * r * wsg::kSnowToWater); return; }
    g_wsGlass.landSnow(x, y, r); ++g_wsCnt.snow;
}
// Particles in flight (see WsFly). wsFlyPos gives the position and the size scale (0..1) at progress p.
float wsPersp(float p, float zFar) { const float z = zFar + (1.f - zFar) * p; return (1.f / z - 1.f / zFar) / (1.f - 1.f / zFar); }          // 0 far .. 1 at the glass; accelerates
void wsFlyPos(const WsFly& f, float p, float& x, float& y, float& sc) {
    p = clamp01(p);
    if (f.mode == 1) {                                                 // thrown up from below: quick, slowing, growing
        const float e = 1.f - (1.f - p) * (1.f - p), bend = 4.f * e * (1.f - e) * f.arc;
        x = f.x0 + (f.x1 - f.x0) * e + bend; y = f.y0 + (f.y1 - f.y0) * e; sc = 0.30f + 0.70f * e;
    } else {                                                           // perspective approach from far away: slow at first, fast at the end
        const float zFar = f.kind == 1 ? 7.f : 12.f, e = wsPersp(p, zFar);
        x = f.x0 + (f.x1 - f.x0) * e; y = f.y0 + (f.y1 - f.y0) * e; sc = 1.f / (zFar + (1.f - zFar) * p);
    }
}
void wsMudLand(const WsFly& f) {                                       // a clod (or a spray droplet) hits the glass: it joins what is there (muddy water, slush) or sticks
    if (g_cfg.wsGround) g_wsDirtCol = wsl::mixRgb(g_wsDirtCol, wsl::tintColour(f.tint, wsMudRgb()), f.kind == 3 ? 0.04f : 0.12f);
    const float v = f.r * f.r * f.r;
    const float wet = clamp01(0.2f + 0.6f * g_wsRainEff + (g_wsSnowEff > 0.01f ? 0.3f : 0.f) + (g_wsGround.ok ? 0.4f * g_wsGround.mudMul : 0.f));      // how wet the dirt is
    if (f.kind == 3) {                                                 // fine dirty spray: wets and hazes the glass, and leaves the speckle that builds up where the wipers never reach
        g_wsGlass.landMist(f.x1, f.y1, v * 0.6f, v * 0.4f, (float)f.tint);
        if (g_wsCnt.speckle < g_cfg.wsSpeckle) {
            const float sr = std::min(f.r * 0.55f, wsg::kSpeckleR * 0.95f);
            g_wsGlass.landDirt(f.x1, f.y1, sr, (float)f.tint, std::min(wet, 0.5f), 0.3f + 0.7f * g_wsSpdN, (int)kMudSpeckle); ++g_wsCnt.speckle;
        }
        return;
    }                                                    // fine dirty spray: wets and hazes the glass
    if (g_wsCnt.dirt >= g_cfg.wsMud) { g_wsGlass.addDirtVolume(f.x1, f.y1, v * 0.8f, (float)f.tint, 3.f); return; }                  // as many clods as the Mud setting allows: more dirt smears into the haze
    g_wsGlass.landDirt(f.x1, f.y1, f.r, (float)f.tint, wet, 0.3f + 0.7f * g_wsSpdN, f.variant); ++g_wsCnt.dirt;      // f.variant: the picture it was thrown as (clod, clump) is kept on the glass
}
void wsMudThrow(float power, int tint, bool spray, int wheel = -1) {   // wheel (0 FL, 1 FR, 2 RL, 3 RR): thrown by that tyre, so it leaves from its side                   // a burst of clods (or fine dirty spray) heads for the glass: off your own wheels, or thrown by a car ahead
    const float sz = g_cfg.wsMudSize;
    const bool own = wheel >= 0 || wsRnd() < 0.6f;
    float cx, cy, ox, oy;
    if (own) { const float side = wheel >= 0 ? ((wheel & 1) ? 0.73f : 0.27f) : (wsRnd() < 0.5f ? 0.27f : 0.73f); cx = std::max(0.05f, std::min(0.95f, side + wsRange(-0.22f, 0.22f))); cy = wsRange(0.42f, 0.84f); ox = side + wsRange(-0.05f, 0.05f); oy = 1.03f; }
    else     { cx = wsRange(0.12f, 0.88f); cy = wsRange(0.22f, 0.75f); ox = 0.5f + wsRange(-0.08f, 0.08f); oy = 0.42f + wsRange(-0.04f, 0.04f); }
    const int n = spray ? 7 + (int)(wsRnd() * 8.f * power) : 3 + (int)(wsRnd() * 5.f * power);
    const float baseDur = own ? 0.30f : 0.45f, spread = own ? 0.11f : 0.15f;
    for (int i = 0; i < n; ++i) {
        const bool lead = !spray && i == 0;
        WsFly f{}; f.kind = spray ? 3 : 1; f.mode = own ? 1 : 0; f.tint = tint; f.shade = wsRange(0.85f, 1.15f);
        f.r = (spray ? wsRange(0.0035f, 0.010f) : lead ? wsRange(0.032f, 0.062f) * std::sqrt(power) : wsRange(0.007f, 0.022f)) * sz;
        f.variant = lead ? ((int)(wsRnd() * 4.f) & 3) : spray ? kMudSpeckle : ((wsRnd() < 0.5f) ? kMudSpray : kMudSpray2);
        if (!lead && !spray && f.r > 0.016f) f.variant = (int)(wsRnd() * 4.f) & 3;                     // mid-size clods splat too
        f.x1 = std::max(0.02f, std::min(0.98f, cx + (wsRange(-1.f, 1.f) + wsRange(-1.f, 1.f)) * 0.5f * spread / g_wsAspect * 1.6f));
        f.y1 = std::max(0.05f, std::min(0.90f, cy + (wsRange(-1.f, 1.f) + wsRange(-1.f, 1.f)) * 0.5f * spread));
        f.x0 = ox + wsRange(-0.03f, 0.03f); f.y0 = oy + wsRange(-0.02f, 0.02f); f.arc = wsRange(-0.06f, 0.06f);
        f.dur = baseDur * wsRange(0.8f, 1.25f); f.t = -wsRange(0.f, 0.20f);
        g_wsFly.push_back(f);
    }
}
void wsWaterSplash(float power) {                                     // a tyre hit standing water: a wash of clear water is thrown up at the glass, blurs it and runs until the wipers clear it
    power = std::max(0.f, std::min(1.f, power));
    const int n = 10 + (int)(power * 34.f);
    for (int i = 0; i < n; ++i) {
        const float side = wsRnd() < 0.5f ? 0.27f : 0.73f;
        WsFly f{}; f.kind = 0; f.mode = 1; f.shade = 1.f; f.variant = 1;                                         // variant 1: lands with a wide wash of film, not a single bead
        f.r = (wsRnd() < 0.7f ? wsRange(0.003f, 0.009f) : wsRange(0.009f, 0.020f)) * (0.7f + 0.5f * power) * g_cfg.wsDropSize;
        f.x1 = std::max(0.03f, std::min(0.97f, side + (wsRange(-1.f, 1.f) + wsRange(-1.f, 1.f)) * 0.30f / g_wsAspect * 1.6f));
        f.y1 = 0.12f + 0.72f * std::pow(wsRnd(), 0.8f);
        f.x0 = side + wsRange(-0.05f, 0.05f); f.y0 = 1.03f; f.arc = wsRange(-0.06f, 0.06f);
        f.dur = wsRange(0.22f, 0.40f); f.t = -wsRange(0.f, 0.25f);
        g_wsFly.push_back(f);
    }
}
void wsFlyUpdate(float dt) {                                           // advance everything in flight, land what has arrived
    for (WsFly& f : g_wsFly) {
        f.t += dt / std::max(0.05f, f.dur);
        if (f.t < 1.f) continue;
        switch (f.kind) {
            case 0: wsAddWater(f.x1, f.y1, f.r, 0.f, g_cfg.wsDrops); if (f.variant == 1) wsGridAdd(g_wsFilm, f.x1, f.y1, 6.f, 0.55f); else wsGridAdd(g_wsFilm, f.x1, f.y1, 3.5f, (f.r < 0.0055f ? 0.30f : 0.55f) * (0.25f + 0.75f * g_wsRainEff * g_wsRainEff)); break;   // a splash lands as a wash, rain as a bead
            case 2: wsAddFlake(f.x1, f.y1, f.r, g_cfg.wsSnowMax); wsGridAdd(g_wsFilm, f.x1, f.y1, 4.f, 1.0f); break;
            default: wsMudLand(f); break;
        }
        f.kind = -1;
    }
    g_wsFly.erase(std::remove_if(g_wsFly.begin(), g_wsFly.end(), [](const WsFly& f) { return f.kind < 0; }), g_wsFly.end());
    if (g_wsFly.size() > 3000) g_wsFly.erase(g_wsFly.begin(), g_wsFly.begin() + (g_wsFly.size() - 3000));
}

void wsSync() {                                                        // match the particle sets to the INI
    const bool wantD = (g_cfg.wsMode & 1) != 0, wantM = (g_cfg.wsMode & 2) != 0;
    if (g_wsReset) {                                                   // new stage: clean glass, rain and mud arrive from here on
        g_wsGlass.clear(); g_wsDrops.clear(); g_wsMud.clear(); g_wsTrails.clear(); g_wsFly.clear();
        g_wsBow[0] = g_wsBow[1] = 0.f; g_wsRainAcc = g_wsSnowAcc = g_wsMudAcc = g_wsMicroAcc = 0.f; g_wsSprayAcc = 0.f; wsResetThrow(); g_wsReset = false; g_wsWipeT0 = GetTickCount(); wsHuntReset(); g_wsDirtCol = wsMudRgb(); g_wsGround = wsl::Ground(); g_wsGroundTick = 0; g_wsGroundSeen = false;
        g_wsRng = (g_wsRng ^ (uint32_t)GetTickCount()) | 1u;
    }
    if (g_wsResetWater) {                                              // next stage of the same rally: the water has dried, the mud is still there
        g_wsResetWater = false;
        g_wsGlass.clearWater(); g_wsDrops.clear(); g_wsTrails.clear(); g_wsFly.clear();
        g_wsBow[0] = g_wsBow[1] = 0.f; g_wsRainAcc = g_wsSnowAcc = g_wsMudAcc = g_wsMicroAcc = 0.f; g_wsSprayAcc = 0.f; wsResetThrow(); g_wsWipeT0 = GetTickCount(); wsHuntReset();
        g_wsGround = wsl::Ground(); g_wsGroundTick = 0; g_wsGroundSeen = false;
        g_wsRng = (g_wsRng ^ (uint32_t)GetTickCount()) | 1u;
    }
    if (!wantD) { g_wsGlass.clearWater(); g_wsDrops.clear(); g_wsTrails.clear(); }
    if (!wantM) { g_wsGlass.clearDirt(); g_wsMud.clear(); }
    g_wsGlass.cfg.maxBodies = std::max(300, std::min(6000, g_cfg.wsDrops + g_cfg.wsSnowMax + g_cfg.wsMud + g_cfg.wsSpeckle + g_cfg.wsMicro + 300));      // the caps added up, with room for rivulets
    g_wsGlass.cfg.maxDirtBodies = std::max(200, g_cfg.wsMud + g_cfg.wsSpeckle + 200);
    g_wsGlass.cfg.grimeLife = g_cfg.wsGrimeLife; g_wsGlass.cfg.snowMelt = g_cfg.wsSnowMelt;
    g_wsGlass.cfg.filmDry = g_cfg.wsFilmDecay;
}

// Wipers (emulated): the game's wiper pose is not exposed anywhere known, so two blades sweep on a timed cycle that you line up with the real ones
// (geometry in the ini, Ctrl+F7 to sync the timing, WiperDebug=1 to see them). Pose = pivot + length + angle range in glass space.
struct WsBlade { float px, py, len, a0, a1; };
void wsBlades(WsBlade (&b)[2]) {
    b[0] = {g_cfg.wsW1X, g_cfg.wsW1Y, g_cfg.wsW1Len, g_cfg.wsW1A0, g_cfg.wsW1A1};
    b[1] = {g_cfg.wsW2X, g_cfg.wsW2Y, g_cfg.wsW2Len, g_cfg.wsW2A0, g_cfg.wsW2A1};
    for (int i = 0; i < 2; ++i)                                        // WiperSource=1 and the hunter has found the real blade: its pose replaces the ini geometry
        if (g_cfg.wsWiperSource && g_wsModelBlade[i].ok) { b[i].px = g_wsModelBlade[i].px; b[i].py = g_wsModelBlade[i].py; b[i].len = g_wsModelBlade[i].len; }
}
// ---- the learned blade animation: kept per car in ForceFXWipers.dat next to the plugin ----
std::string wsPoseFile() { return g_dir + "ForceFXWipers.dat"; }
std::string wsPoseRead() { std::string t; if (FILE* f = fopen(wsPoseFile().c_str(), "rb")) { char b[4096]; size_t n; while ((n = fread(b, 1, sizeof(b), f)) > 0) t.append(b, n); fclose(f); } return t; }
void wsPoseLoadFor(const std::string& car) {                           // a different car: forget the old tables, take this car's from the file if it has been learned before
    const std::string text = wsPoseRead();
    for (int i = 0; i < 2; ++i) {
        g_wsPose[i].reset(); g_wsPoseSaved[i] = g_wsPoseNoted[i] = false; g_wsPoseFrames[i] = g_wsPoseMeshFrames[i] = 0;
        const int n = g_cfg.wsWiperPose ? g_wsPose[i].load(text, car, i) : 0;
        if (n > 0 && g_wsPose[i].ready()) { g_wsPoseSaved[i] = true; Note("WiperPose: blade %d: the stroke of this car's wiper was learned before (%d points), the glass is wiped along it from the start", i + 1, n); }
    }
    g_wsPoseCar = car;
}
void wsPoseSaveFor(int i) {
    if (g_wsPoseCar.empty()) return;
    std::string text = wsr::PoseTable::without(wsPoseRead(), g_wsPoseCar + "") ;      // (removes both blades; the other one is written back below)
    for (int b = 0; b < 2; ++b) if (g_wsPose[b].ready() || b == i) text += g_wsPose[b].save(g_wsPoseCar, b);
    if (FILE* f = fopen(wsPoseFile().c_str(), "wb")) { fwrite(text.data(), 1, text.size(), f); fclose(f); g_wsPoseSaved[i] = true; Note("WiperPose: blade %d: the stroke of the real wiper is learned and kept for this car", i + 1); }
}
void wsWiperUpdate() {
    WsBlade bl[2]; wsBlades(bl);
    const bool wet = g_wsRainEff > 0.02f || g_wsSnowEff > 0.02f;
    const bool active = g_cfg.wsWipers && (!g_cfg.wsWiperAuto || wet);
    float w = 0.f;
    if (active) {
        const float period = std::max(0.3f, g_cfg.wsWiperPeriod), cyc = period + std::max(0.f, g_cfg.wsWiperPause);
        const float t = std::fmod((float)(GetTickCount() - g_wsWipeT0) / 1000.f, cyc);
        if (t < period) w = 0.5f - 0.5f * std::cos(6.2832f * t / period);       // up and back, smooth at both ends
    }
    float wi[2] = {w, w};                                              // each blade's place in its stroke, 0 parked .. 1 top
    wsr::WiperRaw gw[2];
    const bool real = gwGet(gw);                                       // the game's own wiper object, while the hook is running: the real wipers, not a timed guess
    if (real) { wi[0] = gw[0].ok ? wsr::strokePhase(gw[0]) : 0.f; wi[1] = gw[1].ok ? wsr::strokePhase(gw[1]) : wi[0]; }
    g_wsWiperW = real ? 0.5f * (wi[0] + wi[1]) : w;
    g_wsPhaseReal = real;                                              // the stroke phase of each blade, for learning and playing back the blade's animation
    for (int i = 0; i < 2; ++i) { g_wsPhasePrev[i] = g_wsPhase[i]; g_wsPhase[i] = wi[i]; g_wsPhaseDir[i] = wsr::PoseTable::phaseDir(g_wsPhasePrev[i], g_wsPhase[i], g_wsPhaseDir[i]); }
    // Wiping by hand: the plugin's own blade sweeps while the car's wipers rest. If the car's wipers start moving (rain) they take over and the manual stroke ends.
    g_wsManualDrive = false;
    if (g_cfg.wsWipers && g_wsManual.active()) {
        if (g_wsWiperW > 0.02f) g_wsManual.cancel();
        else {
            const float mp = g_wsManual.phase((double)GetTickCount() / 1000.0, std::max(0.3f, g_cfg.wsWiperPeriod));
            if (mp >= 0.f) { wi[0] = wi[1] = mp; g_wsManualDrive = true; g_wsPhaseReal = false; }
        }
    }
    for (int i = 0; i < 2; ++i) {
        float ang = (bl[i].a0 + (bl[i].a1 - bl[i].a0) * wi[i]) * 0.0174533f;
        if (g_cfg.wsWiperSource && g_wsModelBlade[i].ok && !g_wsManualDrive) {            // the real blade: follow its angle, kept continuous across +-180 degrees
            const float prev = g_wsBladeInit ? g_wsBladeAng[i] : g_wsModelBlade[i].ang, d = g_wsModelBlade[i].ang - prev;
            ang = prev + std::atan2(std::sin(d), std::cos(d));
        }
        g_wsBladePrev[i] = g_wsBladeInit ? g_wsBladeAng[i] : ang; g_wsBladeAng[i] = ang;
    }
    g_wsBladeInit = true;
}
void wsWiperGhost(float dt) {                                          // lagging copies of each blade angle: the motion-blur wedge is drawn between them and the blade
    for (int i = 0; i < 2; ++i) {
        const float a = g_wsBladeAng[i];
        for (int k = 0; k < 2; ++k) {
            const float tau = k == 0 ? 0.035f : 0.080f; float& g = g_wsGhost[i][k];
            if (std::fabs(g - a) > 1.0f) g = a; else g += (a - g) * (1.f - std::exp(-dt / tau));
        }
    }
}
// WiperKey (Ctrl + key): wipe by hand. Tap = one stroke, tap again while it moves = keep wiping, tap once more = stop after this stroke.
void wsManualWiperPress() {
    if (!g_cfg.wsWipers) { Logf("wipers: the key does nothing while Wipers=0"); return; }
    if (g_wsWiperW > 0.02f && !g_wsManual.active()) { Logf("wipers: the car's own wipers are already moving"); return; }
    g_wsManual.press((double)GetTickCount() / 1000.0);
    Logf("wipers by hand: %s", g_wsManual.mode == wsr::ManualWiper::Continuous ? "keep wiping (press again to stop)" : (g_wsManual.mode == wsr::ManualWiper::Single ? "one stroke" : "stopped"));
}
void wsSyncWipers() { g_wsWipeT0 = GetTickCount(); g_wsBladeInit = false; Logf("wiper cycle synced to now (Ctrl+F7): the real wipers should be starting their upward stroke"); }

// The wipers move what is on the glass, they never delete it (see Glass::wipe): water, snow and dirt in the way are pushed ahead of the rubber, a thin
// smear stays behind and the rest piles up at the edges of the glass. Here the rubber's two positions (this frame and last) are turned into a sweep.
void wsWipe(float W, float H) {
    if (!g_cfg.wsWipers) return;
    WsBlade bl[2]; wsBlades(bl);
    for (int bi = 0; bi < 2; ++bi) {
        // Where the rubber is now and where it was in the last frame, as two end points each. Whatever lies between those two positions was wiped,
        // so the real blade's length, the rake of the glass and the perspective are all already in the numbers.
        wsl::Seg cur{}, prev{}; bool have = false;
        const bool usePose = g_cfg.wsWiperPose && g_wsPhaseReal && !g_wsManualDrive;
        if (g_cfg.wsWiperSource && g_wsModelBlade[bi].ok && !g_wsManualDrive) {
            cur = g_wsModelBlade[bi].seg; prev = g_wsSegPrev[bi]; have = g_wsSegHave[bi];
            g_wsSegPrev[bi] = cur; g_wsSegHave[bi] = true;
            if (usePose) {                                             // the real blade is in view: learn its stroke, and check what was learned against it
                wsr::PoseTable& pt = g_wsPose[bi]; wsr::PoseSeg pred{};
                if (pt.ready() && pt.at(g_wsPhaseDir[bi], g_wsPhase[bi], pred)) {
                    const float e = std::max(std::fabs(pred.ox * W - cur.ox), std::fabs(pred.oy * H - cur.oy)) / H;
                    g_wsPoseErr[bi] += (std::min(e, 1.f) - g_wsPoseErr[bi]) * 0.02f;
                    if (g_wsPoseErr[bi] > 0.08f && ++g_wsPoseBad[bi] > 120) { pt.reset(); g_wsPoseSaved[bi] = g_wsPoseNoted[bi] = false; g_wsPoseMeshFrames[bi] = 0; g_wsPoseBad[bi] = 0; g_wsPoseErr[bi] = 0.f; Note("WiperPose: blade %d: what was learned did not match the blade, learning again", bi + 1); }
                    else if (g_wsPoseErr[bi] < 0.05f) g_wsPoseBad[bi] = 0;
                }
                pt.observe(g_wsPhaseDir[bi], g_wsPhase[bi], wsr::PoseSeg{cur.ix / W, cur.iy / H, cur.ox / W, cur.oy / H}); ++g_wsPoseMeshFrames[bi];
                if (pt.ready() && g_wsPoseMeshFrames[bi] > 300 && !g_wsPoseSaved[bi]) wsPoseSaveFor(bi);
            }
        } else if (usePose && g_wsPose[bi].ready()) {                  // no blade in view: the stroke that was learned, at the game's own phase
            wsr::PoseSeg a{}, b{};
            if (g_wsPose[bi].at(g_wsPhaseDir[bi], g_wsPhase[bi], b) && g_wsPose[bi].at(g_wsPhaseDir[bi], g_wsPhasePrev[bi], a)) {
                cur = wsl::Seg{b.ix * W, b.iy * H, b.ox * W, b.oy * H}; prev = wsl::Seg{a.ix * W, a.iy * H, a.ox * W, a.oy * H}; have = true; g_wsSegHave[bi] = false;
                if (!g_wsPoseNoted[bi]) { g_wsPoseNoted[bi] = true; Note("WiperPose: blade %d is not in view, the glass is wiped along its learned stroke instead of the ini's fan", bi + 1); }
                ++g_wsPoseFrames[bi];
            }
        } else {                                                       // the emulated blade from the ini: a straight arm turning about its pivot
            g_wsSegHave[bi] = false;
            if (bl[bi].len <= 0.f) continue;
            const float pxv = bl[bi].px * W, pyv = bl[bi].py * H, L = bl[bi].len * H, in = std::max(0.f, std::min(0.9f, g_cfg.wsWiperInner));
            auto at = [&](float a) { const float c = std::cos(a), sn = -std::sin(a); return wsl::Seg{pxv + c * L * in, pyv + sn * L * in, pxv + c * L, pyv + sn * L}; };
            cur = at(g_wsBladeAng[bi]); prev = at(g_wsBladePrev[bi]); have = true;
        }
        if (!have || wsl::bladeMotion(prev, cur, 0.35f * W) != 1) continue;     // parked, or a jump (settings reloaded, a different blade): no sweep this frame
        const float k = 1.f / H;                                       // pixels -> glass space (lengths in glass heights, x already times the aspect)
        const float before = g_wsGlass.moved;
        g_wsGlass.wipe(wsr::Sweep{wsr::Seg{prev.ix * k, prev.iy * k, prev.ox * k, prev.oy * k}, wsr::Seg{cur.ix * k, cur.iy * k, cur.ox * k, cur.oy * k}});
        const float moved = g_wsGlass.moved - before;
        if (moved > 0.f) { g_wsWiped++; if (g_cfg.wsWiperBow) g_wsBow[bi] = std::min(1.5f, g_wsBow[bi] + moved * 4.0e6f); }          // the ridge in front of the blade, drawn from what it moved
    }
}

// The renderer draws lists of drops and mud, not the glass itself: rebuild them from it (positions, sizes and shapes stay fixed per body, so nothing flickers).
void wsSyncView() {
    g_wsDrops.clear(); g_wsMud.clear();
    for (const wsg::Body& b : g_wsGlass.bodies) {
        const float v = b.vol(); if (!(v > 1e-14f)) continue;
        const float r = std::cbrt(v), df = b.d / v, sf = b.s / v;
        if (df >= 0.4f) {                                              // dirt: a clod or a smear (slush when there is snow in it)
            const wsg::MudLook ml = wsg::mudLook(b);
            WsMud m{}; m.x = b.x; m.y = b.y; m.r = r; m.rot = b.rot; m.age = std::max(b.age, 0.4f); m.fade = ml.fade; m.stretch = ml.stretch; m.shade = ml.shade;
            m.variant = ml.variant; m.tint = sf > 0.2f ? (int)wsl::kSlush : std::max(0, std::min((int)wsl::kTints - 1, (int)std::lround(b.tint))); m.dying = false;
            g_wsMud.push_back(m); continue;
        }
        WsDrop d{}; d.x = b.x; d.y = b.y; d.r = r; d.vx = b.vx; d.vy = b.vy; d.age = b.age; d.tx = b.x; d.ty = b.y; d.tr = r; d.rot = b.rot; d.asp = b.asp; d.var = b.var & 3; d.sliding = b.running;
        if (sf >= 0.4f) {                                              // snow: a flake that melts
            d.kind = 1; d.melt0 = std::max(1.f, g_wsGlass.cfg.snowMelt); d.melt = d.melt0 * (b.s0 > 0.f ? std::min(1.f, b.s / b.s0) : 1.f); d.thr = 1.f;
        } else if (r < g_wsGlass.cfg.rMicro) { d.kind = 2; d.melt0 = d.melt = 100.f; }       // a tiny droplet
        else { d.kind = 0; d.thr = 0.5f; }
        g_wsDrops.push_back(d);
    }
}

// The surface scan says what is under each tyre. Read it ten times a second and smooth it, so one tyre on a verge does not flip the glass.
void wsGroundUpdate(float dt) {
    if (!g_cfg.wsGround || !g_hostIds) { g_wsGround = wsl::Ground(); for (wsl::Ground& g : g_wsGroundW) g = wsl::Ground(); return; }
    const DWORD now = GetTickCount();
    if (now - g_wsGroundTick >= 100) {
        g_wsGroundTick = now;
        int ids[4] = {-1, -1, -1, -1};
        if (g_hostIds(ids)) {
            const bool changed = memcmp(ids, g_wsGroundIds, sizeof(ids)) != 0;
            memcpy(g_wsGroundIds, ids, sizeof(ids)); g_wsGroundSeen = true; g_wsGroundGood = now;
            static DWORD lastLog = 0;
            if (changed && now - lastLog > 1500) {
                lastLog = now;
                const wsl::Ground t = wsl::groundFromIds(ids, g_wsMat, wsl::GroundCfg{g_cfg.wsMudDry, g_cfg.wsMudDamp, g_cfg.wsMudWet, g_cfg.wsMudSnow});
                Logf("windscreen ground: FL %s | FR %s | RL %s | RR %s  ->  loose %.2f wetMul %.2f spray %.2f dust %.2f snow %.2f", g_wsMat.name(ids[0]), g_wsMat.name(ids[1]), g_wsMat.name(ids[2]), g_wsMat.name(ids[3]),
                     t.loose, t.mudMul, t.spray, t.dust, t.snow);
            }
        } else if (now - g_wsGroundGood > 1500) g_wsGroundSeen = false;        // the scan has not had all four tyres for a while
    }
    if (!g_wsGroundSeen) { g_wsGround = wsl::Ground(); for (wsl::Ground& g : g_wsGroundW) g = wsl::Ground(); return; }          // no scan yet: the heave-based estimate and the stage's wetness are used instead
    const wsl::Ground t = wsl::groundFromIds(g_wsGroundIds, g_wsMat, wsl::GroundCfg{g_cfg.wsMudDry, g_cfg.wsMudDamp, g_cfg.wsMudWet, g_cfg.wsMudSnow});
    wsl::smoothGround(g_wsGround, t, 1.f - std::exp(-dt / 0.5f));
    for (int w = 0; w < 4; ++w) {                                      // and each tyre alone, for what a spinning tyre throws
        const int one[4] = {g_wsGroundIds[w], g_wsGroundIds[w], g_wsGroundIds[w], g_wsGroundIds[w]};
        wsl::smoothGround(g_wsGroundW[w], wsl::groundFromIds(one, g_wsMat, wsl::GroundCfg{g_cfg.wsMudDry, g_cfg.wsMudDamp, g_cfg.wsMudWet, g_cfg.wsMudSnow}), 1.f - std::exp(-dt / 0.25f));
    }
}

void wsStep(float dt, float W, float H) {
    const float aspect = H / W; g_wsAspect = W / H;
    // telemetry -> glass conditions: speed (km/h) is the airflow, the high-passed heave is road roughness (loose surface), sway = cornering
    const float spd = g_in.speed.load();
    const float spdN = clamp01(spd / std::max(10.f, g_cfg.wsSpeedRef));
    g_wsRough += (std::fabs(g_in.heaveHp.load()) - g_wsRough) * std::min(1.f, dt * 1.5f);
    const float loose = clamp01(g_wsRough / std::max(0.01f, g_cfg.wsRoughRef));
    g_wsSpdN = spdN; g_wsLoose = loose;
    const float wind = spdN * g_cfg.wsWind;
    static DWORD lastGW = 0;
    if (GetTickCount() - lastGW > 250) { lastGW = GetTickCount(); g_wsGW = wsReadGameWeather(); }
    const bool useGame = g_cfg.wsRainSource && g_wsGW.ok;
    if (g_wsRuleRain >= 0.f) g_wsRainEff = g_wsRuleRain;                       // explicit override for this stage
    else if (useGame) g_wsRainEff = (g_wsGW.sky == 3) ? g_cfg.wsRainLight : (g_wsGW.sky == 4) ? g_cfg.wsRainHeavy : 0.f;   // the game's own sky type
    else g_wsRainEff = g_cfg.wsRainLevel;
    g_wsSnowEff = useGame ? ((g_wsGW.sky == 6) ? g_cfg.wsSnowLight : (g_wsGW.sky == 7) ? g_cfg.wsSnowHeavy : 0.f) : g_cfg.wsSnowLevel;
    const bool snowy = g_wsSnowEff > 0.01f;
    const float wetMul = useGame ? (snowy ? g_cfg.wsMudSnow : g_wsGW.wet == 0 ? g_cfg.wsMudDry : g_wsGW.wet == 1 ? g_cfg.wsMudDamp : g_cfg.wsMudWet) : 1.f;   // mud needs a wet road
    if (g_cfg.wsWetFromGame) {                                         // experiment: is the game drawing its own wet overlay right now?
        const bool wetNow = (GetTickCount() - g_wsGameTick.load()) < 300;
        g_wsWet += ((wetNow ? 1.f : 0.f) - g_wsWet) * std::min(1.f, dt * 0.5f);
    } else g_wsWet = 1.f;
    if (g_hostCarKey && (g_wsLastCar.empty() || GetTickCount() < g_wsCarCheckUntil)) {   // a different car starts with a clean windscreen
        const std::string k = g_hostCarKey();
        if (!k.empty() && k != g_wsLastCar) {
            if (wsl::carChanged(g_wsLastCar, k)) { g_wsReset = true; Logf("windscreen: a different car, glass cleaned"); }
            g_wsLastCar = k; wsPoseLoadFor(k);
        }
    }
    wsGroundUpdate(dt);
    const bool gnd = g_cfg.wsGround && g_wsGround.ok;                   // the glass follows what the tyres are on
    wsHuntPose(W, H);
    wsWiperUpdate();

    // ---- arrivals ----
    if ((g_cfg.wsMode & 1) && g_cfg.wsDrops > 0) {                     // rain impacts, more of them the faster you drive
        const float rainRate = g_cfg.wsRain * g_wsRainEff * (0.2f + 0.8f * std::pow(spdN, 0.8f)) * g_wsWet;
        g_wsDbgRain = rainRate; g_wsRainAcc += rainRate * dt;
        for (int guard = 0; g_wsRainAcc >= 1.f && guard < 50; ++guard) {
            g_wsRainAcc -= 1.f;
            const float u = wsRnd();                                                         // many small beads, some medium, a few big flat pools
            const float pl = 0.03f + 0.10f * g_wsRainEff;                                  // a few big drops, more of them in heavier rain
            float r = u < 0.62f ? wsRange(0.0016f, 0.0050f) : u < 1.f - pl ? wsRange(0.0050f, 0.0105f) : wsRange(0.0105f, 0.0165f + 0.005f * g_wsRainEff);
            const float tx = wsRange(0.03f, 0.97f), ty = 0.06f + 0.74f * std::pow(wsRnd(), 0.85f), rr = r * g_cfg.wsDropSize;
            if (g_cfg.wsFly && rr >= 0.0032f) {                                            // it comes from somewhere: from above when you are slow, from the vanishing point when you are fast
                WsFly f{}; f.kind = 0; f.mode = 0; f.r = rr; f.x1 = tx; f.y1 = ty; f.shade = 1.f;
                const float fast = clamp01(spdN * 1.4f);
                f.x0 = tx * (1.f - fast) + (0.5f + wsRange(-0.04f, 0.04f)) * fast; f.y0 = (-0.25f) * (1.f - fast) + 0.40f * fast;
                f.dur = g_cfg.wsFlyTime * wsRange(0.7f, 1.3f) * (1.15f - 0.4f * fast); f.t = -wsRange(0.f, 0.6f / std::max(1.f, rainRate) + 0.02f);
                g_wsFly.push_back(f);
            } else { wsAddWater(tx, ty, rr, 0.f, g_cfg.wsDrops); wsGridAdd(g_wsFilm, tx, ty, 3.f, 0.12f + 0.45f * g_wsRainEff * g_wsRainEff); }
        }
        if (g_cfg.wsMicro > 0) {                                       // the fine speckle of tiny droplets that makes wet glass look wet
            g_wsMicroAcc += g_cfg.wsMicroRate * g_wsRainEff * (0.5f + 0.5f * spdN) * g_wsWet * dt;
            for (int guard = 0; g_wsMicroAcc >= 1.f && guard < 80; ++guard) {
                g_wsMicroAcc -= 1.f;
                const float mx = wsRange(0.02f, 0.98f), my = wsRange(0.04f, 0.86f);
                wsAddMicro(mx, my, wsRange(0.0006f, 0.0020f) * g_cfg.wsDropSize, g_cfg.wsMicro); wsGridAdd(g_wsFilm, mx, my, 3.f, 0.04f + 0.13f * g_wsRainEff * g_wsRainEff);
            }
        }
    }
    if ((g_cfg.wsMode & 1) && snowy && g_cfg.wsSnowMax > 0) {          // snow flakes landing
        g_wsSnowAcc += g_cfg.wsSnowRate * g_wsSnowEff * (0.3f + 0.7f * std::pow(spdN, 0.7f)) * dt;
        for (int guard = 0; g_wsSnowAcc >= 1.f && guard < 30; ++guard) {
            g_wsSnowAcc -= 1.f;
            const float fx = wsRange(0.03f, 0.97f), fy = 0.06f + 0.74f * std::pow(wsRnd(), 0.85f), fr = (0.006f + 0.020f * wsRnd() * wsRnd()) * g_cfg.wsSnowSize;
            if (g_cfg.wsFly) {
                WsFly f{}; f.kind = 2; f.mode = 0; f.r = fr; f.x1 = fx; f.y1 = fy; f.shade = 1.f; f.x0 = 0.5f + wsRange(-0.05f, 0.05f) + (fx - 0.5f) * 0.1f; f.y0 = 0.38f + wsRange(-0.04f, 0.04f);
                f.dur = g_cfg.wsFlyTime * wsRange(1.1f, 2.0f); f.t = -wsRange(0.f, 0.3f); g_wsFly.push_back(f);
            } else wsAddFlake(fx, fy, fr, g_cfg.wsSnowMax);
        }
    }
    const float splash = g_wsSplash.exchange(0.f);
    const float waterHit = g_wsWaterHit.exchange(0.f);
    if (g_cfg.wsMode != 0 && waterHit > 0.05f) wsWaterSplash(waterHit);
    if (g_cfg.wsMode & 2) {
        const float lg = gnd ? g_wsGround.loose * (0.75f + 0.25f * loose) : loose;   // what the tyres can throw; bumps shake a little more loose
        const float mudRate = g_cfg.wsMudRate * g_wsMudMul * (gnd ? g_wsGround.mudMul : wetMul) / 60.f * spdN * std::pow(lg, 1.5f) * (1.f + 0.5f * std::min(1.f, std::fabs(g_in.sway.load())));   // speed on loose, wet ground, more when cornering
        g_wsDbgMud = mudRate * 60.f; g_wsMudAcc += mudRate * dt;
        auto clodTint = [&]() { return gnd ? wsl::pickTint(g_wsGround.clod, wsRnd(), snowy ? (int)wsl::kSlush : (int)wsl::kMud) : (snowy ? 1 : 0); };   // thrown snow is grey slush
        auto fineTint = [&]() { return gnd ? wsl::pickTint(g_wsGround.fine, wsRnd(), (int)wsl::kSpray) : (snowy ? 1 : 0); };
        for (int guard = 0; g_wsMudAcc >= 1.f && guard < 8; ++guard) { g_wsMudAcc -= 1.f; wsMudThrow(1.f, clodTint(), false); }
        if (splash > 0.05f) { wsMudThrow(std::min(1.8f, 0.6f + splash * 0.5f), clodTint(), false); if (splash > 0.6f) wsMudThrow(1.f, fineTint(), true); }   // landing / impact
        float sprayPot;                                                // dirty water, or dust on a dry loose road, thrown up behind the tyres
        if (gnd) sprayPot = std::max(g_wsGround.spray + 0.8f * g_wsGround.dust, g_wsRainEff * 0.35f);
        else sprayPot = std::max(useGame ? (g_wsGW.wet == 2 ? 1.f : g_wsGW.wet == 1 ? 0.4f : 0.f) : 0.f, g_wsRainEff * 0.7f);
        const float sprayRate = g_cfg.wsSpray * sprayPot * g_wsMudMul * 0.9f * std::pow(spdN, 1.5f) * (gnd ? 0.5f + 0.5f * std::min(1.f, lg + 0.3f) : 0.4f + 0.6f * std::min(1.f, loose + 0.3f));
        g_wsSprayAcc += sprayRate * dt;
        for (int guard = 0; g_wsSprayAcc >= 1.f && guard < 4; ++guard) { g_wsSprayAcc -= 1.f; wsMudThrow(1.f, fineTint(), true); }

        // ---- wheelspin, slides and lock-ups: a tyre that digs on loose ground flicks it up, standing still or not (the rolling throw above needs speed).
        //      Each tyre throws what is under it, from its own side, as hard as the plugin's tyre model says it is spinning, sliding or locked.
        if (!g_airborne.load()) {
            float sp[4], sl[4], lk[4];
            for (int i = 0; i < 4; ++i) { sp[i] = g_in.spin[i].load(); sl[i] = g_in.slide[i].load(); lk[i] = g_in.lock[i].load(); }
            wsl::Ground fb[4];
            const wsl::Ground* G = g_wsGroundW;
            if (!gnd) {                                                // no surface scan: the road roughness and the stage's wetness stand in for all four
                wsl::Ground f; f.ok = true; f.loose = loose; f.mudMul = wetMul; f.spray = sprayPot; f.dust = (useGame && g_wsGW.wet == 0) ? 0.5f * loose : 0.f;
                for (wsl::Ground& g : fb) g = f; G = fb;
            }
            const wsl::TyreThrow th = wsl::tyreThrow(G, sp, sl, lk);
            for (int w = 0; w < 4; ++w) {
                g_wsThrowAcc[0][w] += th.clod[w] * g_wsMudMul * dt; g_wsThrowAcc[1][w] += th.fine[w] * g_wsMudMul * dt;
                auto tint = [&](bool fine) { return gnd ? wsl::pickTint(fine ? g_wsGroundW[w].fine : g_wsGroundW[w].clod, wsRnd(), fine ? (int)wsl::kSpray : (int)wsl::kMud) : (snowy ? 1 : 0); };
                for (int guard = 0; g_wsThrowAcc[0][w] >= 1.f && guard < 6; ++guard) { g_wsThrowAcc[0][w] -= 1.f; wsMudThrow(1.f, tint(false), false, w); }
                for (int guard = 0; g_wsThrowAcc[1][w] >= 1.f && guard < 10; ++guard) { g_wsThrowAcc[1][w] -= 1.f; wsMudThrow(1.f, tint(true), true, w); }
                g_wsThrowAcc[0][w] = std::min(g_wsThrowAcc[0][w], 3.f); g_wsThrowAcc[1][w] = std::min(g_wsThrowAcc[1][w], 3.f);   // a hitch (a long frame) never turns into a flood
            }
        } else for (auto& r : g_wsThrowAcc) for (float& v : r) v = 0.f;   // nothing is thrown at the glass while the wheels are in the air
    }

    // ---- the glass: what has arrived lands, the wipers move it, the car's telemetry moves it, and the renderer's lists are rebuilt ----
    LARGE_INTEGER perfT0; QueryPerformanceCounter(&perfT0);
    wsCountBodies();
    wsFlyUpdate(dt);
    g_wsGlass.aspect = W / H;
    wsWipe(W, H); wsWiperGhost(dt);
    for (int i = 0; i < 2; ++i) g_wsBow[i] *= std::exp(-dt * 1.6f);
    wsg::Env env;
    env.speedKmh = spd; env.surge = g_in.surge.load() * (float)g_cfg.wsSignSurge; env.sway = g_in.sway.load() * (float)g_cfg.wsSignSway;     // + surge = speeding up, + sway = accelerating to the right
    env.shock = std::fabs(g_in.heaveHp.load()); env.airborne = g_airborne.load(); env.rain = g_wsRainEff; env.snow = g_wsSnowEff;
    g_wsGlass.step(dt, env);
    wsSyncView();
    { const double ms = wsMsSince(perfT0); g_wsPerf.simSum += ms; g_wsPerf.simMax = std::max(g_wsPerf.simMax, ms); ++g_wsPerf.simN; }
    static DWORD lastStat = 0; const DWORD nowT = GetTickCount();
    if (nowT - lastStat > 10000) {                                     // every ten seconds: what is on the glass, and the inputs that move it (to check their signs and scale in the log)
        lastStat = nowT; wsr::WiperRaw gwr[2]; const bool realW = gwGet(gwr);
        Logf("windscreen glass: %d bodies (%d running), film max %.2f, dirt max %.2f, water %.2e snow %.2e dirt %.2e, ran off %.2e | speed %.0f km/h surge %+.2f sway %+.2f shock %.2f | real wipers %s%s | wipes: blade1 %s blade2 %s, %u sweeps, %u pushed %u smeared",
             (int)g_wsGlass.bodies.size(), g_wsGlass.runners(), g_wsGlass.filmMax(), g_wsGlass.dirtMax(), g_wsGlass.waterVolume(), g_wsGlass.snowVolume(), g_wsGlass.dirtVolume(), g_wsGlass.drained,
             spd, env.surge, env.sway, env.shock, realW ? "yes" : "no", realW ? (gwr[0].ok ? "" : " (blade A not valid)") : " (timed emulation)",
             g_wsModelBlade[0].ok ? "from the car's mesh" : "emulated (ini geometry)", g_wsModelBlade[1].ok ? "from the car's mesh" : (g_cfg.wsW2Len > 0.f ? "emulated (ini geometry)" : "off"),
             (unsigned)g_wsGlass.sweeps, (unsigned)g_wsGlass.pushedN, (unsigned)g_wsGlass.smearedN,
             100.f * g_wsGlass.sweptShare(0.f, 0.333f), 100.f * g_wsGlass.sweptShare(0.333f, 0.667f), 100.f * g_wsGlass.sweptShare(0.667f, 1.f));
        const WsPerf& pf = g_wsPerf;
        Logf("windscreen cpu: glass step avg %.3f ms max %.3f ms (%d frames) | whole windscreen frame incl. draw calls avg %.3f ms max %.3f ms (%d frames) | %.1f%% of a 60 Hz frame on average",
             pf.simN ? pf.simSum / pf.simN : 0.0, pf.simMax, pf.simN, pf.frameN ? pf.frameSum / pf.frameN : 0.0, pf.frameMax, pf.frameN, pf.frameN ? 100.0 * (pf.frameSum / pf.frameN) / 16.67 : 0.0);
        static int noted = 0;                                          // the same numbers in the main ForceFX.log (it is what gets sent in), but only the first few minutes
        if (noted < 30 && (g_wsGlass.sweeps > 0 || !g_wsGlass.bodies.empty())) {
            ++noted;
            Note("windscreen: blade1 %s blade2 %s | glass wiped so far top %.0f%% mid %.0f%% bottom %.0f%% | %d bodies | glass step avg %.2f max %.2f ms, whole windscreen frame avg %.2f max %.2f ms (%d frames)",
                 g_wsModelBlade[0].ok ? "mesh" : (g_cfg.wsWiperPose && g_wsPhaseReal && g_wsPose[0].ready() ? "learned-stroke" : "emulated"),
                 g_wsModelBlade[1].ok ? "mesh" : (g_cfg.wsWiperPose && g_wsPhaseReal && g_wsPose[1].ready() ? "learned-stroke" : (g_cfg.wsW2Len > 0.f ? "emulated" : "off")),
                 100.f * g_wsGlass.sweptShare(0.f, 0.333f), 100.f * g_wsGlass.sweptShare(0.333f, 0.667f), 100.f * g_wsGlass.sweptShare(0.667f, 1.f), (int)g_wsGlass.bodies.size(),
                 pf.simN ? pf.simSum / pf.simN : 0.0, pf.simMax, pf.frameN ? pf.frameSum / pf.frameN : 0.0, pf.frameMax, pf.frameN);
        }
        g_wsPerf = WsPerf();
    }
}
