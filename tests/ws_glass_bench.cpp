// Performance tool, not a test: how much CPU the windscreen layer (camera/ws_glass.hpp) takes per frame, in scenarios from light rain to every cap full. Prints the mean, the
// median, the 99th percentile and the worst frame of the glass work (landings, both wipers, the step). It does not measure the renderer or the GPU: for those the plugin's own
// log line "windscreen cpu:" every ten seconds gives the real numbers in the game. Build and run:
//   g++ -std=c++17 -O2 ws_glass_bench.cpp -o ws_glass_bench && ./ws_glass_bench
// (Rare single frames of several milliseconds are the operating system interrupting the program, not the model: the same phase costs a fraction of that on all other frames.)
#include <chrono>
#include <cstdio>
#include <algorithm>
#include <vector>
#include "../camera/ws_glass.hpp"
using namespace ffx::cam; using namespace std::chrono;
struct Stat { std::vector<double> v; void add(double x){v.push_back(x);} void print(const char*n){ std::sort(v.begin(),v.end()); double s=0; for(double x:v)s+=x; printf("%-46s mean %.3f ms  p50 %.3f  p99 %.3f  max %.3f\n",n,s/v.size(),v[v.size()/2],v[(size_t)(v.size()*0.99)],v.back()); } };
static double ms(steady_clock::time_point a){ return duration<double,std::milli>(steady_clock::now()-a).count(); }
// scenario: rates are landings per second; wipers 0/1/2 blades
static void run(const char*name,float rainRate,float microRate,float snowRate,float mudRate,float mistRate,int blades,float kmh,int maxBodies,int frames=3600){
  wsg::Glass g; g.aspect=16.f/9.f; g.cfg.maxBodies=maxBodies; wsg::BladeTracker bt[2]; wsr::Rng r; r.s=5u; Stat st; Stat stStep,stWipe,stLand;
  wsg::Env e; e.speedKmh=kmh; e.rain=rainRate>0?1.f:0.f; e.surge=0.2f; e.sway=0.3f; e.shock=0.2f;
  for(int f=0;f<frames;++f){
    const float dt=1.f/60.f; auto t0=steady_clock::now();
    auto acc=[&](float rate,auto fn){ float lam=rate*dt; int n=(int)lam; if(r.next()<lam-n)++n; for(int k=0;k<n;++k) fn(); };
    acc(rainRate,[&]{ g.landWater(r.next(),r.next(),0.003f+0.0095f*r.next()*r.next()); });
    acc(microRate,[&]{ g.landWater(r.next(),r.next(),0.0015f); });
    acc(snowRate,[&]{ g.landSnow(r.next(),r.next(),0.003f+0.005f*r.next()); });
    acc(mudRate,[&]{ g.landDirt(r.next(),0.4f+0.5f*r.next(),0.006f+0.016f*r.next(),0.f,0.6f,0.8f); });
    acc(mistRate,[&]{ g.landMist(r.next(),r.next(),8e-8f,5e-8f,0.f); });
    double tl=ms(t0); auto t1=steady_clock::now();
    for(int b=0;b<blades;++b) bt[b].update(g, 0.5f-0.5f*std::cos((f/60.f)*4.4f+b*0.05f));
    double tw=ms(t1); auto t2=steady_clock::now();
    g.step(dt,e); double ts=ms(t2);
    if(f>600){ st.add(tl+tw+ts); stStep.add(ts); stWipe.add(tw); stLand.add(tl);} 
  }
  printf("--- %s  (bodies at end %zu, cap %d)\n",name,g.bodies.size(),maxBodies);
  st.print("  total per frame"); stLand.print("    landings"); stWipe.print("    wipers"); stStep.print("    step");
}
int main() {
    //   name, rain, micro, snow, mud, mist landings per second, wiper blades, km/h, body cap, frames
    run("light rain, 70 km/h, 2 wipers", 50, 14, 0, 0, 0, 2, 70, 900);
    run("heavy rain, 150 km/h, 2 wipers", 110, 80, 0, 0, 180, 2, 150, 1500);
    run("snow, 60 km/h, 2 wipers", 0, 0, 40, 0, 0, 2, 60, 1500);
    run("gravel launch (mud and spray), no wipers", 0, 0, 0, 12, 60, 0, 70, 1500);
    run("rain + snow + mud, 1500 bodies, 2 wipers", 110, 80, 40, 12, 180, 2, 150, 1500);
    run("default settings full: 4000 micro + heavy rain, 2 wipers", 110, 420, 0, 0, 180, 2, 150, 4700, 5400);
    run("default settings full: snow + mud + micro, 2 wipers", 0, 300, 40, 12, 120, 2, 100, 4700, 5400);
    run("idle: nothing on the glass", 0, 0, 0, 0, 0, 0, 100, 4700, 1800);
    return 0;
}
