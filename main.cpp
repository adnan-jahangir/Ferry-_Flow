// =============================================================================
//  FerryFlow Captain 3D  -  "Strait Crossing" Edition  (v3.0)
//  C++ / OpenGL 1.x fixed function / GLUT or freeglut + procedural marine audio
// =============================================================================
//  v3.0 additions
//   * MV "সিআরের দোয়া" (CR-ER DOA): Bangladeshi river-launch styling, open
//     galleries, life rings, bunting, Bangladesh flag, Bangla name boards
//   * Harbour signboards with the ghat names in Bangla and English
//   * Strait widened: the two ghats are now ~4.4 km apart
//   * Tidal chars (sandbars) that dry out at low tide + echo sounder
//   * Hilsa fishing nets with angry fishermen, local boats (painted trawlers,
//     a country boat under sail, a speedboat cutting across your bow) and a
//     rival passenger launch, MV SONAR TORI, running the same crossing
//   * Hull damage model (scrapes, list, power loss, repairs in port)
//   * Goat on board (J), seasick passengers, late runners chasing you in a
//     dinghy, seagulls that steal snacks (the horn scares them off)
//   * Kalbaishakhi squall (K), day/night cycle (Y), searchlight (L),
//     planar ship shadow (stencil) and water reflection (B toggles both)
// =============================================================================
//  The whole world now uses real units: metres, seconds, m/s (shown in knots).
//   * 42 m passenger ferry, 1.75 m people, 4.5 m cars, 20 ft ISO containers
//   * Two harbours ~4.4 km apart on opposite shores of a strait, with a
//     north/south shipping lane (container ship + car carrier) to cross
//   * Ocean: 14-component Pierson-Moskowitz wind-sea spectrum, deep-water
//     dispersion (w^2 = g k), Gerstner crests, whitecaps from wind speed,
//     wave shelter behind breakwaters, near shores and in island lee
//   * Ship: surge / sway / yaw manoeuvring model (Nomoto yaw response, prop
//     wash over the rudder, bow thruster, windage, tidal current) and
//     heave / pitch / roll as damped oscillators driven by waves sampled
//     along the 42 m hull (a long hull filters out short waves, like a real one)
//   * Weather: Clear day / Sunset / Overcast rain / Night storm with smooth
//     transitions: wind, sea state, cloud deck, rain, visibility, lightning
//     whose thunder arrives distance / 343 m/s later
//   * Kelvin wake (19.47 deg), wind-blown funnel smoke, bow spray, COLREG
//     navigation lights with correct visibility sectors, IALA-A buoyage
//
//  Build:
//    Windows (MinGW) : g++ -O2 ferryflow3d.cpp -o ferryflow3d -lfreeglut -lopengl32 -lglu32 -lwinmm
//    Windows (MSVC)  : cl /O2 /EHsc ferryflow3d.cpp freeglut.lib opengl32.lib glu32.lib winmm.lib
//    Linux           : g++ -O2 ferryflow3d.cpp -o ferryflow3d -lglut -lGLU -lGL
//    macOS           : g++ -O2 ferryflow3d.cpp -o ferryflow3d -framework GLUT -framework OpenGL
//
//  Controls (press F1 in game for the overlay):
//    W/S or Up/Down : engine telegraph one notch ahead / astern (FULL AST .. FULL AHD)
//    1/2/3 : Slow / Half / Full ahead    0 : Stop    SPACE (hold) : crash stop
//    A/D or Left/Right : rudder (returns midships when released)
//    Q/Z : bow thruster to port / starboard (works below ~3 kn)
//    E : cast off & depart   H : ship's horn   F : automatic fog signal   U : mute
//    C : camera (Chase / Bridge / Chart / Harbour)  Mouse drag : orbit / look
//    Mouse wheel : zoom   V : reset view   T : weather   G : radar range
//    I : instruments on/off   X : time compression 1x / 2x / 4x
//    +/- : gangway width   [ ] : passenger arrival rate   N/M : tidal current
//    K : Kalbaishakhi squall   Y : day/night cycle   L : searchlight
//    B : shadow & reflection on/off   J : goat mode on/off (off by default)
//    O : toggle ferry.obj   P : rotate ferry.obj   R : restart   ESC : quit
// =============================================================================

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <mmsystem.h>
#pragma comment(lib, "winmm.lib")
#endif

#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif

#include <cmath>
#include <ctime>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <algorithm>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

static const float PI = 3.14159265f;
static const float TWO_PI = 6.28318531f;
static const float DEG = 57.2957795f;
static const float GRAV = 9.81f;
static const float MS2KN = 1.943844f;
static const int CAP = 100;

// ------------------------------------------------------------------ small math
struct V3
{
    float x, y, z;
};
static inline V3 mk(float x, float y, float z)
{
    V3 v = { x, y, z };
    return v;
}
static inline V3 add(V3 a, V3 b)
{
    return mk(a.x + b.x, a.y + b.y, a.z + b.z);
}
static inline V3 sub(V3 a, V3 b)
{
    return mk(a.x - b.x, a.y - b.y, a.z - b.z);
}
static inline V3 scl(V3 a, float s)
{
    return mk(a.x * s, a.y * s, a.z * s);
}
static inline float dot(V3 a, V3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
static inline V3 cross(V3 a, V3 b)
{
    return mk(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float len3(V3 a)
{
    return sqrtf(dot(a, a));
}
static inline V3 norm(V3 a)
{
    float l = len3(a);
    if (l < 1e-6f) return mk(0, 1, 0);
    return scl(a, 1.0f / l);
}
static inline float clampf(float v, float a, float b)
{
    return v < a ? a : (v > b ? b : v);
}
static inline float mixf(float a, float b, float t)
{
    return a + (b - a) * t;
}
static inline float sq(float x)
{
    return x * x;
}
static inline float smooth(float a, float b, float x)
{
    float t = clampf((x - a) / (b - a), 0, 1);
    return t * t * (3 - 2 * t);
}
static float angDiff(float a, float b)
{
    float d = fmodf(a - b + PI, TWO_PI);
    if (d < 0) d += TWO_PI;
    return d - PI;
}
// fast, smooth sine (max error ~0.001) - the ocean evaluates hundreds of thousands per frame
static inline float fastSin(float x)
{
    x *= 0.159154943f;
    x -= floorf(x + 0.5f);
    float y = 8.0f * x - 16.0f * x * fabsf(x);
    return y + 0.225f * (y * fabsf(y) - y);
}
static inline float fastCos(float x)
{
    return fastSin(x + 1.57079633f);
}

static float hash2(int x, int y)
{
    unsigned n = (unsigned)x * 374761393u + (unsigned)y * 668265263u;
    n = (n ^ (n >> 13)) * 1274126177u;
    n ^= n >> 16;
    return (n & 0xFFFFFF) / 16777215.0f;
}
static float vnoise(float x, float y)
{
    int xi = (int)floorf(x), yi = (int)floorf(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    float a = hash2(xi, yi), b = hash2(xi + 1, yi), c = hash2(xi, yi + 1), d = hash2(xi + 1, yi + 1);
    return mixf(mixf(a, b, fx), mixf(c, d, fx), fy);
}
static float fbm(float x, float y, int oct)
{
    float s = 0, a = 0.5f, f = 1, n = 0;
    for (int i = 0; i < oct; i++)
    {
        s += a * vnoise(x * f + i * 17.3f, y * f - i * 9.1f);
        n += a;
        a *= 0.5f;
        f *= 2.03f;
    }
    return s / n;
}
// tileable value noise (for repeating cloud / foam textures)
static float vnoiseP(float x, float y, int P)
{
    int xi = (int)floorf(x), yi = (int)floorf(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    int x0 = ((xi % P) + P) % P, y0 = ((yi % P) + P) % P, x1 = (x0 + 1) % P, y1 = (y0 + 1) % P;
    float a = hash2(x0, y0), b = hash2(x1, y0), c = hash2(x0, y1), d = hash2(x1, y1);
    return mixf(mixf(a, b, fx), mixf(c, d, fx), fy);
}

// ------------------------------------------------------------------ world layout (metres)
// x = east, z = south, y = up.  The strait runs north-south; harbours face each other.
static const float QUAY = 2200.0f;      // |x| of each harbour's quay line -> harbours ~4.4 km apart
static const float QFACE = -5.0f;       // quay wall face in harbour-local x (local x = metres inland)
static const float BW_Z = 76.0f;        // breakwater centre line, local |z|
static const float BW_LEN = 200.0f;     // breakwaters reach 200 m out to sea
static const float BW_TOP = 4.2f, BW_BOT = -10.0f, BW_CREST = 5.0f, BW_BASE = 24.0f;
static const float WORLD_Z = 5800.0f;
static const float HL = 21.0f, BH = 5.2f, DRAFT = 2.4f;   // ferry half length / half beam / draft

struct Port
{
    float bz;
    int side;
    const char* name;
};
static Port ports[2] = { { -60.0f, -1, "Sandwip" }, { 60.0f, 1, "Sitakunda" } };
static inline float portLX(int i, float x)
{
    return ports[i].side * x - QUAY;
}
static inline float portLZ(int i, float z)
{
    return z - ports[i].bz;
}
static inline float portWX(int i, float lx)
{
    return ports[i].side * (QUAY + lx);
}
static float berthX(int i)
{
    return portWX(i, QFACE - 1.5f - HL);
}
static float berthZ(int i)
{
    return ports[i].bz;
}
static float berthHdg(int i)
{
    return ports[i].side > 0 ? 0.0f : PI;
}

static const int NUM_ISL = 12;
struct Isl
{
    float x, z, r, hgt;
};
static Isl isl[NUM_ISL] =
{
    { -756.0f,   -10.0f,  55.0f, 22.0f },   // sits on the direct route -> dog-leg needed
    {  684.0f,    30.0f,  62.0f, 30.0f },   // ditto, east side
    {-1368.0f,  -380.0f, 110.0f, 55.0f },
    {-1116.0f,   480.0f,  90.0f, 40.0f },
    { 1152.0f,   420.0f, 120.0f, 68.0f },
    { 1368.0f,  -520.0f,  85.0f, 34.0f },
    {  -72.0f,   640.0f,  60.0f, 24.0f },
    {  -18.0f,  -700.0f,  95.0f, 46.0f },
    {-1764.0f,   900.0f, 140.0f, 80.0f },
    { 1620.0f, -1100.0f, 150.0f, 92.0f },
    { -936.0f, -1350.0f, 160.0f, 75.0f },
    {  936.0f,  1450.0f, 170.0f, 96.0f }
};

// ------------------------------------------------------------------ chars (tidal sandbars)
// A char is a low sand island. It dries out at low tide and hides just under the
// surface at high tide - still too shallow for our 2.4 m draft near its middle.
struct Char
{
    float x, z, rx, rz, rot, hp;     // centre, half axes, rotation, crest height above mean sea level
};
static const int NUM_CHAR = 3;
static Char chars[NUM_CHAR] =
{
    { -1450.0f,  180.0f, 220.0f, 70.0f,  0.25f, 0.7f },
    {  1450.0f, -250.0f, 240.0f, 75.0f, -0.30f, 0.8f },
    {  -850.0f, -650.0f, 200.0f, 60.0f,  1.00f, 0.5f }
};
static float tideLevel = 0.0f;                      // water level relative to mean sea level (m)
static const float TIDE_AMP = 1.8f, TIDE_PERIOD = 480.0f;
static float charU(int i, float x, float z)          // 0 at the crest, 1 at the low-water edge
{
    const Char& c = chars[i];
    float dx = x - c.x, dz = z - c.z, cr = cosf(c.rot), sr = sinf(c.rot);
    float a = (dx * cr + dz * sr) / c.rx, b = (-dx * sr + dz * cr) / c.rz;
    return sqrtf(a * a + b * b);
}
static float charH(int i, float x, float z)          // bed height above mean sea level
{
    float u = charU(i, x, z);
    if (u > 2.2f) return -18.0f;
    float n = (vnoise(x * 0.02f + i * 5.0f, z * 0.02f) - 0.5f) * 0.6f;
    return fmaxf(-18.0f, chars[i].hp + n * (1.0f - fminf(u, 1.0f)) - 4.5f * u * u);
}

// ------------------------------------------------------------------ hilsa fishing nets
struct Net
{
    float ax, az, bx, bz;
    bool torn;
    float tornT, tearAt, angryT;
};
static const int NUM_NETS = 3;
static Net nets[NUM_NETS] =
{
    { -1100.0f, -300.0f, -1100.0f, 150.0f, false, 0, 0, 0 },
    {   900.0f, -120.0f,  1050.0f, 260.0f, false, 0, 0, 0 },
    {  -700.0f,  350.0f,  -450.0f, 420.0f, false, 0, 0, 0 }
};

struct Buoy
{
    float x, z;
    int type;
};   // 0 = red port-hand can, 1 = green starboard cone, 2 = yellow special
static std::vector<Buoy> buoys;

// ------------------------------------------------------------------ weather presets
struct Weather
{
    float top[3], hor[3], sun[3], amb[3], dif[3], sdir[3];
    float wind, windDir, cloud, rain, vis, storm, night, hsCap;
};
static const int NUM_WX = 5;
static const char* wxNames[NUM_WX] = { "Clear Day", "Sunset", "Overcast Rain", "Night Storm", "KALBAISHAKHI" };
static const char* wxNamesCycle[NUM_WX] = { "Clear", "Fair, broken cloud", "Overcast Rain", "Thunderstorm", "KALBAISHAKHI" };
static Weather wxPreset[NUM_WX];
static Weather W;                     // current, smoothly interpolated
static int wxTarget = 0, wxPrev = 0;
static float wxBlend = 1.0f;          // cloud-deck cross fade

static void c3(float* d, float a, float b, float c)
{
    d[0] = a;
    d[1] = b;
    d[2] = c;
}
static void initWeather()
{
    Weather* w = &wxPreset[0];
    c3(w->top, 0.20f, 0.42f, 0.78f);
    c3(w->hor, 0.72f, 0.83f, 0.94f);
    c3(w->sun, 1.0f, 0.97f, 0.88f);
    c3(w->amb, 0.38f, 0.41f, 0.47f);
    c3(w->dif, 0.95f, 0.92f, 0.84f);
    c3(w->sdir, 0.45f, 0.72f, 0.38f);
    w->wind = 4.5f;
    w->windDir = 0.55f;
    w->cloud = 0.30f;
    w->rain = 0;
    w->vis = 7000;
    w->storm = 0;
    w->night = 0;
    w->hsCap = 3.5f;

    w = &wxPreset[1];
    c3(w->top, 0.15f, 0.19f, 0.40f);
    c3(w->hor, 0.97f, 0.60f, 0.38f);
    c3(w->sun, 1.0f, 0.62f, 0.30f);
    c3(w->amb, 0.30f, 0.25f, 0.30f);
    c3(w->dif, 1.0f, 0.62f, 0.38f);
    c3(w->sdir, -0.93f, 0.10f, 0.30f);
    w->wind = 7.0f;
    w->windDir = 0.70f;
    w->cloud = 0.45f;
    w->rain = 0;
    w->vis = 5500;
    w->storm = 0;
    w->night = 0.45f;
    w->hsCap = 3.5f;

    w = &wxPreset[2];
    c3(w->top, 0.40f, 0.44f, 0.48f);
    c3(w->hor, 0.60f, 0.63f, 0.66f);
    c3(w->sun, 0.70f, 0.71f, 0.73f);
    c3(w->amb, 0.42f, 0.44f, 0.47f);
    c3(w->dif, 0.42f, 0.43f, 0.45f);
    c3(w->sdir, 0.30f, 0.80f, 0.40f);
    w->wind = 10.0f;
    w->windDir = 0.50f;
    w->cloud = 0.92f;
    w->rain = 0.45f;
    w->vis = 2600;
    w->storm = 0;
    w->night = 0.25f;
    w->hsCap = 2.6f;

    w = &wxPreset[3];
    c3(w->top, 0.03f, 0.04f, 0.08f);
    c3(w->hor, 0.09f, 0.11f, 0.15f);
    c3(w->sun, 0.30f, 0.36f, 0.50f);
    c3(w->amb, 0.15f, 0.17f, 0.22f);
    c3(w->dif, 0.20f, 0.23f, 0.30f);
    c3(w->sdir, -0.30f, 0.60f, 0.50f);
    w->wind = 17.0f;
    w->windDir = 0.60f;
    w->cloud = 1.0f;
    w->rain = 1.0f;
    w->vis = 1300;
    w->storm = 1;
    w->night = 1.0f;
    w->hsCap = 3.4f;

    // Kalbaishakhi (nor'wester): a sudden pre-monsoon squall, green-grey sky, very strong wind from the NW
    w = &wxPreset[4];
    c3(w->top, 0.12f, 0.17f, 0.15f);
    c3(w->hor, 0.30f, 0.36f, 0.31f);
    c3(w->sun, 0.45f, 0.52f, 0.45f);
    c3(w->amb, 0.24f, 0.29f, 0.26f);
    c3(w->dif, 0.26f, 0.31f, 0.27f);
    c3(w->sdir, -0.40f, 0.55f, -0.30f);
    w->wind = 22.0f;
    w->windDir = 0.80f;                // blowing towards the SE (from the NW)
    w->cloud = 1.0f;
    w->rain = 0.9f;
    w->vis = 800;
    w->storm = 1;
    w->night = 0.55f;
    w->hsCap = 3.6f;

    for (int i = 0; i < NUM_WX; i++)
    {
        V3 n = norm(mk(wxPreset[i].sdir[0], wxPreset[i].sdir[1], wxPreset[i].sdir[2]));
        c3(wxPreset[i].sdir, n.x, n.y, n.z);
    }
    W = wxPreset[0];
}
static void lerpWeather(Weather& a, const Weather& b, float k)
{
    float* pa = (float*)&a;
    const float* pb = (const float*)&b;
    for (size_t i = 0; i < sizeof(Weather) / sizeof(float); i++) pa[i] += (pb[i] - pa[i]) * k;
    V3 n = norm(mk(a.sdir[0], a.sdir[1], a.sdir[2]));
    c3(a.sdir, n.x, n.y, n.z);
}

// ------------------------------------------------------------------ day / night cycle
// With the cycle on, the clock decides where the sun (or moon) is and the sky colours;
// the weather preset only adds cloud, rain, wind and darkening on top.
static bool dayCycle = true;
static float clockH = 15.5f;                 // time of day in hours (starts mid afternoon)
static const float GAME_SEC_PER_HOUR = 40.0f; // one in-game hour = 40 s of simulation
static float sunElev()                        // sine of the sun's elevation
{
    return sinf((clockH - 6.0f) / 12.0f * PI);
}
static void applyTimeOfDay(Weather& w, int preset)
{
    float h = (clockH - 6.0f) / 12.0f * PI;   // 0 at 06:00 (east), pi at 18:00 (west)
    float e = sinf(h);
    V3 sun = norm(mk(cosf(h) * 0.9f, e * 0.85f, 0.35f));       // passes to the south at noon
    V3 moon = norm(mk(-cosf(h) * 0.7f, fmaxf(0.35f, -e * 0.8f), 0.30f));
    V3 L = e > -0.08f ? sun : moon;
    static const float nTop[3] = { 0.02f, 0.03f, 0.07f }, nHor[3] = { 0.06f, 0.08f, 0.13f }, nSun[3] = { 0.40f, 0.45f, 0.58f };
    static const float nAmb[3] = { 0.10f, 0.12f, 0.17f }, nDif[3] = { 0.16f, 0.19f, 0.26f };
    float wDay = smooth(0.05f, 0.45f, e);
    float wSet = (1.0f - wDay) * smooth(-0.18f, 0.05f, e);
    float wNight = 1.0f - wDay - wSet;
    const Weather& d = wxPreset[0];
    const Weather& s = wxPreset[1];
    const Weather& p = wxPreset[preset];
    float cloudy = smooth(0.4f, 1.0f, p.cloud);
    float dark = 1.0f - 0.45f * p.storm;
    float* dst[5] = { w.top, w.hor, w.sun, w.amb, w.dif };
    const float* srcD[5] = { d.top, d.hor, d.sun, d.amb, d.dif };
    const float* srcS[5] = { s.top, s.hor, s.sun, s.amb, s.dif };
    const float* srcN[5] = { nTop, nHor, nSun, nAmb, nDif };
    const float* srcP[5] = { p.top, p.hor, p.sun, p.amb, p.dif };
    for (int f = 0; f < 5; f++)
    {
        float lum = 0.0f;
        float c[3];
        for (int k = 0; k < 3; k++)
        {
            c[k] = srcD[f][k] * wDay + srcS[f][k] * wSet + srcN[f][k] * wNight;
            lum += c[k] / 3.0f;
        }
        for (int k = 0; k < 3; k++)
        {
            // overcast: take the preset's own (grey / green) tint at today's brightness
            float pl = (srcP[f][0] + srcP[f][1] + srcP[f][2]) / 3.0f;
            float grey = srcP[f][k] / fmaxf(pl, 0.01f) * lum * 0.9f;
            dst[f][k] = mixf(c[k], grey, cloudy) * (f == 2 ? 1.0f : dark);
        }
    }
    c3(w.sdir, L.x, L.y, L.z);
    w.night = clampf(wNight + 0.45f * wSet + 0.25f * p.storm + 0.10f * p.rain, 0.0f, 1.0f);
}

// ------------------------------------------------------------------ terrain height fields
static float islandH(int i, float lx, float lz)
{
    const Isl& s = isl[i];
    float R = s.r;
    float warp = (vnoise(lx * 3.0f / R + i * 7.7f, lz * 3.0f / R - i * 3.1f) - 0.5f) * 0.32f;
    float u = sqrtf(lx * lx + lz * lz) / R + warp;
    float base = s.hgt * powf(fmaxf(0.0f, 1.0f - u * u), 1.4f);
    float det = (fbm(lx * 0.018f + i * 13.0f, lz * 0.018f, 3) - 0.5f) * s.hgt * 0.55f * fmaxf(0.0f, 1.0f - u);
    return base + det + 1.8f - 9.0f * smooth(0.8f, 1.35f, u);
}

// natural coastline wiggle (zero along the harbour frontage)
static float shoreOffRaw(int i, float lz)
{
    float m = smooth(150.0f, 320.0f, fabsf(lz));
    if (m <= 0.0f) return 0.0f;
    return m * (fbm(lz * 0.0021f + i * 7.1f, 3.3f + i * 5.0f, 3) - 0.5f) * 170.0f;
}
static float shoreTab[2][6401];          // tabulated every 2 m: the ocean shader queries it per vertex
static void initShoreTab()
{
    for (int i = 0; i < 2; i++)
        for (int k = 0; k <= 6400; k++) shoreTab[i][k] = shoreOffRaw(i, -6400.0f + 2.0f * k);
}
static float shoreOff(int i, float lz)
{
    float f = (lz + 6400.0f) * 0.5f;
    if (f <= 0.0f) return shoreTab[i][0];
    if (f >= 6400.0f) return shoreTab[i][6400];
    int k = (int)f;
    return mixf(shoreTab[i][k], shoreTab[i][k + 1], f - k);
}
// harbour-local terrain: lx = metres inland from the quay line, lz = along the coast
static float portTerrainH(int i, float lx, float lz)
{
    float az = fabsf(lz);
    float e = lx - shoreOff(i, lz);
    float hn;
    if (e < 0.0f) hn = fmaxf(-25.0f, -1.2f + e * 0.12f);
    else
    {
        hn = (e < 40.0f) ? -1.2f + e * 0.09f : 2.4f + (e - 40.0f) * 0.02f;
        float hm = smooth(70.0f, 420.0f, e);
        if (hm > 0.0f) hn += hm * (14.0f + 75.0f * fbm(lx * 0.0045f + i * 3.7f, lz * 0.0045f, 4));
    }
    float pm = (1.0f - smooth(170.0f, 250.0f, az)) * (1.0f - smooth(140.0f, 260.0f, lx));
    if (pm <= 0.0f) return hn;
    float hp;
    if (lx >= 0.0f) hp = 2.5f;
    else if (az < BW_Z) hp = -10.0f;
    else hp = fmaxf(-10.0f, 2.5f + lx * 0.9f);
    return mixf(hn, hp, pm);
}

// ------------------------------------------------------------------ ocean: wind-sea spectrum
// Wave energy is reduced inside breakwaters, near shores (shoaling / sheltering) and in island lee.
static float shelter(float x, float z)
{
    float f = 1.0f;
    for (int i = 0; i < 2; i++)
    {
        float lx = portLX(i, x);
        if (lx < -320.0f) continue;
        float lz = portLZ(i, z), az = fabsf(lz);
        float e = lx - shoreOff(i, lz);
        f *= 0.30f + 0.70f * smooth(-10.0f, -260.0f, e);
        if (az < BW_Z + 12.0f && lx > -BW_LEN - 40.0f)
            f *= mixf(1.0f, 0.10f, smooth(-BW_LEN - 30.0f, -BW_LEN + 70.0f, lx) * (1.0f - smooth(BW_Z - 12.0f, BW_Z + 12.0f, az)));
    }
    for (int i = 0; i < NUM_ISL; i++)
    {
        float dx = x - isl[i].x, dz = z - isl[i].z, d2 = dx * dx + dz * dz, R = isl[i].r;
        if (d2 > sq(R + 90.0f)) continue;
        f *= 0.45f + 0.55f * smooth(R * 0.9f, R + 90.0f, sqrtf(d2));
    }
    for (int i = 0; i < NUM_CHAR; i++)           // waves break and die over shallow sand
    {
        if (fabsf(x - chars[i].x) > chars[i].rx * 1.6f || fabsf(z - chars[i].z) > chars[i].rx * 1.6f) continue;
        float depth = tideLevel - charH(i, x, z);
        f *= 0.25f + 0.75f * smooth(-0.3f, 5.0f, depth);
    }
    return f;
}

static const int NW = 14;
struct WaveC
{
    float dx, dz, k, w, lam, ph0, a, hz;
};
static WaveC wv[NW];                 // sorted longest (index 0) -> shortest
static float seaHs = 0.4f, seaTp = 4.0f;
static float simT = 0.0f;

static void initWaves()
{
    static const float spread[NW] = { 0.0f, 0.35f, -0.30f, 0.18f, -0.55f, 0.62f, -0.15f, 0.45f, -0.72f, 0.25f, -0.40f, 0.80f, -0.85f, 0.10f };
    for (int i = 0; i < NW; i++)
    {
        float t = (float)i / (NW - 1);
        float w = 0.42f * powf(10.0f, t);                 // 0.42 .. 4.2 rad/s  (lambda 350 m .. 3.5 m)
        float ang = 0.55f + spread[i];
        wv[i].dx = cosf(ang);
        wv[i].dz = sinf(ang);
        wv[i].w = w;
        wv[i].k = w * w / GRAV;                             // deep-water dispersion relation
        wv[i].lam = TWO_PI / wv[i].k;
        wv[i].ph0 = hash2(i, 911) * TWO_PI;
        wv[i].a = 0;
        wv[i].hz = 0;
    }
}
// Pierson-Moskowitz:  S(w) = a g^2 / w^5 * exp(-b (g / (U w))^4),  a = 8.1e-3, b = 0.74
static void updateWaveAmps(float U, float hsCap)
{
    U = fmaxf(U, 0.8f);
    float w0 = GRAV / U, dlnw = logf(10.0f) / (NW - 1), m0 = 0.0f;
    for (int i = 0; i < NW; i++)
    {
        float w = wv[i].w;
        float S = 8.1e-3f * GRAV * GRAV / powf(w, 5.0f) * expf(-0.74f * powf(w0 / w, 4.0f));
        wv[i].a = sqrtf(2.0f * S * w * dlnw);
        m0 += 0.5f * wv[i].a * wv[i].a;
    }
    float hs = 4.0f * sqrtf(m0);
    float s = hs > hsCap ? hsCap / hs : 1.0f;
    m0 = 0.0f;
    for (int i = 0; i < NW; i++)
    {
        float a = wv[i].a * s;
        if (wv[i].lam < 14.0f) a = fmaxf(a, fminf(0.03f, 0.0032f * wv[i].lam));   // ever-present ripples
        wv[i].a = a;
        wv[i].hz = fminf(a, 0.75f / (wv[i].k * NW));        // Gerstner horizontal amplitude (no looping)
        m0 += 0.5f * a * a;
    }
    seaHs = 4.0f * sqrtf(m0);
    seaTp = TWO_PI / (0.877f * w0);
}
static float waveRaw(float x, float z)
{
    float h = 0;
    for (int i = 0; i < NW; i++)
    {
        const WaveC& c = wv[i];
        h += c.a * fastSin(c.k * (c.dx * x + c.dz * z) - c.w * simT + c.ph0);
    }
    return h;
}
static float waveH(float x, float z)
{
    return waveRaw(x, z) * shelter(x, z);
}

// ------------------------------------------------------------------ ferry & game state
struct Ferry
{
    float x, z, a;                    // position, heading (rad; 0 = east, +pi/2 = south)
    float u, v, r;                    // surge, sway (+ = starboard), yaw rate
    float rudder, eng, thr;           // rudder angle (rad), engine output (-1..1), bow thruster (-1..1)
    int tele;                         // telegraph order -3 .. +3
    float heave, hvel, pitch, pvel, roll, rvel;
    float ramp;                       // bow ramp 0 = stowed .. 1 = on the quay
    float sog, cog, prevHvel, bowRel;
};
static Ferry F;
static const float RMAX = 0.61f;     // 35 degrees hard over
static const float teleThr[7] = { -0.75f, -0.5f, -0.25f, 0.0f, 0.3f, 0.6f, 1.0f };
static const char* teleNames[7] = { "FULL ASTERN", "HALF ASTERN", "SLOW ASTERN", "STOP", "SLOW AHEAD", "HALF AHEAD", "FULL AHEAD" };

static int phase, stage, curPort, destPort, awayPort;
static int waitQ[2], onBoard, delivered, collisions, trips;
static float arrAcc[2], flowAcc, comfort, tripT, coolT, lastTrip;
static char msg[220];
static float msgT = 0;
static bool keys[256];
static int camMode = 0, radarRange = 2, simSpeedIdx = 0;
static const int simSpeeds[3] = { 1, 2, 4 };
static bool showHud = true, showHelp = false, autoFog = false;
static float fogSignalT = 0.0f;
static float gwidth = 3.0f, arrRate = 20.0f;
static int current = 1;               // tidal current level 0..3 (x 0.3 m/s, setting south)
static float camX, camY, camZ, eyeX, eyeY, eyeZ, lookX, lookY, lookZ, upX, upY, upZ;
static bool camInit = false;
static float orbitYaw = 0.0f, orbitPitch = 0.20f, camDist = 105.0f, bridgeYaw = 0.0f, bridgePitch = -0.04f;
static bool dragging = false;
static int dragLastX = 0, dragLastY = 0;
static int winW = 1280, winH = 720, lastMs = 0;
static float gust = 1.0f, cloudOffX = 0, cloudOffZ = 0;
static float lightningFlash = 0.0f, nextLightning = 7.0f, boltT = 0.0f;
static std::vector<V3> bolt;
static float thunderDelay = -1.0f, thunderVolPending = 1.0f;
static float radarSweep = 0.0f;
static float fpsAvg = 60.0f;

// --- v3.0 game state
static bool fxOn = true;                 // planar shadow + water reflection
static bool searchOn = false;            // bow searchlight (L)
static int kalPhase = 0;                 // Kalbaishakhi: 0 none, 1 warning, 2 raging
static float kalT = 0.0f;
static int kalPrevWx = 0;
static bool kalUsedThisTrip = false;
static float hullDamage = 0.0f;          // 0 .. 100 %
static bool breachWarned = false;
static float propFoulT = 0.0f;           // propeller fouled by a net (s)
static int netHits = 0;
struct Scrape
{
    float u, s;
    int side;
    float size;
};
static std::vector<Scrape> scrapes;
static bool goatOn = false, goatLoose = false, chickensOn = false;
static float goatT = 0.0f, goatLooseT = 0.0f, goatMsgT = 0.0f, goatBleatT = 10.0f;
static bool sickWarned = false;
static bool shallowWarned = false;
// late passengers chasing the ferry in a dinghy
static int lateState = 0, lateN = 0;    // 0 none, 1 chasing, 2 alongside, 3 going home
static float lateX = 0, lateZ = 0, lateA = 0, lateSpd = 0, lateT = 0, lateTransfer = 0;
static bool lateUsedThisTrip = false;
// seagulls
struct Gull
{
    float x, y, z, vx, vy, vz, ang, rad, hgt, ph, t;
    int state;                           // 0 circling, 1 diving, 2 climbing away, 3 scared off
};
static const int NUM_GULLS = 7;
static Gull gulls[NUM_GULLS];
static float gullDiveT = 25.0f, gullScareT = 0.0f;

static float frand()
{
    return (float)(rand() & 0x7FFF) / 32767.0f;
}

static void setMsg(const char* m)
{
    snprintf(msg, sizeof(msg), "%s", m);
    msgT = 9.0f;
}

// ------------------------------------------------------------------ AI traffic
struct WP
{
    float x, z;
};
static const WP pathNB[2] = { { 200.0f, 5600.0f }, { 200.0f, -5600.0f } };       // northbound lane
static const WP pathSB[2] = { { -220.0f, -5600.0f }, { -220.0f, 5600.0f } };     // southbound lane
static const WP pathYacht[4] = { { -72.0f, 500.0f }, { 78.0f, 640.0f }, { -72.0f, 790.0f }, { -222.0f, 640.0f } };
static const WP pathTrawl[5] = { { 600.0f, 700.0f }, { 900.0f, 760.0f }, { 1100.0f, 900.0f }, { 800.0f, 1000.0f }, { 560.0f, 880.0f } };
static const WP pathBdA[4] = { { 600.0f, -1700.0f }, { 1200.0f, -1800.0f }, { 1250.0f, -1450.0f }, { 700.0f, -1350.0f } };
static const WP pathBdB[4] = { { -1300.0f, 1200.0f }, { -600.0f, 1100.0f }, { -500.0f, 1600.0f }, { -1200.0f, 1800.0f } };
static const WP pathNouka[4] = { { -1700.0f, -750.0f }, { -1550.0f, -900.0f }, { -1450.0f, -750.0f }, { -1600.0f, -600.0f } };
// the rival launch shuttles across the strait on the same crossing, a lane to the north on the way back
static const WP pathRival[21] = { { -1700, -30 }, { -1500, -90 }, { -1220, -200 }, { -1150, -400 }, { -800, -330 }, { -200, -290 }, { 300, -180 },
    { 700, -190 }, { 1000, -230 }, { 1260, 40 }, { 1650, 40 }, { 1650, 0 }, { 1280, -60 }, { 1000, -200 }, { 700, -240 }, { 300, -240 },
    { -200, -350 }, { -800, -400 }, { -1150, -460 }, { -1190, -230 }, { -1520, -110 }
};
static const WP pathSpeed[4] = { { -320.0f, -1500.0f }, { -320.0f, 1500.0f }, { 420.0f, 1500.0f }, { 420.0f, -1500.0f } };
struct Ship
{
    int type;                         // 0 container ship, 1 car carrier, 2 sailing yacht, 3 trawler,
                                      // 4 painted Bangladeshi trawler, 5 country boat (nouka), 6 speedboat, 7 rival passenger launch
    float x, z, a, spd, cruise, len, beam, turn;
    float heave, hvel, pitch, pvel, roll, rvel;
    const WP* path;
    int np, wp;
    bool loop;
};
static const int NUM_SHIPS = 9;
static Ship ships[NUM_SHIPS];

// ------------------------------------------------------------------ particles
struct Particle
{
    float x, y, z, vx, vy, vz, age, life, size, grow;
    int type;
};   // 0 smoke 1 steam 2 spray
static std::vector<Particle> parts;
struct Foam
{
    float x, z, vx, vz, age, life, size, grow, alpha, rot;
};
static std::vector<Foam> foam;
static float wakeDist = 0.0f, smokeAcc = 0.0f;
struct Glow
{
    float x, y, z, r, g, b, size;
};
static std::vector<Glow> glows;
static std::vector<float> radarLand;  // x,z pairs of land echoes

// ------------------------------------------------------------------ ship-frame transform
// Matches the GL order: translate, rotate(-a about y), rotate(pitch about z), rotate(roll about x)
static V3 poseXform(float px, float py, float pz, float a, float pitch, float roll, V3 p)
{
    float cr = cosf(roll), sr = sinf(roll);
    V3 q = mk(p.x, p.y * cr - p.z * sr, p.y * sr + p.z * cr);
    float cp = cosf(pitch), sp = sinf(pitch);
    q = mk(q.x * cp - q.y * sp, q.x * sp + q.y * cp, q.z);
    float ca = cosf(a), sa = sinf(a);
    q = mk(q.x * ca - q.z * sa, q.y, q.x * sa + q.z * ca);
    return mk(q.x + px, q.y + py, q.z + pz);
}
static V3 ferryXf(V3 p)
{
    return poseXform(F.x, F.heave, F.z, F.a, F.pitch, F.roll, p);
}
static V3 ferryDir(V3 d)
{
    return sub(poseXform(0, 0, 0, F.a, F.pitch, F.roll, d), mk(0, 0, 0));
}
static float bearingOf(float a)        // world angle -> compass bearing (deg, north = -z)
{
    float b = atan2f(cosf(a), -sinf(a)) * DEG;
    if (b < 0) b += 360.0f;
    return b;
}
static float bearingXZ(float dx, float dz)
{
    float b = atan2f(dx, -dz) * DEG;
    if (b < 0) b += 360.0f;
    return b;
}

// ------------------------------------------------------------------ procedural marine audio
static volatile bool audioMuted = false;
static volatile bool audioRunning = false;
static volatile float hornTimer = 0.0f, bellTimer = 0.0f, crashTimer = 0.0f, crashAmp = 1.0f;
static volatile float thunderTimer = 0.0f, thunderAmp = 1.0f;
static volatile float bleatTimer = 0.0f, bleatDur = 1.0f, squawkTimer = 0.0f, squawkDur = 1.0f;
static volatile float audPower = 0.0f, audSpeed = 0.0f, audWind = 0.0f, audRain = 0.0f;

static void spawnSteamBlast()
{
    V3 p = ferryXf(mk(-8.6f, 13.3f, 0.0f));
    for (int k = 0; k < 18; k++)
    {
        Particle s;
        s.x = p.x + (hash2(k, 41) - 0.5f) * 0.4f;
        s.y = p.y;
        s.z = p.z + (hash2(k, 53) - 0.5f) * 0.4f;
        s.vx = (hash2(k, 61) - 0.5f) * 2.0f;
        s.vy = 4.0f + k * 0.25f;
        s.vz = (hash2(k, 73) - 0.5f) * 2.0f;
        s.age = 0;
        s.life = 1.8f;
        s.size = 0.5f;
        s.grow = 1.6f;
        s.type = 1;
        parts.push_back(s);
    }
}
static void triggerHorn(float dur)
{
    hornTimer = dur;
    spawnSteamBlast();
#ifndef _WIN32
    putchar('\a');
    fflush(stdout);
#endif
}
static void triggerBell(float dur)
{
    bellTimer = dur;
}
static void triggerCrash(float amp)
{
    crashTimer = 0.95f;
    crashAmp = amp;
}
static void triggerThunder(float dur, float amp)
{
    thunderTimer = dur;
    thunderAmp = amp;
}
static bool goatEnabled = false;             // J: let passengers bring a goat aboard (off by default)
static void triggerBleat(float dur)
{
    if (!goatEnabled) return;
    bleatDur = dur;
    bleatTimer = dur;
}
static void triggerSquawk(float dur)
{
    squawkDur = dur;
    squawkTimer = dur;
}

#ifdef _WIN32
static DWORD WINAPI audioThreadProc(LPVOID)
{
    const int SR = 22050, BUF_SAMPLES = 1024, NUM_BUFS = 3;
    WAVEFORMATEX wfx = {};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 1;
    wfx.nSamplesPerSec = SR;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = 2;
    wfx.nAvgBytesPerSec = SR * 2;
    HWAVEOUT hWaveOut = NULL;
    if (waveOutOpen(&hWaveOut, WAVE_MAPPER, &wfx, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) return 0;

    static short buffers[NUM_BUFS][BUF_SAMPLES];
    WAVEHDR headers[NUM_BUFS];
    memset(headers, 0, sizeof(headers));
    for (int b = 0; b < NUM_BUFS; b++)
    {
        headers[b].lpData = (LPSTR)buffers[b];
        headers[b].dwBufferLength = BUF_SAMPLES * sizeof(short);
        waveOutPrepareHeader(hWaveOut, &headers[b], sizeof(WAVEHDR));
        headers[b].dwFlags |= WHDR_DONE;
    }
    float phEng = 0, phChug = 0, phH1 = 0, phH2 = 0, phH3 = 0, phB1 = 0, phB2 = 0, phCrash = 0, phSea = 0, phGust = 0;
    float phBleat = 0, phBleatV = 0, phSquawk = 0;
    float lpNoise = 0, lpThunder = 0, lpWind = 0, bpWind = 0, hpRain = 0, prevWhite = 0;
    unsigned rng = 1234567u;
    const float invSR = 1.0f / (float)SR;

    while (audioRunning)
    {
        bool queuedAny = false;
        for (int b = 0; b < NUM_BUFS; b++)
        {
            if (!(headers[b].dwFlags & WHDR_DONE)) continue;
            queuedAny = true;
            float power = audPower, spd = audSpeed, wind = audWind, rain = audRain;
            for (int i = 0; i < BUF_SAMPLES; i++)
            {
                if (audioMuted)
                {
                    buffers[b][i] = 0;
                    continue;
                }
                rng = rng * 1664525u + 1013904223u;
                float white = ((int)(rng >> 9) / 4194304.0f) - 1.0f;
                lpNoise += 0.045f * (white - lpNoise);
                lpThunder += 0.010f * (white - lpThunder);
                float ht = hornTimer;
                float duck = (ht > 0.0f) ? 0.45f : 1.0f;

                // sea wash: slow swell envelope on low-passed noise
                phSea += 0.12f * invSR;
                if (phSea > 1) phSea -= 1;
                float swell = 0.6f + 0.4f * sinf(phSea * TWO_PI);
                float ocean = lpNoise * (0.10f * swell * (1.0f + wind * 0.04f) + 0.12f * spd) * duck;

                // wind: band-passed noise with gusts
                phGust += (0.07f + 0.05f * wind / 17.0f) * invSR;
                if (phGust > 1) phGust -= 1;
                lpWind += (0.02f + 0.004f * wind) * (white - lpWind);
                bpWind += 0.08f * (lpWind - bpWind);
                float windS = (lpWind - bpWind) * clampf((wind - 3.0f) / 14.0f, 0, 1) * (0.55f + 0.45f * sinf(phGust * TWO_PI)) * 1.6f * duck;

                // rain: high-passed hiss
                hpRain = 0.6f * (hpRain + white - prevWhite);
                prevWhite = white;
                float rainS = hpRain * 0.05f * rain * duck;

                // diesel engine: fundamental + harmonics, modulated by cylinder firing
                float engFreq = 32.0f + power * 40.0f, chugFreq = 5.0f + power * 10.0f;
                phEng += engFreq * invSR;
                if (phEng > 1) phEng -= 1;
                phChug += chugFreq * invSR;
                if (phChug > 1) phChug -= 1;
                float chugEnv = 0.70f + 0.30f * sinf(phChug * TWO_PI);
                float engWave = sinf(phEng * TWO_PI) * 0.65f + sinf(phEng * 2 * TWO_PI) * 0.25f + sinf(phEng * 3 * TWO_PI) * 0.10f;
                float engine = engWave * chugEnv * (0.05f + 0.12f * power) * duck;

                float horn = 0.0f;
                if (ht > 0.0f)
                {
                    phH1 += 82.41f * invSR;
                    phH2 += 110.0f * invSR;
                    phH3 += 138.59f * invSR;
                    if (phH1 > 1) phH1 -= 1;
                    if (phH2 > 1) phH2 -= 1;
                    if (phH3 > 1) phH3 -= 1;
                    float env = clampf(ht * 4.5f, 0, 1);
                    float h1 = sinf(phH1 * TWO_PI) + 0.55f * sinf(phH1 * 2 * TWO_PI) + 0.30f * sinf(phH1 * 3 * TWO_PI);
                    float h2 = sinf(phH2 * TWO_PI) + 0.50f * sinf(phH2 * 2 * TWO_PI) + 0.25f * sinf(phH2 * 3 * TWO_PI);
                    float h3 = sinf(phH3 * TWO_PI) + 0.40f * sinf(phH3 * 2 * TWO_PI);
                    horn = tanhf((h1 * 0.46f + h2 * 0.34f + h3 * 0.20f) * 1.75f) * 0.72f * env;
                    hornTimer = fmaxf(0.0f, ht - invSR);
                }
                float bell = 0.0f, bt = bellTimer;
                if (bt > 0.0f)
                {
                    phB1 += 784.0f * invSR;
                    phB2 += 1176.0f * invSR;
                    if (phB1 > 1) phB1 -= 1;
                    if (phB2 > 1) phB2 -= 1;
                    float env = powf(clampf(bt / 1.5f, 0, 1), 2.1f);
                    bell = (sinf(phB1 * TWO_PI) * 0.6f + sinf(phB2 * TWO_PI) * 0.4f) * 0.24f * env;
                    bellTimer = fmaxf(0.0f, bt - invSR);
                }
                float crash = 0.0f, ct = crashTimer;
                if (ct > 0.0f)
                {
                    float env = clampf(ct / 0.95f, 0, 1);
                    phCrash += (24.0f + 36.0f * env) * invSR;
                    if (phCrash > 1) phCrash -= 1;
                    crash = tanhf((sinf(phCrash * TWO_PI) * 0.8f + lpNoise * 0.7f) * 1.8f) * 0.45f * env * env * crashAmp;
                    crashTimer = fmaxf(0.0f, ct - invSR);
                }
                float thunder = 0.0f, tt = thunderTimer;
                if (tt > 0.0f)
                {
                    float env = powf(clampf(tt / 2.8f, 0, 1), 1.4f);
                    thunder = tanhf(lpThunder * 5.0f) * 0.40f * env * thunderAmp;
                    thunderTimer = fmaxf(0.0f, tt - invSR);
                }
                // goat: "meh-eh-eh" = a nasal tone with a fast vibrato and a stuttering envelope
                float bleat = 0.0f, gt = bleatTimer;
                if (gt > 0.0f)
                {
                    float age = bleatDur - gt;
                    phBleatV += 9.0f * invSR;
                    if (phBleatV > 1) phBleatV -= 1;
                    float f0 = 430.0f * (1.0f + 0.06f * sinf(phBleatV * TWO_PI)) * (1.0f - 0.12f * age / bleatDur);
                    phBleat += f0 * invSR;
                    if (phBleat > 1) phBleat -= 1;
                    float s = sinf(phBleat * TWO_PI) + 0.6f * sinf(phBleat * 2 * TWO_PI) + 0.35f * sinf(phBleat * 3 * TWO_PI) + 0.2f * sinf(phBleat * 5 * TWO_PI);
                    float env = clampf(age * 12.0f, 0, 1) * clampf(gt * 5.0f, 0, 1) * (0.6f + 0.4f * sinf(phBleatV * TWO_PI));
                    bleat = tanhf(s * 0.9f) * 0.16f * env;
                    bleatTimer = fmaxf(0.0f, gt - invSR);
                }
                // seagull: a falling "kee-ow" whistle
                float squawk = 0.0f, qt = squawkTimer;
                if (qt > 0.0f)
                {
                    float age = squawkDur - qt, u = age / squawkDur;
                    phSquawk += (2300.0f - 1100.0f * u) * invSR;
                    if (phSquawk > 1) phSquawk -= 1;
                    float env = clampf(age * 20.0f, 0, 1) * clampf(qt * 8.0f, 0, 1);
                    squawk = (sinf(phSquawk * TWO_PI) + 0.3f * sinf(phSquawk * 2 * TWO_PI)) * 0.07f * env;
                    squawkTimer = fmaxf(0.0f, qt - invSR);
                }
                float mix = clampf(ocean + windS + rainS + engine + horn + bell + crash + thunder + bleat + squawk, -0.98f, 0.98f);
                buffers[b][i] = (short)(mix * 32765.0f);
            }
            waveOutWrite(hWaveOut, &headers[b], sizeof(WAVEHDR));
        }
        if (!queuedAny) Sleep(8);
    }
    waveOutReset(hWaveOut);
    for (int b = 0; b < NUM_BUFS; b++) waveOutUnprepareHeader(hWaveOut, &headers[b], sizeof(WAVEHDR));
    waveOutClose(hWaveOut);
    return 0;
}
static void startAudio()
{
    if (audioRunning) return;
    audioRunning = true;
    HANDLE h = CreateThread(NULL, 0, audioThreadProc, NULL, 0, NULL);
    if (h) CloseHandle(h);
}
#else
static void startAudio() {}
#endif

// =============================================================================
//  GEOMETRY & MODELS (all built once into display lists)
// =============================================================================
static GLUquadric* quad;
static GLuint dlFerry, dlPalm, dlConifer, dlBroad, dlIsl[NUM_ISL], dlObj, dlPort[2], dlTownLights[2];
static GLuint dlPerson[12], dlCar[8], dlTruck[3], dlContainerShip, dlCarCarrier, dlYacht, dlTrawler, dlPilot;
static GLuint dlRivalLaunch, dlBdTrawler, dlNouka, dlSpeedboat, dlDinghy, dlChar[NUM_CHAR], dlSign[2];
static GLuint texCloud[5], texSoft, texFoam, texBN[4];   // texBN: ship name, Sandwip, Sitakunda, rival launch name (Bangla)
static void banglaQuad(GLuint tex, float w, float h);
static bool haveObj = false, useObj = false;
static int objRot = 0;
static V3 lhPos = { 0, 0, 0 };                           // west lighthouse lantern (world)

struct Tree
{
    float x, y, z, rot, sc;
    int type;
};      // 0 palm, 1 conifer, 2 broadleaf
static std::vector<Tree> trees;
struct Lamp
{
    float x, y, z;
    int kind;
};                // world coords; 0 sodium street lamp, 1 white flood
static std::vector<Lamp> lamps;

// ------------------------------------------------------------------ primitive helpers
static void box(float x, float y, float z, float sx, float sy, float sz, float r, float g, float b)
{
    glColor3f(r, g, b);
    glPushMatrix();
    glTranslatef(x, y, z);
    glScalef(sx, sy, sz);
    glutSolidCube(1.0);
    glPopMatrix();
}
static void cylY(float x, float y, float z, float r0, float r1, float h, float cr, float cg, float cb, int sl = 16)
{
    glColor3f(cr, cg, cb);
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(-90, 1, 0, 0);
    gluCylinder(quad, r0, r1, h, sl, 1);
    glPopMatrix();
}
static void capY(float x, float y, float z, float r, float cr, float cg, float cb, int sl = 16)
{
    glColor3f(cr, cg, cb);
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(-90, 1, 0, 0);
    gluDisk(quad, 0, r, sl, 1);
    glPopMatrix();
}
static void cylX(float x, float y, float z, float r, float len, float cr, float cg, float cb, int sl = 12)
{
    glColor3f(cr, cg, cb);
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(90, 0, 1, 0);
    gluCylinder(quad, r, r, len, sl, 1);
    glRotatef(180, 0, 1, 0);
    gluDisk(quad, 0, r, sl, 1);
    glRotatef(180, 0, 1, 0);
    glTranslatef(0, 0, len);
    gluDisk(quad, 0, r, sl, 1);
    glPopMatrix();
}
static void cylZ(float x, float y, float z, float r, float len, float cr, float cg, float cb, int sl = 12)
{
    glColor3f(cr, cg, cb);
    glPushMatrix();
    glTranslatef(x, y, z - len * 0.5f);
    gluCylinder(quad, r, r, len, sl, 1);
    gluDisk(quad, 0, r, sl, 1);
    glTranslatef(0, 0, len);
    gluDisk(quad, 0, r, sl, 1);
    glPopMatrix();
}
static void ellAt(float x, float y, float z, float sx, float sy, float sz, int sl = 10, int st = 7)
{
    glPushMatrix();
    glTranslatef(x, y, z);
    glScalef(sx, sy, sz);
    glutSolidSphere(1.0, sl, st);
    glPopMatrix();
}
// gable roof; ridge runs along z (ridgeAlongZ) or along x
static void prismRoof(float x, float y, float z, float sx, float sy, float sz, bool ridgeAlongZ, float r, float g, float b)
{
    glPushMatrix();
    glTranslatef(x, y, z);
    if (!ridgeAlongZ)
    {
        glRotatef(90, 0, 1, 0);
        float t = sx;
        sx = sz;
        sz = t;
    }
    float hx = sx * 0.5f, hy = sy * 0.5f, hz = sz * 0.5f;
    glColor3f(r, g, b);
    glBegin(GL_QUADS);
    glNormal3f(-sy, hx, 0.0f);
    glVertex3f(-hx, -hy, -hz);
    glVertex3f(-hx, -hy, hz);
    glVertex3f(0, hy, hz);
    glVertex3f(0, hy, -hz);
    glNormal3f(sy, hx, 0.0f);
    glVertex3f(0, hy, -hz);
    glVertex3f(0, hy, hz);
    glVertex3f(hx, -hy, hz);
    glVertex3f(hx, -hy, -hz);
    glEnd();
    glBegin(GL_TRIANGLES);
    glNormal3f(0, 0, -1);
    glVertex3f(-hx, -hy, -hz);
    glVertex3f(0, hy, -hz);
    glVertex3f(hx, -hy, -hz);
    glNormal3f(0, 0, 1);
    glVertex3f(-hx, -hy, hz);
    glVertex3f(hx, -hy, hz);
    glVertex3f(0, hy, hz);
    glEnd();
    glPopMatrix();
}
// rubble-mound breakwater running along x
static void trapBreakwater(float x, float y, float z, float lenX, float h, float wBot, float wTop, float r, float g, float b)
{
    float hx = lenX * 0.5f, hy = h * 0.5f, hb = wBot * 0.5f, ht = wTop * 0.5f;
    float slope = (hb - ht) / h;
    glColor3f(r, g, b);
    glBegin(GL_QUADS);
    glNormal3f(0, 1, 0);
    glVertex3f(x - hx, y + hy, z - ht);
    glVertex3f(x - hx, y + hy, z + ht);
    glVertex3f(x + hx, y + hy, z + ht);
    glVertex3f(x + hx, y + hy, z - ht);
    glNormal3f(0, slope, -1);
    glVertex3f(x - hx, y - hy, z - hb);
    glVertex3f(x - hx, y + hy, z - ht);
    glVertex3f(x + hx, y + hy, z - ht);
    glVertex3f(x + hx, y - hy, z - hb);
    glNormal3f(0, slope, 1);
    glVertex3f(x - hx, y + hy, z + ht);
    glVertex3f(x - hx, y - hy, z + hb);
    glVertex3f(x + hx, y - hy, z + hb);
    glVertex3f(x + hx, y + hy, z + ht);
    glNormal3f(-1, slope, 0);   // seaward head
    glVertex3f(x - hx - (hb - ht), y - hy, z - hb);
    glVertex3f(x - hx - (hb - ht), y - hy, z + hb);
    glVertex3f(x - hx, y + hy, z + ht);
    glVertex3f(x - hx, y + hy, z - ht);
    glNormal3f(0, slope, -1);
    glVertex3f(x - hx - (hb - ht), y - hy, z - hb);
    glVertex3f(x - hx, y + hy, z - ht);
    glVertex3f(x - hx, y - hy, z - hb);
    glVertex3f(x - hx - (hb - ht), y - hy, z - hb);
    glNormal3f(0, slope, 1);
    glVertex3f(x - hx - (hb - ht), y - hy, z + hb);
    glVertex3f(x - hx, y - hy, z + hb);
    glVertex3f(x - hx, y + hy, z + ht);
    glVertex3f(x - hx - (hb - ht), y - hy, z + hb);
    glEnd();
}
// window rows (no colour call: caller sets dark glass, or warm light for night glow)
static void winZ(float x0, float x1, float y0, float y1, float z, float nz, int n)
{
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1.0f, -3.0f);   // no z-fighting with the wall at range
    glNormal3f(0, 0, nz);
    float st = (x1 - x0) / n;
    glBegin(GL_QUADS);
    for (int k = 0; k < n; k++)
    {
        float a = x0 + k * st + st * 0.10f, b = x0 + (k + 1) * st - st * 0.10f;
        glVertex3f(a, y0, z);
        glVertex3f(b, y0, z);
        glVertex3f(b, y1, z);
        glVertex3f(a, y1, z);
    }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
}
static void winX(float x, float z0, float z1, float y0, float y1, float nx, int n)
{
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1.0f, -3.0f);
    glNormal3f(nx, 0, 0);
    float st = (z1 - z0) / n;
    glBegin(GL_QUADS);
    for (int k = 0; k < n; k++)
    {
        float a = z0 + k * st + st * 0.10f, b = z0 + (k + 1) * st - st * 0.10f;
        glVertex3f(x, y0, a);
        glVertex3f(x, y0, b);
        glVertex3f(x, y1, b);
        glVertex3f(x, y1, a);
    }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
}
static void glass()
{
    glColor3f(0.08f, 0.14f, 0.21f);
}
// guard rail polyline (lighting must be off)
static void rail(float x0, float z0, float x1, float z1, float y, float h, float step)
{
    float len = sqrtf(sq(x1 - x0) + sq(z1 - z0));
    int n = (int)(len / step) + 1;
    glBegin(GL_LINES);
    glVertex3f(x0, y + h, z0);
    glVertex3f(x1, y + h, z1);
    glVertex3f(x0, y + h * 0.5f, z0);
    glVertex3f(x1, y + h * 0.5f, z1);
    for (int k = 0; k <= n; k++)
    {
        float t = (float)k / n;
        float x = mixf(x0, x1, t), z = mixf(z0, z1, t);
        glVertex3f(x, y, z);
        glVertex3f(x, y + h, z);
    }
    glEnd();
}
static void wheelZ(float x, float y, float z, float rad, float width)
{
    glColor3f(0.07f, 0.07f, 0.08f);
    glPushMatrix();
    glTranslatef(x, y, z - width * 0.5f);
    gluCylinder(quad, rad, rad, width, 14, 1);
    gluDisk(quad, 0, rad, 14, 1);
    glTranslatef(0, 0, width);
    gluDisk(quad, 0, rad, 14, 1);
    glColor3f(0.70f, 0.72f, 0.75f);
    glTranslatef(0, 0, 0.01f);
    gluDisk(quad, 0, rad * 0.55f, 10, 1);
    glPopMatrix();
}

// ------------------------------------------------------------------ people (1 unit tall, scaled to ~1.75 m)
static const float skinT[5][3] = { {0.95f, 0.80f, 0.68f}, {0.87f, 0.68f, 0.52f}, {0.72f, 0.52f, 0.38f}, {0.55f, 0.38f, 0.27f}, {0.42f, 0.28f, 0.20f} };
static const float hairT[5][3] = { {0.08f, 0.06f, 0.05f}, {0.20f, 0.12f, 0.07f}, {0.35f, 0.22f, 0.10f}, {0.62f, 0.52f, 0.30f}, {0.46f, 0.46f, 0.48f} };
static const float shirtT[8][3] = { {0.80f, 0.20f, 0.20f}, {0.20f, 0.40f, 0.80f}, {0.90f, 0.80f, 0.25f}, {0.20f, 0.60f, 0.35f}, {0.88f, 0.88f, 0.90f}, {0.50f, 0.25f, 0.60f}, {0.95f, 0.55f, 0.20f}, {0.15f, 0.15f, 0.18f} };
static const float pantT[5][3] = { {0.12f, 0.15f, 0.28f}, {0.20f, 0.20f, 0.22f}, {0.38f, 0.32f, 0.24f}, {0.08f, 0.08f, 0.09f}, {0.26f, 0.36f, 0.52f} };

static const float* skinOverride = 0;       // e.g. green for seasick passengers
static void personGeom(int id, float sw)
{
    const float* skin = skinOverride ? skinOverride : skinT[(int)(hash2(id, 1) * 5) % 5];
    const float* hair = hairT[(int)(hash2(id, 2) * 5) % 5];
    const float* shirt = shirtT[(int)(hash2(id, 3) * 8) % 8];
    const float* pant = pantT[(int)(hash2(id, 4) * 5) % 5];
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glPushMatrix();
        glTranslatef(0, 0.47f, sg * 0.055f);
        glRotatef(sg * sw, 0, 0, 1);
        glColor3f(pant[0], pant[1], pant[2]);
        ellAt(0, -0.23f, 0, 0.048f, 0.24f, 0.048f, 8, 6);
        glColor3f(0.1f, 0.1f, 0.1f);
        ellAt(0.03f, -0.46f, 0, 0.07f, 0.03f, 0.045f, 6, 4);
        glPopMatrix();
        glPushMatrix();
        glTranslatef(0, 0.77f, sg * 0.14f);
        glRotatef(-sg * sw, 0, 0, 1);
        glColor3f(shirt[0], shirt[1], shirt[2]);
        ellAt(0, -0.10f, 0, 0.038f, 0.11f, 0.038f, 6, 5);
        if (hash2(id, 8) < 0.5f) glColor3f(skin[0], skin[1], skin[2]);
        ellAt(0.01f, -0.27f, 0, 0.03f, 0.09f, 0.03f, 6, 5);
        glPopMatrix();
    }
    glColor3f(shirt[0], shirt[1], shirt[2]);
    ellAt(0, 0.64f, 0, 0.07f, 0.17f, 0.115f, 8, 6);
    glColor3f(pant[0], pant[1], pant[2]);
    ellAt(0, 0.50f, 0, 0.072f, 0.05f, 0.105f, 6, 4);
    glColor3f(skin[0], skin[1], skin[2]);
    ellAt(0, 0.79f, 0, 0.03f, 0.04f, 0.03f, 5, 4);
    ellAt(0, 0.90f, 0, 0.07f, 0.08f, 0.07f, 8, 6);
    glColor3f(hair[0], hair[1], hair[2]);
    ellAt(-0.02f, 0.945f, 0, 0.068f, 0.062f, 0.072f, 8, 6);
    if (hash2(id, 6) < 0.35f) ellAt(-0.05f, 0.84f, 0, 0.04f, 0.1f, 0.07f, 6, 5);
    if (hash2(id, 7) < 0.25f)
    {
        glColor3f(0.15f, 0.2f, 0.3f);    // backpack
        ellAt(-0.095f, 0.66f, 0, 0.05f, 0.12f, 0.09f, 6, 5);
    }
}
static void buildPeople()
{
    for (int v = 0; v < 12; v++)
    {
        dlPerson[v] = glGenLists(1);
        glNewList(dlPerson[v], GL_COMPILE);
        personGeom(v * 7 + 3, 0.0f);
        glEndList();
    }
}
static void personAt(float x, float y, float z, float yawDeg, int id, float h)
{
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(yawDeg, 0, 1, 0);
    glScalef(h, h, h);
    glCallList(dlPerson[(id % 12 + 12) % 12]);
    glPopMatrix();
}
static void walkerAt(float x, float y, float z, float yawDeg, int id, float h, float ph)
{
    glPushMatrix();
    glTranslatef(x, y + fabsf(sinf(ph)) * 0.03f * h, z);
    glRotatef(yawDeg, 0, 1, 0);
    glScalef(h, h, h);
    personGeom(id * 7 + 3, sinf(ph) * 28.0f);
    glPopMatrix();
}

// ------------------------------------------------------------------ parametric ship hulls
struct HullSpec
{
    float hl, bh, draft, deck, sheerBow, sheerStern, bowRise, sternRise, fine;
};
static V3 hullPt(const HullSpec& h, float u, float s, int sg)
{
    float k = u > 0 ? -h.draft + h.bowRise * u * u * u : -h.draft + h.sternRise * u * u;
    float d = h.deck + (u > 0 ? h.sheerBow * powf(u, 2.5f) : h.sheerStern * u * u);
    float bf;
    if (u <= 0.35f)
    {
        float q = fmaxf(0.0f, -u);
        bf = 1 - 0.3f * q * q * q;
    }
    else
    {
        float t = (u - 0.35f) / 0.65f;
        bf = powf(fmaxf(0.0f, 1 - powf(t, h.fine)), 0.55f);
    }
    float w = h.bh * bf * (0.28f + 0.72f * powf(s, 0.5f));
    return mk(u * h.hl, k + (d - k) * s, sg * w);
}
static V3 hullNrm(const HullSpec& h, float u, float s, int sg)
{
    const float e = 0.01f;
    V3 a = sub(hullPt(h, fminf(1.0f, u + e), s, sg), hullPt(h, fmaxf(-1.0f, u - e), s, sg));
    V3 b = sub(hullPt(h, u, fminf(1.0f, s + e), sg), hullPt(h, u, fmaxf(0.0f, s - e), sg));
    V3 n = norm(cross(a, b));
    if (n.z * sg < 0) n = scl(n, -1);
    return n;
}
static void hullColor(float y, float deckLocal, const float* top, const float* mid)
{
    if (y < 0.25f) glColor3f(0.50f, 0.12f, 0.10f);          // antifouling below the waterline
    else if (y < 0.60f) glColor3f(0.07f, 0.07f, 0.08f);     // boot-top
    else if (y < deckLocal - 0.9f) glColor3f(mid[0], mid[1], mid[2]);
    else glColor3f(top[0], top[1], top[2]);
}
static void drawHull(const HullSpec& h, const float* top, const float* mid, const float* deckCol)
{
    const int NI = 48, NJ = 16;
    for (int sg = -1; sg <= 1; sg += 2)
        for (int j = 0; j < NJ; j++)
        {
            glBegin(GL_QUAD_STRIP);
            for (int i = 0; i <= NI; i++)
            {
                float u = -1 + 2.0f * i / NI;
                float dl = hullPt(h, u, 1, sg).y;
                for (int q = 0; q < 2; q++)
                {
                    float s = (float)(j + q) / NJ;
                    V3 p = hullPt(h, u, s, sg), n = hullNrm(h, u, s, sg);
                    hullColor(p.y, dl, top, mid);
                    glNormal3f(n.x, n.y, n.z);
                    glVertex3f(p.x, p.y, p.z);
                }
            }
            glEnd();
        }
    glNormal3f(-1, 0, 0);                                    // transom
    glBegin(GL_QUAD_STRIP);
    for (int j = 0; j <= NJ; j++)
    {
        float s = (float)j / NJ;
        V3 a = hullPt(h, -1, s, 1), b = hullPt(h, -1, s, -1);
        hullColor(a.y, hullPt(h, -1, 1, 1).y, top, mid);
        glVertex3f(a.x - 0.01f, a.y, a.z);
        glVertex3f(b.x - 0.01f, b.y, b.z);
    }
    glEnd();
    glColor3f(deckCol[0], deckCol[1], deckCol[2]);           // weather deck
    glNormal3f(0, 1, 0);
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= NI; i++)
    {
        float u = -1 + 2.0f * i / NI;
        V3 a = hullPt(h, u, 1, 1), b = hullPt(h, u, 1, -1);
        glVertex3f(a.x, a.y + 0.02f, a.z);
        glVertex3f(b.x, b.y + 0.02f, b.z);
    }
    glEnd();
}

// ------------------------------------------------------------------ the ferry (42 m)
static HullSpec ferryHull = { HL, BH, DRAFT, 3.2f, 1.4f, 0.25f, 1.9f, 0.9f, 1.8f };
static float ferryDeckY(float x)
{
    float u = x / HL;
    return 3.2f + (u > 0 ? 1.4f * powf(u, 2.5f) : 0.25f * u * u);
}

static void ferryWindows(float o)
{
    winZ(-15.0f, 7.0f, 4.0f, 5.4f, 3.50f + o, 1, 14);          // main deck saloon (inside the open gallery)
    winZ(-15.0f, 7.0f, 4.0f, 5.4f, -3.50f - o, -1, 14);
    winX(8.0f + o, -3.3f, 3.3f, 4.0f, 5.4f, 1, 6);
    winX(-16.0f - o, -3.3f, 3.3f, 4.0f, 5.4f, -1, 6);
    winZ(-12.4f, 3.5f, 6.9f, 8.0f, 3.2f + o, 1, 10);           // upper deck cabins
    winZ(-12.4f, 3.5f, 6.9f, 8.0f, -3.2f - o, -1, 10);
    winX(4.0f + o, -3.0f, 3.0f, 6.9f, 8.0f, 1, 5);
    winX(5.0f + o, -3.4f, 3.4f, 9.4f, 10.6f, 1, 7);            // wheelhouse
    winZ(-0.6f, 4.6f, 9.4f, 10.6f, 3.6f + o, 1, 4);
    winZ(-0.6f, 4.6f, 9.4f, 10.6f, -3.6f - o, -1, 4);
}
// A band that follows the curved hull side between two heights (used for the painted stripe
// and the Bangla name). Texture s runs bow-wards on starboard and stern-wards on port, so the
// name reads left to right from either side.
static void hullBand(const HullSpec& h, float u0, float u1, float y0, float y1, int sg, float out, bool tex)
{
    const int N = 28;
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= N; i++)
    {
        float t = (float)i / N, u = mixf(u0, u1, t);
        float k = u > 0 ? -h.draft + h.bowRise * u * u * u : -h.draft + h.sternRise * u * u;
        float d = h.deck + (u > 0 ? h.sheerBow * powf(u, 2.5f) : h.sheerStern * u * u);
        for (int q = 0; q < 2; q++)
        {
            float y = q ? y1 : y0;
            float sp = clampf((y - k) / (d - k), 0.0f, 1.0f);
            V3 pnt = hullPt(h, u, sp, sg), n = hullNrm(h, u, sp, sg);
            pnt = add(pnt, scl(n, out));
            glNormal3f(n.x, n.y, n.z);
            if (tex) glTexCoord2f(sg > 0 ? t : 1.0f - t, (float)q);
            glVertex3f(pnt.x, pnt.y, pnt.z);
        }
    }
    glEnd();
}
// livery 0: our MV CR-ER DOA (bottle green, red & green trim, yellow name)
// livery 1: the rival launch MV SONAR TORI (royal blue, yellow & blue trim, white name)
static void buildLaunch(GLuint& list, int livery)
{
    static const float white[3] = { 0.95f, 0.95f, 0.96f }, deck[3] = { 0.50f, 0.40f, 0.30f };
    static const float hullG[3] = { 0.04f, 0.33f, 0.22f }, hullB[3] = { 0.07f, 0.20f, 0.55f };
    const float* green = livery ? hullB : hullG;
    const float W0 = 0.95f;
    const float RED[3] = { livery ? 0.98f : 0.82f, livery ? 0.76f : 0.12f, livery ? 0.10f : 0.12f };
    const float GRN[3] = { livery ? 0.10f : 0.05f, livery ? 0.28f : 0.45f, livery ? 0.70f : 0.25f };
    const float YEL[3] = { 1.0f, livery ? 1.0f : 0.82f, livery ? 1.0f : 0.12f };
    const GLuint nameTex = texBN[livery ? 3 : 0];
    list = glGenLists(1);
    glNewList(list, GL_COMPILE);
    drawHull(ferryHull, white, green, deck);

    // red sheer stripe + thin yellow line, following the hull
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glColor3f(RED[0], RED[1], RED[2]);
        hullBand(ferryHull, -0.98f, 0.97f, 2.15f, 2.45f, sg, 0.02f, false);
        glColor3f(YEL[0], YEL[1], YEL[2]);
        hullBand(ferryHull, -0.98f, 0.97f, 2.02f, 2.10f, sg, 0.02f, false);
    }
    // the ship's name in Bangla, painted big on both bows, and across the stern
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, nameTex);
    glEnable(GL_ALPHA_TEST);
    glAlphaFunc(GL_GREATER, 0.35f);
    glColor3f(YEL[0], YEL[1], YEL[2]);
    for (int sg = -1; sg <= 1; sg += 2) hullBand(ferryHull, 0.22f, 0.50f, 0.70f, 2.00f, sg, 0.04f, true);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_TEXTURE_2D);
    glPushMatrix();
    glTranslatef(-HL - 0.03f, 1.05f, 0);
    glRotatef(-90, 0, 1, 0);
    glColor3f(YEL[0], YEL[1], YEL[2]);
    banglaQuad(nameTex, 5.2f, 1.3f);
    glPopMatrix();

    // foredeck bulwark
    glColor3f(0.94f, 0.94f, 0.95f);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glNormal3f(0, 0, (float)sg);
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= 24; i++)
        {
            float u = 0.38f + 0.62f * i / 24.0f;
            V3 p = hullPt(ferryHull, u, 1, sg);
            glVertex3f(p.x, p.y, p.z * 0.985f);
            glVertex3f(p.x, p.y + 1.05f, p.z * 0.985f);
        }
        glEnd();
    }
    // main deck: enclosed saloon inside an open gallery with pillars (typical of river launches)
    box(-4.0f, 4.6f, 0, 24.0f, 2.8f, 7.0f, W0, W0, W0 + 0.01f);
    box(-4.0f, 6.05f, 0, 24.6f, 0.12f, 8.9f, W0, W0, W0);                      // gallery roof
    box(-4.0f, 5.98f, 4.46f, 24.6f, 0.36f, 0.05f, RED[0], RED[1], RED[2]);      // red fascia
    box(-4.0f, 5.98f, -4.46f, 24.6f, 0.36f, 0.05f, RED[0], RED[1], RED[2]);
    for (int k = 0; k < 11; k++)
        for (int sg = -1; sg <= 1; sg += 2)
            box(-15.7f + k * 2.36f, 4.62f, sg * 4.32f, 0.14f, 2.75f, 0.14f, W0, W0, W0);
    // upper deck: cabins with their own gallery, green fascia
    box(-4.5f, 7.35f, 0, 17.0f, 2.5f, 6.4f, W0, W0, W0 + 0.01f);
    box(-4.5f, 8.66f, 0, 17.4f, 0.12f, 8.6f, W0, W0, W0);
    box(-4.5f, 8.58f, 4.31f, 17.4f, 0.32f, 0.05f, GRN[0], GRN[1], GRN[2]);
    box(-4.5f, 8.58f, -4.31f, 17.4f, 0.32f, 0.05f, GRN[0], GRN[1], GRN[2]);
    for (int k = 0; k < 8; k++)
        for (int sg = -1; sg <= 1; sg += 2)
            box(-12.8f + k * 2.36f, 7.35f, sg * 4.15f, 0.12f, 2.5f, 0.12f, W0, W0, W0);
    // wheelhouse with bridge wings
    box(2.0f, 9.8f, 0, 6.0f, 2.4f, 7.2f, W0, W0, W0 + 0.01f);
    box(3.2f, 8.75f, 0, 2.6f, 0.3f, 10.6f, 0.92f, 0.92f, 0.93f);
    box(3.2f, 9.3f, 5.25f, 2.6f, 0.9f, 0.1f, 0.92f, 0.92f, 0.93f);
    box(3.2f, 9.3f, -5.25f, 2.6f, 0.9f, 0.1f, 0.92f, 0.92f, 0.93f);
    box(2.2f, 11.1f, 0, 6.9f, 0.2f, 7.8f, RED[0] * 0.9f, RED[1], RED[2]);         // red roof with visor
    // name board above the wheelhouse windows
    box(5.45f, 11.62f, 0, 0.08f, 0.95f, 3.9f, GRN[0], GRN[1], GRN[2]);
    glPushMatrix();
    glTranslatef(5.5f, 11.62f, 0);
    glRotatef(90, 0, 1, 0);
    glColor3f(YEL[0], YEL[1], YEL[2]);
    banglaQuad(nameTex, 3.6f, 0.9f);
    glPopMatrix();
    // bow searchlight on the wheelhouse roof
    cylY(4.4f, 11.2f, 0, 0.12f, 0.12f, 1.0f, 0.25f, 0.25f, 0.27f);
    cylX(4.15f, 12.45f, 0, 0.28f, 0.55f, 0.20f, 0.20f, 0.22f);
    glColor3f(0.95f, 0.93f, 0.80f);
    glPushMatrix();
    glTranslatef(4.71f, 12.45f, 0);
    glRotatef(90, 0, 1, 0);
    gluDisk(quad, 0, 0.25f, 14, 1);
    glPopMatrix();
    glass();
    ferryWindows(0.01f);

    // funnel in green and red bands + exhaust pipes
    glPushMatrix();
    glTranslatef(-9.5f, 0, 0);
    glScalef(1.0f, 1.0f, 0.7f);
    cylY(0, 8.6f, 0, 1.7f, 1.55f, 3.0f, W0, W0, W0);
    cylY(0, 11.6f, 0, 1.55f, 1.5f, 0.5f, GRN[0], GRN[1], GRN[2]);
    cylY(0, 12.1f, 0, 1.5f, 1.48f, 0.5f, RED[0], RED[1], RED[2]);
    cylY(0, 12.6f, 0, 1.48f, 1.45f, 0.8f, 0.06f, 0.06f, 0.07f);
    capY(0, 13.4f, 0, 1.45f, 0.05f, 0.05f, 0.05f);
    glPopMatrix();
    cylY(-9.9f, 13.4f, 0.4f, 0.22f, 0.2f, 0.7f, 0.35f, 0.35f, 0.37f);
    cylY(-9.9f, 13.4f, -0.4f, 0.22f, 0.2f, 0.7f, 0.35f, 0.35f, 0.37f);
    cylY(-8.6f, 12.6f, 0.0f, 0.12f, 0.12f, 0.7f, 0.80f, 0.62f, 0.20f);     // steam whistle

    // mast, yard, radar pedestal, loudspeaker horns
    cylY(1.5f, 11.2f, 0, 0.13f, 0.08f, 6.5f, 0.85f, 0.85f, 0.87f);
    box(1.5f, 15.6f, 0, 0.14f, 0.14f, 3.2f, 0.85f, 0.85f, 0.87f);
    cylY(3.8f, 11.2f, 0, 0.25f, 0.2f, 0.5f, 0.55f, 0.55f, 0.58f);
    cylY(-1.0f, 11.2f, 1.2f, 0.05f, 0.04f, 2.5f, 0.85f, 0.85f, 0.87f);     // VHF whips
    cylY(-1.0f, 11.2f, -1.2f, 0.05f, 0.04f, 2.5f, 0.85f, 0.85f, 0.87f);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glColor3f(0.85f, 0.85f, 0.80f);
        glPushMatrix();
        glTranslatef(1.5f, 14.4f, sg * 0.2f);
        glRotatef(sg * 90.0f - 90.0f, 0, 1, 0);
        glutSolidCone(0.22, 0.5, 10, 1);
        glPopMatrix();
    }
    // stern flagstaff (the flag itself flutters, drawn every frame)
    cylY(-20.2f, ferryDeckY(-20.2f), 0, 0.06f, 0.04f, 5.6f, 0.85f, 0.85f, 0.87f);

    // orange life rings on the gallery rails and old tyres as fenders along the hull
    for (int sg = -1; sg <= 1; sg += 2)
        for (int k = 0; k < 4; k++)
        {
            glColor3f(0.98f, 0.42f, 0.06f);
            glPushMatrix();
            glTranslatef(-13.0f + k * 6.0f, 3.95f, sg * 4.40f);
            glutSolidTorus(0.075, 0.33, 8, 16);
            glPopMatrix();
        }
    for (int sg = -1; sg <= 1; sg += 2)
        for (int k = 0; k < 9; k++)
        {
            float x = -16.0f + k * 3.6f, u = x / HL;
            if (x > 3.5f && x < 11.5f) continue;              // keep the painted name clear
            float kk = u > 0 ? -DRAFT + 1.9f * u * u * u : -DRAFT + 0.9f * u * u;
            float dd = 3.2f + (u > 0 ? 1.4f * powf(u, 2.5f) : 0.25f * u * u);
            V3 hp = hullPt(ferryHull, u, clampf((1.3f - kk) / (dd - kk), 0, 1), sg);
            glColor3f(0.07f, 0.07f, 0.08f);
            glPushMatrix();
            glTranslatef(x, 1.3f, hp.z + sg * 0.22f);
            glutSolidTorus(0.16, 0.42, 8, 14);
            glPopMatrix();
        }
    // liferaft canisters on the aft saloon roof
    for (int sg = -1; sg <= 1; sg += 2)
        for (int k = 0; k < 3; k++) cylX(-15.6f, 6.45f, sg * (3.6f - k * 0.75f), 0.35f, 1.3f, 0.95f, 0.95f, 0.95f);
    // mooring bitts & winches
    for (int sg = -1; sg <= 1; sg += 2)
    {
        cylY(16.5f, ferryDeckY(16.5f), sg * 2.0f, 0.22f, 0.22f, 0.6f, 0.15f, 0.15f, 0.16f);
        cylY(-19.0f, ferryDeckY(-19.0f), sg * 3.4f, 0.22f, 0.22f, 0.6f, 0.15f, 0.15f, 0.16f);
        box(18.0f, 3.5f, sg * 2.97f, 0.9f, 0.6f, 0.08f, 0.12f, 0.12f, 0.13f);   // anchors in hawse pockets
    }
    cylZ(14.5f, ferryDeckY(14.5f) + 0.45f, 0, 0.45f, 2.2f, 0.25f, 0.45f, 0.30f);

    // festival bunting from the masthead to the bow and to the stern flagstaff
    {
        static const float bc[5][3] = { {0.85f, 0.12f, 0.12f}, {0.05f, 0.55f, 0.25f}, {1.0f, 0.82f, 0.12f}, {0.15f, 0.35f, 0.80f}, {0.95f, 0.95f, 0.95f} };
        V3 ends[2][2] = { { mk(1.5f, 17.5f, 0), mk(20.6f, 5.4f, 0) }, { mk(1.5f, 17.5f, 0), mk(-20.2f, ferryDeckY(-20.2f) + 5.4f, 0) } };
        glNormal3f(0, 0, 1);
        for (int l = 0; l < 2; l++)
        {
            V3 A = ends[l][0], B = ends[l][1];
            float len = len3(sub(B, A));
            int n = (int)(len / 0.9f);
            glBegin(GL_TRIANGLES);
            for (int k = 1; k < n; k++)
            {
                float t0 = (float)k / n, t1 = (k + 0.6f) / n;
                V3 p0 = add(A, scl(sub(B, A), t0)), p1 = add(A, scl(sub(B, A), t1));
                p0.y -= sinf(t0 * PI) * 1.2f;
                p1.y -= sinf(t1 * PI) * 1.2f;
                const float* c = bc[k % 5];
                glColor3f(c[0], c[1], c[2]);
                glVertex3f(p0.x, p0.y, 0);
                glVertex3f(p1.x, p1.y, 0);
                glVertex3f((p0.x + p1.x) * 0.5f, (p0.y + p1.y) * 0.5f - 0.45f, 0);
            }
            glEnd();
        }
    }

    // guard rails
    glDisable(GL_LIGHTING);
    glColor3f(0.92f, 0.92f, 0.94f);
    glLineWidth(1.4f);
    rail(-13.0f, -4.0f, -1.0f, -4.0f, 8.6f, 1.0f, 1.4f);
    rail(-13.0f, 4.0f, -1.0f, 4.0f, 8.6f, 1.0f, 1.4f);
    rail(-13.0f, -4.0f, -13.0f, 4.0f, 8.6f, 1.0f, 1.4f);
    rail(-16.0f, -4.3f, -13.0f, -4.3f, 6.0f, 1.0f, 1.4f);
    rail(-16.0f, 4.3f, -13.0f, 4.3f, 6.0f, 1.0f, 1.4f);
    rail(-16.0f, -4.3f, -16.0f, 4.3f, 6.0f, 1.0f, 1.4f);
    rail(-1.0f, -3.6f, 5.3f, -3.6f, 11.2f, 0.9f, 1.4f);
    rail(-1.0f, 3.6f, 5.3f, 3.6f, 11.2f, 0.9f, 1.4f);
    rail(-16.0f, 4.36f, 8.3f, 4.36f, 3.25f, 1.0f, 1.2f);          // main deck gallery rails
    rail(-16.0f, -4.36f, 8.3f, -4.36f, 3.25f, 1.0f, 1.2f);
    rail(-13.0f, 4.2f, 4.0f, 4.2f, 6.1f, 1.0f, 1.2f);             // upper gallery rails
    rail(-13.0f, -4.2f, 4.0f, -4.2f, 6.1f, 1.0f, 1.2f);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glBegin(GL_LINE_STRIP);
        for (int i = 0; i <= 12; i++)
        {
            V3 p = hullPt(ferryHull, -1.0f + 0.24f * i / 12.0f, 1, sg);
            glVertex3f(p.x, p.y + 1.0f, p.z * 0.97f);
        }
        glEnd();
    }
    glLineWidth(1.0f);
    glEnable(GL_LIGHTING);
    glEndList();
}

// ------------------------------------------------------------------ AI vessels
static const float boxPal[8][3] = { {0.78f, 0.22f, 0.16f}, {0.16f, 0.38f, 0.68f}, {0.86f, 0.64f, 0.12f}, {0.20f, 0.52f, 0.32f},
    {0.85f, 0.85f, 0.86f}, {0.45f, 0.20f, 0.12f}, {0.10f, 0.45f, 0.55f}, {0.92f, 0.45f, 0.10f}
};
static void buildContainerShip()
{
    HullSpec h = { 80.0f, 12.5f, 9.0f, 7.0f, 4.0f, 1.0f, 6.0f, 3.0f, 2.6f };
    static const float top[3] = { 0.12f, 0.20f, 0.32f }, mid[3] = { 0.12f, 0.20f, 0.32f }, deck[3] = { 0.40f, 0.30f, 0.25f };
    dlContainerShip = glGenLists(1);
    glNewList(dlContainerShip, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(-58.0f, 14.5f, 0, 12.0f, 15.0f, 20.0f, 0.93f, 0.93f, 0.94f);          // accommodation
    box(-54.5f, 23.2f, 0, 6.0f, 2.4f, 25.6f, 0.93f, 0.93f, 0.94f);           // bridge with wings
    box(-54.5f, 24.5f, 0, 6.4f, 0.25f, 26.0f, 0.30f, 0.32f, 0.35f);
    glass();
    winX(-51.49f, -12.5f, 12.5f, 22.6f, 23.8f, 1, 16);
    for (int f = 0; f < 4; f++)
    {
        winX(-51.99f, -9.0f, 9.0f, 9.0f + f * 3.3f, 10.2f + f * 3.3f, 1, 8);
        winZ(-63.5f, -52.5f, 9.0f + f * 3.3f, 10.2f + f * 3.3f, 10.01f, 1, 5);
        winZ(-63.5f, -52.5f, 9.0f + f * 3.3f, 10.2f + f * 3.3f, -10.01f, -1, 5);
    }
    box(-67.0f, 20.0f, 0, 6.0f, 10.0f, 7.0f, 0.12f, 0.12f, 0.14f);           // funnel
    box(-67.0f, 23.0f, 0, 6.1f, 1.4f, 7.1f, 0.85f, 0.20f, 0.15f);
    cylY(-55.0f, 24.6f, 0, 0.25f, 0.15f, 8.0f, 0.85f, 0.85f, 0.87f);
    cylY(74.0f, 10.5f, 0, 0.22f, 0.15f, 9.0f, 0.85f, 0.85f, 0.87f);
    for (float bx = -46.0f; bx < 66.0f; bx += 6.4f)
    {
        float u = bx / 80.0f;
        float deckY = 7.0f + (u > 0 ? 4.0f * powf(u, 2.5f) : 0.0f);
        float halfW = hullPt(h, u + 0.04f, 1, 1).z - 1.4f;
        int bay = (int)((bx + 46.0f) / 6.4f);
        for (int row = -4; row <= 4; row++)
        {
            float z = row * 2.55f;
            if (fabsf(z) + 1.2f > halfW) continue;
            int tiers = 1 + (int)(hash2(bay, row + 20) * 3.99f);
            if (u > 0.55f) tiers = std::min(tiers, 2);
            for (int t = 0; t < tiers; t++)
            {
                const float* c = boxPal[(int)(hash2(bay * 31 + t, row) * 8) % 8];
                box(bx, deckY + 1.32f + t * 2.6f, z, 6.0f, 2.56f, 2.40f, c[0], c[1], c[2]);
            }
        }
    }
    glEndList();
}
static void buildCarCarrier()
{
    HullSpec h = { 90.0f, 15.0f, 8.5f, 4.0f, 2.0f, 0.5f, 5.0f, 2.5f, 3.2f };
    static const float top[3] = { 0.92f, 0.92f, 0.93f }, mid[3] = { 0.60f, 0.12f, 0.12f }, deck[3] = { 0.5f, 0.5f, 0.5f };
    dlCarCarrier = glGenLists(1);
    glNewList(dlCarCarrier, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(-10.0f, 18.0f, 0, 156.0f, 28.0f, 29.6f, 0.93f, 0.93f, 0.94f);
    glColor3f(0.93f, 0.93f, 0.94f);
    ellAt(68.0f, 18.0f, 0, 12.0f, 14.0f, 14.8f, 20, 12);
    box(-10.0f, 8.0f, 14.82f, 156.0f, 1.4f, 0.05f, 0.10f, 0.25f, 0.60f);
    box(-10.0f, 8.0f, -14.82f, 156.0f, 1.4f, 0.05f, 0.10f, 0.25f, 0.60f);
    box(58.0f, 33.3f, 0, 10.0f, 2.6f, 30.0f, 0.93f, 0.93f, 0.94f);
    glass();
    winX(63.01f, -14.0f, 14.0f, 32.5f, 34.0f, 1, 14);
    box(-80.0f, 35.0f, 0, 6.0f, 6.0f, 5.0f, 0.12f, 0.12f, 0.14f);
    box(-80.0f, 36.5f, 0, 6.1f, 1.2f, 5.1f, 0.10f, 0.25f, 0.60f);
    box(-86.0f, 9.0f, 0, 6.0f, 9.0f, 12.0f, 0.30f, 0.32f, 0.35f);             // stern ramp
    glEndList();
}
static void buildYacht()
{
    HullSpec h = { 6.0f, 1.9f, 0.7f, 1.0f, 0.25f, 0.05f, 0.5f, 0.3f, 1.6f };
    static const float top[3] = { 0.97f, 0.97f, 0.98f }, mid[3] = { 0.10f, 0.18f, 0.40f }, deck[3] = { 0.70f, 0.60f, 0.45f };
    dlYacht = glGenLists(1);
    glNewList(dlYacht, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(0.3f, -1.15f, 0, 1.6f, 1.5f, 0.18f, 0.15f, 0.15f, 0.17f);
    box(0.8f, 1.25f, 0, 3.6f, 0.5f, 1.9f, 0.97f, 0.97f, 0.98f);
    glass();
    winZ(-0.6f, 2.2f, 1.15f, 1.38f, 0.96f, 1, 3);
    winZ(-0.6f, 2.2f, 1.15f, 1.38f, -0.96f, -1, 3);
    cylY(1.0f, 1.5f, 0, 0.09f, 0.06f, 15.0f, 0.80f, 0.80f, 0.82f);
    cylX(-4.2f, 2.5f, 0, 0.07f, 5.2f, 0.80f, 0.80f, 0.82f);
    glColor3f(0.97f, 0.96f, 0.92f);
    glBegin(GL_TRIANGLES);
    glNormal3f(0, 0, 1);
    glVertex3f(0.95f, 2.6f, 0.02f);
    glVertex3f(0.95f, 16.0f, 0.02f);
    glVertex3f(-4.1f, 2.6f, 0.02f);
    glVertex3f(1.05f, 14.6f, -0.05f);
    glVertex3f(5.8f, 1.5f, -0.05f);
    glVertex3f(-0.6f, 2.1f, -0.05f);
    glEnd();
    glEndList();
}
static void buildTrawler()
{
    HullSpec h = { 11.0f, 3.4f, 2.4f, 2.2f, 1.2f, 0.2f, 1.6f, 0.8f, 1.6f };
    static const float top[3] = { 0.95f, 0.95f, 0.95f }, mid[3] = { 0.12f, 0.28f, 0.55f }, deck[3] = { 0.45f, 0.40f, 0.35f };
    dlTrawler = glGenLists(1);
    glNewList(dlTrawler, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(4.0f, 3.6f, 0, 4.0f, 2.8f, 4.4f, 0.95f, 0.95f, 0.95f);
    box(4.0f, 5.1f, 0, 4.4f, 0.2f, 4.8f, 0.2f, 0.3f, 0.5f);
    glass();
    winX(6.01f, -1.8f, 1.8f, 4.0f, 4.7f, 1, 4);
    cylY(4.5f, 5.2f, 0, 0.1f, 0.08f, 5.0f, 0.8f, 0.8f, 0.8f);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        box(-8.5f, 4.2f, sg * 2.6f, 0.3f, 4.0f, 0.3f, 0.95f, 0.55f, 0.1f);
        glPushMatrix();
        glTranslatef(1.0f, 5.0f, sg * 1.6f);
        glRotatef(sg * 55.0f, 1, 0, 0);
        box(0, 4.0f, 0, 0.14f, 8.0f, 0.14f, 0.7f, 0.7f, 0.7f);
        glPopMatrix();
    }
    box(-8.5f, 6.2f, 0, 0.3f, 0.3f, 5.5f, 0.95f, 0.55f, 0.1f);
    cylZ(-6.0f, 3.1f, 0, 0.8f, 3.2f, 0.3f, 0.45f, 0.3f);
    glEndList();
}
static void buildPilot()
{
    HullSpec h = { 7.0f, 2.4f, 1.2f, 1.6f, 0.6f, 0.1f, 1.0f, 0.4f, 1.7f };
    static const float top[3] = { 0.98f, 0.45f, 0.08f }, mid[3] = { 0.10f, 0.10f, 0.11f }, deck[3] = { 0.4f, 0.4f, 0.42f };
    dlPilot = glGenLists(1);
    glNewList(dlPilot, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(0.5f, 2.6f, 0, 4.0f, 2.0f, 3.4f, 0.98f, 0.45f, 0.08f);
    box(0.5f, 3.7f, 0, 4.3f, 0.15f, 3.7f, 0.2f, 0.2f, 0.22f);
    glass();
    winX(2.51f, -1.4f, 1.4f, 2.9f, 3.4f, 1, 3);
    cylY(0.0f, 3.8f, 0, 0.07f, 0.05f, 2.4f, 0.8f, 0.8f, 0.8f);
    glEndList();
}

// ------------------------------------------------------------------ local Bangladeshi boats
static void buildBdTrawler()
{
    // a wooden engine trawler, hull painted in bright bands as they are on the Meghna
    HullSpec h = { 9.0f, 2.5f, 1.6f, 1.6f, 1.5f, 0.7f, 1.2f, 0.8f, 1.5f };
    static const float top[3] = { 0.80f, 0.14f, 0.12f }, mid[3] = { 0.12f, 0.30f, 0.65f }, deck[3] = { 0.55f, 0.42f, 0.28f };
    dlBdTrawler = glGenLists(1);
    glNewList(dlBdTrawler, GL_COMPILE);
    drawHull(h, top, mid, deck);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glColor3f(1.0f, 0.82f, 0.10f);
        hullBand(h, -0.95f, 0.95f, 0.95f, 1.15f, sg, 0.02f, false);
        glColor3f(0.10f, 0.60f, 0.30f);
        hullBand(h, -0.95f, 0.95f, 0.70f, 0.85f, sg, 0.02f, false);
        glColor3f(0.97f, 0.97f, 0.97f);
        hullBand(h, 0.55f, 0.92f, 1.25f, 1.55f, sg, 0.03f, false);
    }
    box(-4.5f, 2.6f, 0, 4.2f, 2.0f, 3.4f, 0.55f, 0.34f, 0.18f);           // wooden wheelhouse / cabin
    box(-4.5f, 3.7f, 0, 4.8f, 0.15f, 4.0f, 0.10f, 0.55f, 0.30f);          // green roof
    glass();
    winX(-2.39f, -1.2f, 1.2f, 2.5f, 3.2f, 1, 3);
    cylY(-1.0f, 1.6f, 0, 0.09f, 0.06f, 6.5f, 0.55f, 0.40f, 0.25f);       // bamboo mast
    glColor3f(0.85f, 0.12f, 0.12f);                                       // pennant
    glNormal3f(0, 0, 1);
    glBegin(GL_TRIANGLES);
    glVertex3f(-1.0f, 8.0f, 0);
    glVertex3f(-1.0f, 7.4f, 0);
    glVertex3f(-2.6f, 7.7f, 0);
    glEnd();
    glColor3f(0.10f, 0.30f, 0.18f);                                       // heap of nets on the foredeck
    ellAt(3.5f, 2.0f, 0, 2.0f, 0.6f, 1.4f, 10, 6);
    for (int sg = -1; sg <= 1; sg += 2)
        for (int k = 0; k < 3; k++)
        {
            glColor3f(0.07f, 0.07f, 0.08f);
            glPushMatrix();
            glTranslatef(-4.0f + k * 3.5f, 1.0f, sg * 2.55f);
            glutSolidTorus(0.12, 0.32, 6, 12);
            glPopMatrix();
        }
    personAt(2.0f, 1.6f, 1.0f, 90.0f, 5, 1.68f);
    personAt(-2.2f, 1.6f, -0.8f, 0.0f, 9, 1.72f);
    glEndList();
}
static void buildNouka()
{
    // country boat: high curved ends, bamboo-mat shelter, patched square sail
    HullSpec h = { 5.5f, 1.3f, 0.5f, 0.6f, 1.1f, 1.1f, 0.8f, 0.9f, 1.3f };
    static const float top[3] = { 0.36f, 0.23f, 0.12f }, mid[3] = { 0.30f, 0.19f, 0.10f }, deck[3] = { 0.45f, 0.32f, 0.18f };
    dlNouka = glGenLists(1);
    glNewList(dlNouka, GL_COMPILE);
    drawHull(h, top, mid, deck);
    glColor3f(0.64f, 0.52f, 0.31f);                                       // chhoi (bamboo-mat roof)
    for (int k = 0; k < 12; k++)
    {
        float a0 = PI * k / 12, a1 = PI * (k + 1) / 12;
        glBegin(GL_QUADS);
        glNormal3f(0, sinf((a0 + a1) * 0.5f), cosf((a0 + a1) * 0.5f));
        glVertex3f(-2.2f, 0.6f + sinf(a0) * 1.0f, cosf(a0) * 1.05f);
        glVertex3f(1.0f, 0.6f + sinf(a0) * 1.0f, cosf(a0) * 1.05f);
        glVertex3f(1.0f, 0.6f + sinf(a1) * 1.0f, cosf(a1) * 1.05f);
        glVertex3f(-2.2f, 0.6f + sinf(a1) * 1.0f, cosf(a1) * 1.05f);
        glEnd();
    }
    cylY(2.0f, 0.5f, 0, 0.07f, 0.05f, 7.0f, 0.60f, 0.48f, 0.28f);         // bamboo mast
    cylZ(2.05f, 6.8f, 0, 0.05f, 3.8f, 0.60f, 0.48f, 0.28f);               // yard
    static const float pc[6][3] = { {0.72f, 0.45f, 0.22f}, {0.80f, 0.60f, 0.35f}, {0.55f, 0.32f, 0.20f}, {0.85f, 0.55f, 0.25f}, {0.65f, 0.38f, 0.18f}, {0.78f, 0.66f, 0.45f} };
    glNormal3f(1, 0, 0);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 2; c++)
        {
            const float* cc = pc[(r * 2 + c) % 6];
            glColor3f(cc[0], cc[1], cc[2]);
            float y0 = 1.8f + r * 1.65f, y1 = y0 + 1.65f, z0 = -1.8f + c * 1.8f, z1 = z0 + 1.8f;
            glBegin(GL_QUADS);
            glVertex3f(2.12f, y0, z0);
            glVertex3f(2.12f, y0, z1);
            glVertex3f(2.12f, y1, z1);
            glVertex3f(2.12f, y1, z0);
            glEnd();
        }
    personAt(-4.4f, 0.8f, 0.0f, 0.0f, 3, 1.66f);                          // majhi at the steering oar
    glColor3f(0.50f, 0.36f, 0.20f);
    glPushMatrix();
    glTranslatef(-4.6f, 1.6f, 0.2f);
    glRotatef(-35.0f, 0, 0, 1);
    glRotatef(90, 0, 1, 0);
    glRotatef(180, 1, 0, 0);
    gluCylinder(quad, 0.05f, 0.05f, 3.2f, 6, 1);
    glPopMatrix();
    glEndList();
}
static void buildSpeedboat()
{
    HullSpec h = { 3.5f, 1.2f, 0.4f, 0.7f, 0.35f, 0.05f, 0.45f, 0.1f, 1.5f };
    static const float top[3] = { 0.96f, 0.96f, 0.97f }, mid[3] = { 0.80f, 0.10f, 0.12f }, deck[3] = { 0.85f, 0.85f, 0.82f };
    dlSpeedboat = glGenLists(1);
    glNewList(dlSpeedboat, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(0.3f, 1.0f, 0, 0.9f, 0.7f, 1.2f, 0.92f, 0.92f, 0.93f);             // console
    glColor3f(0.15f, 0.25f, 0.32f);                                       // windscreen
    glNormal3f(1, 0.5f, 0);
    glBegin(GL_QUADS);
    glVertex3f(0.75f, 1.35f, -0.6f);
    glVertex3f(0.75f, 1.35f, 0.6f);
    glVertex3f(0.55f, 1.80f, 0.6f);
    glVertex3f(0.55f, 1.80f, -0.6f);
    glEnd();
    box(-3.65f, 0.6f, 0, 0.45f, 1.0f, 0.5f, 0.08f, 0.08f, 0.09f);          // outboard
    personAt(-0.4f, 0.75f, 0.3f, 0.0f, 2, 1.72f);
    personAt(-1.6f, 0.75f, -0.4f, 0.0f, 11, 1.64f);
    glEndList();
}
static void buildDinghy()
{
    HullSpec h = { 3.2f, 1.0f, 0.35f, 0.5f, 0.35f, 0.3f, 0.3f, 0.3f, 1.4f };
    static const float top[3] = { 1.0f, 0.80f, 0.15f }, mid[3] = { 0.15f, 0.40f, 0.75f }, deck[3] = { 0.55f, 0.42f, 0.28f };
    dlDinghy = glGenLists(1);
    glNewList(dlDinghy, GL_COMPILE);
    drawHull(h, top, mid, deck);
    box(-3.35f, 0.45f, 0, 0.4f, 0.9f, 0.45f, 0.08f, 0.08f, 0.09f);          // outboard
    personAt(-2.7f, 0.55f, 0.0f, 0.0f, 6, 1.68f);                         // boatman
    glEndList();
}

// ------------------------------------------------------------------ trees, vehicles, containers, houses
static void buildTrees()
{
    dlPalm = glGenLists(1);
    glNewList(dlPalm, GL_COMPILE);
    glPushMatrix();
    glRotatef(-90, 1, 0, 0);
    glColor3f(0.42f, 0.30f, 0.18f);
    for (int s = 0; s < 5; s++)
    {
        gluCylinder(quad, 0.26f - 0.03f * s, 0.26f - 0.03f * (s + 1), 1.6f, 8, 1);
        glTranslatef(0, 0, 1.6f);
        glRotatef(5, 0, 1, 0);
    }
    glColor3f(0.17f, 0.45f, 0.15f);
    for (int f = 0; f < 9; f++)
    {
        glPushMatrix();
        glRotatef(f * 40.0f, 0, 0, 1);
        glRotatef(-18, 0, 1, 0);
        glNormal3f(0, 0, 1);
        glBegin(GL_QUAD_STRIP);
        for (int k = 0; k <= 6; k++)
        {
            float t = k / 6.0f, x = t * 4.6f, z = -2.0f * t * t;
            float w = 0.7f * sinf(PI * clampf(t * 0.9f + 0.05f, 0, 1));
            glVertex3f(x, w, z);
            glVertex3f(x, -w, z);
        }
        glEnd();
        glPopMatrix();
    }
    glPopMatrix();
    glEndList();

    dlConifer = glGenLists(1);
    glNewList(dlConifer, GL_COMPILE);
    cylY(0, -0.5f, 0, 0.32f, 0.22f, 3.0f, 0.36f, 0.26f, 0.16f, 8);
    for (int k = 0; k < 3; k++)
    {
        glColor3f(0.10f + k * 0.02f, 0.27f + k * 0.03f, 0.13f);
        glPushMatrix();
        glTranslatef(0, 2.0f + k * 2.6f, 0);
        glRotatef(-90, 1, 0, 0);
        glutSolidCone(3.0f - k * 0.7f, 5.0f - k * 0.4f, 10, 2);
        glPopMatrix();
    }
    glEndList();

    dlBroad = glGenLists(1);
    glNewList(dlBroad, GL_COMPILE);
    cylY(0, -0.5f, 0, 0.38f, 0.28f, 4.5f, 0.38f, 0.28f, 0.18f, 8);
    glColor3f(0.20f, 0.42f, 0.16f);
    ellAt(0, 5.6f, 0, 2.9f, 2.4f, 2.9f, 8, 6);
    glColor3f(0.24f, 0.47f, 0.18f);
    ellAt(1.3f, 6.6f, 0.6f, 2.0f, 1.8f, 2.0f, 7, 5);
    glColor3f(0.18f, 0.38f, 0.14f);
    ellAt(-1.0f, 6.9f, -0.8f, 2.1f, 1.8f, 2.0f, 7, 5);
    glEndList();
}
static void carGeom(float r, float g, float b)
{
    box(0, 0.55f, 0, 4.5f, 0.62f, 1.8f, r, g, b);
    box(-0.25f, 1.12f, 0, 2.4f, 0.55f, 1.62f, r * 0.95f, g * 0.95f, b * 0.95f);
    box(0.98f, 1.08f, 0, 0.14f, 0.44f, 1.5f, 0.10f, 0.15f, 0.22f);
    box(-1.48f, 1.08f, 0, 0.14f, 0.44f, 1.5f, 0.10f, 0.15f, 0.22f);
    box(-0.25f, 1.12f, 0.82f, 2.2f, 0.40f, 0.02f, 0.10f, 0.15f, 0.22f);
    box(-0.25f, 1.12f, -0.82f, 2.2f, 0.40f, 0.02f, 0.10f, 0.15f, 0.22f);
    box(2.24f, 0.68f, 0.62f, 0.04f, 0.12f, 0.32f, 1.0f, 0.95f, 0.8f);
    box(2.24f, 0.68f, -0.62f, 0.04f, 0.12f, 0.32f, 1.0f, 0.95f, 0.8f);
    box(-2.24f, 0.72f, 0.62f, 0.04f, 0.12f, 0.32f, 0.8f, 0.1f, 0.1f);
    box(-2.24f, 0.72f, -0.62f, 0.04f, 0.12f, 0.32f, 0.8f, 0.1f, 0.1f);
    wheelZ(1.4f, 0.33f, 0.85f, 0.33f, 0.22f);
    wheelZ(1.4f, 0.33f, -0.85f, 0.33f, 0.22f);
    wheelZ(-1.4f, 0.33f, 0.85f, 0.33f, 0.22f);
    wheelZ(-1.4f, 0.33f, -0.85f, 0.33f, 0.22f);
}
static void truckGeom(float r, float g, float b)
{
    box(4.6f, 1.75f, 0, 2.3f, 2.6f, 2.5f, r, g, b);
    box(5.76f, 2.3f, 0, 0.04f, 0.9f, 2.2f, 0.10f, 0.15f, 0.22f);
    box(-1.1f, 2.35f, 0, 9.4f, 2.7f, 2.5f, 0.92f, 0.92f, 0.93f);
    box(0.4f, 0.75f, 0, 11.2f, 0.35f, 2.0f, 0.18f, 0.18f, 0.2f);
    float wx[4] = { 4.5f, 0.2f, -3.6f, -4.9f };
    for (int k = 0; k < 4; k++)
    {
        wheelZ(wx[k], 0.5f, 1.1f, 0.5f, 0.3f);
        wheelZ(wx[k], 0.5f, -1.1f, 0.5f, 0.3f);
    }
}
static void buildVehicles()
{
    static const float carC[8][3] = { {0.85f, 0.15f, 0.12f}, {0.92f, 0.92f, 0.93f}, {0.10f, 0.10f, 0.12f}, {0.55f, 0.57f, 0.60f},
        {0.15f, 0.30f, 0.62f}, {0.95f, 0.78f, 0.12f}, {0.20f, 0.45f, 0.30f}, {0.60f, 0.10f, 0.15f}
    };
    for (int k = 0; k < 8; k++)
    {
        dlCar[k] = glGenLists(1);
        glNewList(dlCar[k], GL_COMPILE);
        carGeom(carC[k][0], carC[k][1], carC[k][2]);
        glEndList();
    }
    static const float trC[3][3] = { {0.18f, 0.42f, 0.74f}, {0.80f, 0.18f, 0.14f}, {0.90f, 0.90f, 0.92f} };
    for (int k = 0; k < 3; k++)
    {
        dlTruck[k] = glGenLists(1);
        glNewList(dlTruck[k], GL_COMPILE);
        truckGeom(trC[k][0], trC[k][1], trC[k][2]);
        glEndList();
    }
}
// 20 ft ISO container (6.06 x 2.44 x 2.59 m) along x, y = bottom
static void container20(float x, float y, float z, const float* c)
{
    box(x, y + 1.295f, z, 6.06f, 2.59f, 2.44f, c[0], c[1], c[2]);
    for (int k = -4; k <= 4; k++)
    {
        box(x + k * 0.62f, y + 1.295f, z + 1.23f, 0.14f, 2.40f, 0.04f, c[0] * 0.8f, c[1] * 0.8f, c[2] * 0.8f);
        box(x + k * 0.62f, y + 1.295f, z - 1.23f, 0.14f, 2.40f, 0.04f, c[0] * 0.8f, c[1] * 0.8f, c[2] * 0.8f);
    }
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sz = -1; sz <= 1; sz += 2)
            box(x + sx * 2.98f, y + 1.295f, z + sz * 1.16f, 0.14f, 2.62f, 0.14f, 0.22f, 0.22f, 0.25f);
}
static const float wallC[6][3] = { {0.93f, 0.90f, 0.82f}, {0.88f, 0.78f, 0.62f}, {0.80f, 0.86f, 0.90f}, {0.95f, 0.95f, 0.95f}, {0.86f, 0.70f, 0.62f}, {0.75f, 0.82f, 0.72f} };
static const float roofC[4][3] = { {0.62f, 0.25f, 0.18f}, {0.30f, 0.31f, 0.34f}, {0.48f, 0.22f, 0.16f}, {0.22f, 0.26f, 0.30f} };
static void houseGeom(float w, float d, float hgt, int seed)
{
    const float* wc = wallC[(int)(hash2(seed, 3) * 6) % 6];
    const float* rc = roofC[(int)(hash2(seed, 4) * 4) % 4];
    box(0, hgt * 0.5f - 1.0f, 0, w, hgt + 2.0f, d, wc[0], wc[1], wc[2]);
    prismRoof(0, hgt + 1.1f, 0, w + 0.8f, 2.2f, d + 0.8f, false, rc[0], rc[1], rc[2]);
    glass();
    int floors = (int)(hgt / 3.0f);
    for (int f = 0; f < floors; f++)
    {
        float y0 = 0.9f + f * 3.0f;
        int n = std::max(2, (int)(w / 2.6f));
        winZ(-w * 0.5f + 0.4f, w * 0.5f - 0.4f, y0, y0 + 1.3f, d * 0.5f + 0.02f, 1, n);
        winZ(-w * 0.5f + 0.4f, w * 0.5f - 0.4f, y0, y0 + 1.3f, -d * 0.5f - 0.02f, -1, n);
    }
}
static void houseLights(float w, float d, float hgt, int seed)
{
    int floors = (int)(hgt / 3.0f);
    int n = std::max(2, (int)(w / 2.6f));
    float st = (w - 0.8f) / n;
    glBegin(GL_QUADS);
    for (int f = 0; f < floors; f++)
        for (int k = 0; k < n; k++)
            for (int side = -1; side <= 1; side += 2)
            {
                if (hash2(seed * 13 + f * 5 + k, side + 7) > 0.45f) continue;
                float y0 = 0.9f + f * 3.0f, a = -w * 0.5f + 0.4f + k * st + st * 0.1f, b = a + st * 0.8f, z = side * (d * 0.5f + 0.05f);
                glVertex3f(a, y0, z);
                glVertex3f(b, y0, z);
                glVertex3f(b, y0 + 1.3f, z);
                glVertex3f(a, y0 + 1.3f, z);
            }
    glEnd();
}

// ------------------------------------------------------------------ islands
static void islandColor(int i, float h, float x, float z, float slope)
{
    float peak = isl[i].hgt, n = vnoise(x * 0.08f, z * 0.08f) * 0.10f - 0.05f;
    float sand[3] = { 0.86f, 0.79f, 0.58f }, grass[3] = { 0.22f + n, 0.45f + n, 0.17f }, forest[3] = { 0.13f + n, 0.30f + n, 0.12f };
    float rock[3] = { 0.47f + n, 0.45f + n, 0.42f + n }, bed[3] = { 0.55f, 0.50f, 0.38f };
    float t1 = smooth(1.4f, 3.2f, h), tf = smooth(0.45f, 0.65f, fbm(x * 0.02f, z * 0.02f, 2)) * smooth(4.0f, 10.0f, h);
    float tr = fmaxf(smooth(0.55f, 0.85f, slope), smooth(peak * 0.75f, peak * 0.95f, h));
    float c[3];
    for (int k = 0; k < 3; k++)
    {
        c[k] = mixf(sand[k], mixf(grass[k], forest[k], tf), t1);
        c[k] = mixf(c[k], rock[k], tr);
        if (h < 0.3f) c[k] = mixf(c[k], bed[k], smooth(0.3f, -2.0f, h)) * mixf(1.0f, 0.6f, smooth(0.0f, -6.0f, h));
    }
    glColor3f(c[0], c[1], c[2]);
}
static void buildIslands()
{
    for (int i = 0; i < NUM_ISL; i++)
    {
        float R = isl[i].r, ext = R * 1.45f, st = R / 28.0f, e = st * 0.5f;
        dlIsl[i] = glGenLists(1);
        glNewList(dlIsl[i], GL_COMPILE);
        for (float z = -ext; z < ext; z += st)
        {
            glBegin(GL_QUAD_STRIP);
            for (float x = -ext; x <= ext + 0.01f; x += st)
            {
                for (int s = 0; s < 2; s++)
                {
                    float zz = z + (s ? st : 0.0f);
                    float h = islandH(i, x, zz);
                    float nx = -(islandH(i, x + e, zz) - islandH(i, x - e, zz)) / (2 * e);
                    float nz = -(islandH(i, x, zz + e) - islandH(i, x, zz - e)) / (2 * e);
                    V3 n = norm(mk(nx, 1, nz));
                    glNormal3f(n.x, n.y, n.z);
                    islandColor(i, h, x + isl[i].x, zz + isl[i].z, 1.0f - n.y);
                    glVertex3f(x, h, zz);
                }
            }
            glEnd();
        }
        glEndList();

        int cnt = 0, maxT = (int)(R * 0.9f);
        for (int a = 0; a < 3000 && cnt < maxT; a++)
        {
            float lx = (hash2(a, i * 31 + 7) * 2 - 1) * R, lz = (hash2(a * 3 + 1, i * 17 + 3) * 2 - 1) * R;
            float h = islandH(i, lx, lz);
            if (h < 1.6f || h > isl[i].hgt * 0.85f) continue;
            float sl = fabsf(islandH(i, lx + 2, lz) - h) + fabsf(islandH(i, lx, lz + 2) - h);
            if (sl > 1.6f) continue;
            int type = h < 4.5f ? 0 : (h > isl[i].hgt * 0.5f ? 1 : 2);
            Tree t = { isl[i].x + lx, h - 0.3f, isl[i].z + lz, hash2(a, 99) * 360.0f, 0.8f + hash2(a, 5) * 0.5f, type };
            trees.push_back(t);
            cnt++;
        }
    }
}

// ------------------------------------------------------------------ harbours (built in harbour-local coords)
static void portColor(int i, float lx, float lz, float h, float slope)
{
    float n = vnoise(lx * 0.05f + i * 9.0f, lz * 0.05f) * 0.12f - 0.06f;
    float az = fabsf(lz);
    float pm = (1.0f - smooth(170.0f, 250.0f, az)) * (1.0f - smooth(140.0f, 260.0f, lx));
    float sand[3] = { 0.82f, 0.75f, 0.56f }, grass[3] = { 0.24f + n, 0.43f + n, 0.17f }, forest[3] = { 0.12f + n * 0.5f, 0.27f + n, 0.12f };
    float rock[3] = { 0.46f + n, 0.44f + n, 0.41f + n }, pave[3] = { 0.40f + n * 0.3f, 0.41f + n * 0.3f, 0.43f + n * 0.3f }, bed[3] = { 0.42f, 0.40f, 0.32f };
    float c[3];
    float tf = smooth(0.42f, 0.62f, fbm(lx * 0.008f + i, lz * 0.008f, 3)) * smooth(10.0f, 25.0f, h);
    float tr = fmaxf(smooth(0.45f, 0.75f, slope), smooth(70.0f, 95.0f, h));
    for (int k = 0; k < 3; k++)
    {
        float nat = mixf(sand[k], mixf(grass[k], forest[k], tf), smooth(1.4f, 3.4f, h));
        nat = mixf(nat, rock[k], tr);
        if (pm > 0.0f && lx < 0.0f && h > -6.0f) nat = mixf(nat, rock[k] * 0.9f, pm);
        if (lx >= 0.0f) nat = mixf(nat, pave[k], smooth(0.4f, 0.8f, pm));
        if (h < -0.4f) nat = mixf(nat, bed[k], 0.7f) * mixf(1.0f, 0.55f, smooth(-0.4f, -8.0f, h));
        c[k] = nat;
    }
    glColor3f(c[0], c[1], c[2]);
}
static float portHDetail(int i, float lx, float lz)
{
    bool edge = (fabsf(lz) > 399.0f) || (lx > 459.0f);
    if (!edge) return portTerrainH(i, lx, lz);
    // follow the coarse mesh exactly along the seam -> no T-junction cracks
    float gx = (lx + 60.0f) / 40.0f, gz = (lz + 6200.0f) / 40.0f;
    float x0 = -60.0f + floorf(gx + 1e-4f) * 40.0f, z0 = -6200.0f + floorf(gz + 1e-4f) * 40.0f;
    float fx = clampf((lx - x0) / 40.0f, 0, 1), fz = clampf((lz - z0) / 40.0f, 0, 1);
    float h00 = portTerrainH(i, x0, z0), h10 = portTerrainH(i, x0 + 40, z0), h01 = portTerrainH(i, x0, z0 + 40), h11 = portTerrainH(i, x0 + 40, z0 + 40);
    return mixf(mixf(h00, h10, fx), mixf(h01, h11, fx), fz);
}
static void terrainVertex(int i, float lx, float lz, float st, bool detail)
{
    float e = st * 0.5f;
    float h = detail ? portHDetail(i, lx, lz) : portTerrainH(i, lx, lz);
    float nx = -(portTerrainH(i, lx + e, lz) - portTerrainH(i, lx - e, lz)) / (2 * e);
    float nz = -(portTerrainH(i, lx, lz + e) - portTerrainH(i, lx, lz - e)) / (2 * e);
    V3 n = norm(mk(nx, 1, nz));
    glNormal3f(n.x, n.y, n.z);
    portColor(i, lx, lz, h, 1.0f - n.y);
    glVertex3f(lx, h, lz);
}
static void buildPortTerrain(int i)
{
    const float sd = 5.0f;                        // detail patch around the harbour
    for (float lz = -400.0f; lz < 399.9f; lz += sd)
    {
        glBegin(GL_QUAD_STRIP);
        for (float lx = -60.0f; lx <= 460.01f; lx += sd)
        {
            terrainVertex(i, lx, lz, sd, true);
            terrainVertex(i, lx, lz + sd, sd, true);
        }
        glEnd();
    }
    const float sc = 40.0f;                       // coarse coastline along the whole strait
    for (float lz = -6200.0f; lz < 6199.9f; lz += sc)
    {
        float xs = (lz >= -400.0f && lz < 400.0f) ? 460.0f : -60.0f;
        glBegin(GL_QUAD_STRIP);
        for (float lx = xs; lx <= 1660.01f; lx += sc)
        {
            terrainVertex(i, lx, lz, sc, false);
            terrainVertex(i, lx, lz + sc, sc, false);
        }
        glEnd();
    }
}
static void addLamp(int i, float lx, float y, float lz, int kind)
{
    Lamp L = { portWX(i, lx), y, ports[i].bz + lz, kind };
    lamps.push_back(L);
}
static void buildPort(int i)
{
    int s = ports[i].side;
    const float CON[3] = { 0.62f, 0.62f, 0.60f };
    dlPort[i] = glGenLists(1);
    glNewList(dlPort[i], GL_COMPILE);
    buildPortTerrain(i);

    // 1. quay wall, coping, fenders, bollards
    box(-1.0f, (BW_BOT + 2.6f) * 0.5f, 0, 8.0f, 2.6f - BW_BOT, 2 * (BW_Z - 3.0f), CON[0], CON[1], CON[2]);
    box(-4.5f, 2.63f, 0, 0.5f, 0.05f, 2 * (BW_Z - 3.0f), 0.95f, 0.80f, 0.10f);
    for (float z = -64.0f; z <= 64.0f; z += 8.0f) box(-5.25f, 0.9f, z, 0.5f, 2.8f, 1.3f, 0.07f, 0.07f, 0.08f);
    for (float z = -60.0f; z <= 60.0f; z += 12.0f)
    {
        cylY(-3.3f, 2.6f, z, 0.32f, 0.26f, 0.65f, 0.12f, 0.12f, 0.13f);
        capY(-3.3f, 3.25f, z, 0.36f, 0.12f, 0.12f, 0.13f);
    }
    // 2. rubble-mound breakwaters with armour stones, crest walkway, wave wall, head lights
    for (int sg = -1; sg <= 1; sg += 2)
    {
        float zc = sg * BW_Z;
        trapBreakwater(-BW_LEN * 0.5f, (BW_TOP + BW_BOT) * 0.5f, zc, BW_LEN, BW_TOP - BW_BOT, BW_BASE, BW_CREST, 0.47f, 0.46f, 0.44f);
        box(-BW_LEN * 0.5f, BW_TOP + 0.15f, zc, BW_LEN, 0.3f, BW_CREST + 0.2f, 0.66f, 0.66f, 0.65f);
        box(-BW_LEN * 0.5f, BW_TOP + 1.1f, zc + sg * 2.3f, BW_LEN, 1.8f, 0.6f, 0.66f, 0.66f, 0.65f);
        for (int k = 0; k < 170; k++)
        {
            float lx = -BW_LEN + hash2(k, i * 7 + sg + 50) * BW_LEN;
            float y = -1.5f + hash2(k, i * 7 + sg + 60) * 5.0f;
            float hw = 0.5f * (BW_CREST + (BW_BASE - BW_CREST) * (BW_TOP - y) / (BW_TOP - BW_BOT));
            float out = hash2(k, i * 7 + sg + 70) < 0.7f ? 1.0f : -1.0f;
            float g = 0.38f + hash2(k, 80 + i) * 0.18f;
            glColor3f(g, g * 0.98f, g * 0.94f);
            float rs = 1.0f + hash2(k, 90 + sg) * 1.2f;
            ellAt(lx, y, zc + sg * out * hw * 0.92f, rs * 1.2f, rs * 0.8f, rs, 6, 4);
        }
        bool red = (sg == -s);                       // IALA-A: red to port when entering
        float hx = -BW_LEN + 4.0f;
        cylY(hx, BW_TOP + 0.3f, zc, 1.3f, 1.0f, 7.0f, red ? 0.85f : 0.15f, red ? 0.15f : 0.60f, red ? 0.13f : 0.25f);
        cylY(hx, BW_TOP + 3.3f, zc, 1.16f, 1.13f, 1.0f, 0.95f, 0.95f, 0.95f);
        cylY(hx, BW_TOP + 7.3f, zc, 0.6f, 0.6f, 1.0f, 0.2f, 0.2f, 0.22f);
        capY(hx, BW_TOP + 8.3f, zc, 0.7f, 0.15f, 0.15f, 0.16f);
    }
    // 3. apron markings & queue barriers
    glDisable(GL_LIGHTING);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1.0f, -3.0f);
    glColor3f(0.90f, 0.90f, 0.88f);
    glBegin(GL_QUADS);
    for (int k = 0; k <= 6; k++)
    {
        float z = 12.0f + k * 4.0f;
        glVertex3f(30.0f, 2.53f, z - 0.08f);
        glVertex3f(85.0f, 2.53f, z - 0.08f);
        glVertex3f(85.0f, 2.53f, z + 0.08f);
        glVertex3f(30.0f, 2.53f, z + 0.08f);
    }
    glColor3f(0.95f, 0.80f, 0.12f);
    for (int k = 0; k < 2; k++)
    {
        float z = k ? 15.0f : -15.0f;
        glVertex3f(1.0f, 2.53f, z - 0.1f);
        glVertex3f(24.0f, 2.53f, z - 0.1f);
        glVertex3f(24.0f, 2.53f, z + 0.1f);
        glVertex3f(1.0f, 2.53f, z + 0.1f);
    }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
    glEnable(GL_LIGHTING);

    // 4. passenger terminal (two storeys, glass facade facing the sea)
    box(36.0f, 8.0f, -44.0f, 22.0f, 11.0f, 52.0f, 0.86f, 0.87f, 0.89f);
    glColor3f(0.12f, 0.26f, 0.34f);
    winX(24.98f, -69.0f, -19.0f, 3.2f, 7.6f, -1, 12);
    winX(24.98f, -69.0f, -19.0f, 8.4f, 12.8f, -1, 12);
    winZ(26.0f, 46.0f, 3.2f, 7.6f, -17.98f, 1, 6);
    winZ(26.0f, 46.0f, 8.4f, 12.8f, -17.98f, 1, 6);
    box(34.5f, 13.8f, -44.0f, 26.0f, 0.6f, 56.0f, 0.22f, 0.32f, 0.46f);
    box(24.6f, 15.3f, -44.0f, 0.4f, 2.4f, 20.0f, 0.10f, 0.22f, 0.48f);
    for (int k = 0; k <= 8; k++) box(24.6f, 8.0f, -69.0f + k * 6.25f, 0.4f, 11.0f, 0.4f, 0.75f, 0.76f, 0.78f);
    box(21.0f, 6.2f, -30.0f, 7.0f, 0.3f, 10.0f, 0.22f, 0.32f, 0.46f);
    // 5. covered boarding canopy over the queue
    box(11.5f, 6.4f, 0, 19.0f, 0.25f, 30.0f, 0.24f, 0.34f, 0.48f);
    for (int a = 0; a < 3; a++)
        for (int b = -1; b <= 1; b += 2) cylY(3.0f + a * 8.5f, 2.5f, b * 14.5f, 0.14f, 0.14f, 3.9f, 0.78f, 0.80f, 0.82f);
    // 6. marshalling lanes with waiting vehicles
    for (int lane = 0; lane < 6; lane++)
        for (int slot = 0; slot < 8; slot++)
        {
            if (hash2(lane * 8 + slot, 31 + i) < 0.3f) continue;
            float x = 34.0f + slot * 6.2f, z = 14.0f + lane * 4.0f;
            glPushMatrix();
            glTranslatef(x, 2.5f, z);
            glRotatef(180, 0, 1, 0);
            glCallList(dlCar[(int)(hash2(lane, slot + i * 9) * 8) % 8]);
            glPopMatrix();
        }
    for (int k = 0; k < 3; k++)
    {
        glPushMatrix();
        glTranslatef(40.0f + k * 14.0f, 2.5f, 42.0f + (k % 2) * 5.0f);
        glRotatef(180, 0, 1, 0);
        glCallList(dlTruck[(k + i) % 3]);
        glPopMatrix();
    }
    // 7. warehouse (pitched roof, roller doors)
    box(110.0f, 7.5f, 46.0f, 30.0f, 10.0f, 52.0f, 0.72f, 0.74f, 0.77f);
    prismRoof(110.0f, 13.75f, 46.0f, 31.0f, 2.5f, 53.0f, true, i ? 0.30f : 0.46f, i ? 0.32f : 0.16f, i ? 0.35f : 0.14f);
    for (int k = 0; k < 4; k++) box(94.95f, 5.0f, 28.0f + k * 12.0f, 0.1f, 5.0f, 6.0f, 0.32f, 0.36f, 0.42f);
    // 8. container yard + rubber-tyred gantry
    for (int c = 0; c < 6; c++)
        for (int r = 0; r < 14; r++)
        {
            int tiers = (int)(hash2(c * 17 + r, 77 + i) * 3.6f);
            for (int t = 0; t < tiers; t++)
                container20(96.0f + c * 7.0f, 2.5f + t * 2.62f, -150.0f + r * 2.8f, boxPal[(int)(hash2(c * 31 + t, r + i * 5) * 8) % 8]);
        }
    for (int a = -1; a <= 1; a += 2)
        for (int b = -1; b <= 1; b += 2) box(113.0f + a * 4.5f, 11.0f, -133.0f + b * 13.5f, 0.6f, 17.0f, 0.6f, 0.95f, 0.75f, 0.10f);
    for (int b = -1; b <= 1; b += 2) box(113.0f, 19.8f, -133.0f + b * 13.5f, 10.0f, 1.0f, 0.8f, 0.95f, 0.75f, 0.10f);
    box(113.0f, 20.6f, -133.0f, 1.2f, 0.8f, 28.0f, 0.95f, 0.75f, 0.10f);
    box(113.0f, 18.5f, -128.0f, 2.2f, 1.6f, 2.2f, 0.25f, 0.30f, 0.36f);
    // 9. high-mast floodlights and quay street lamps
    float hm[4][2] = { { 15.0f, -22.0f }, { 15.0f, 40.0f }, { 70.0f, 4.0f }, { 75.0f, -90.0f } };
    for (int k = 0; k < 4; k++)
    {
        cylY(hm[k][0], 2.5f, hm[k][1], 0.40f, 0.22f, 21.0f, 0.55f, 0.56f, 0.58f);
        box(hm[k][0], 23.6f, hm[k][1], 2.4f, 0.4f, 2.4f, 0.30f, 0.30f, 0.32f);
        addLamp(i, hm[k][0], 23.2f, hm[k][1], 1);
    }
    for (float z = -60.0f; z <= 60.01f; z += 20.0f)
    {
        cylY(1.2f, 2.5f, z, 0.12f, 0.09f, 8.0f, 0.30f, 0.31f, 0.34f);
        box(0.4f, 10.45f, z, 1.6f, 0.12f, 0.12f, 0.30f, 0.31f, 0.34f);
        box(-0.3f, 10.3f, z, 0.6f, 0.2f, 0.35f, 0.85f, 0.85f, 0.78f);
        addLamp(i, -0.3f, 10.1f, z, 0);
    }
    // 10. landmark: West = striped lighthouse on a rock, East = VTS control tower
    if (s < 0)
    {
        float lx = 30.0f, lz = 205.0f, g0 = portTerrainH(i, lx, lz);
        float base = fmaxf(g0, 4.0f);
        cylY(lx, -10.0f, lz, 16.0f, 10.0f, base + 10.0f, 0.45f, 0.44f, 0.42f, 14);
        capY(lx, base, lz, 10.0f, 0.50f, 0.49f, 0.46f, 14);
        for (int k = 0; k < 6; k++)
        {
            float r0 = 3.0f - k * 0.15f, r1 = 3.0f - (k + 1) * 0.15f;
            bool rd = (k % 2 == 0);
            cylY(lx, base + k * 4.0f, lz, r0, r1, 4.0f, rd ? 0.86f : 0.96f, rd ? 0.16f : 0.96f, rd ? 0.14f : 0.96f, 20);
        }
        float top = base + 24.0f;
        lhPos = mk(portWX(i, lx), top + 1.7f, ports[i].bz + lz);
        cylY(lx, top, lz, 3.0f, 3.0f, 0.4f, 0.22f, 0.24f, 0.26f, 20);
        capY(lx, top + 0.4f, lz, 3.0f, 0.26f, 0.28f, 0.30f, 20);
        glDisable(GL_LIGHTING);
        glColor3f(0.92f, 0.92f, 0.94f);
        glBegin(GL_LINE_LOOP);
        for (int p = 0; p < 24; p++)
        {
            float a = p * TWO_PI / 24;
            glVertex3f(lx + cosf(a) * 2.9f, top + 1.4f, lz + sinf(a) * 2.9f);
        }
        glEnd();
        glEnable(GL_LIGHTING);
        cylY(lx, top + 0.4f, lz, 1.7f, 1.7f, 2.6f, 0.15f, 0.22f, 0.28f, 16);
        glColor3f(0.82f, 0.16f, 0.14f);
        glPushMatrix();
        glTranslatef(lx, top + 3.0f, lz);
        glRotatef(-90, 1, 0, 0);
        glutSolidCone(2.1, 1.8, 16, 2);
        glPopMatrix();
    }
    else
    {
        float cx = 60.0f, cz = -105.0f;
        box(cx, 14.5f, cz, 5.0f, 24.0f, 5.0f, 0.84f, 0.85f, 0.88f);
        box(cx, 28.5f, cz, 9.0f, 4.0f, 9.0f, 0.14f, 0.24f, 0.36f);
        box(cx, 30.7f, cz, 10.0f, 0.4f, 10.0f, 0.22f, 0.26f, 0.32f);
        cylY(cx, 30.9f, cz, 0.18f, 0.12f, 3.2f, 0.75f, 0.75f, 0.78f);
        // mobile harbour crane on the quay
        cylY(6.0f, 2.5f, -50.0f, 2.2f, 1.6f, 4.0f, 0.95f, 0.75f, 0.10f);
        box(6.0f, 9.0f, -50.0f, 3.0f, 9.0f, 3.0f, 0.95f, 0.75f, 0.10f);
        box(8.0f, 14.0f, -50.0f, 4.0f, 3.0f, 4.0f, 0.95f, 0.75f, 0.10f);
        glPushMatrix();
        glTranslatef(6.0f, 15.0f, -50.0f);
        glRotatef(-28.0f, 0, 0, 1);
        box(-17.0f, 0, 0, 34.0f, 1.0f, 1.2f, 0.95f, 0.75f, 0.10f);
        glPopMatrix();
    }
    // 11. town on the hillside
    int placed = 0;
    for (int a = 0; a < 1400 && placed < 150; a++)
    {
        float lx = 150.0f + hash2(a, 200 + i) * 340.0f, lz = (hash2(a, 300 + i) * 2.0f - 1.0f) * 390.0f;
        if (lx < 160.0f && fabsf(lz) < 160.0f) continue;
        float h = portTerrainH(i, lx, lz);
        if (h < 3.0f) continue;
        float sl = fabsf(portTerrainH(i, lx + 8, lz) - h) + fabsf(portTerrainH(i, lx, lz + 8) - h);
        if (sl > 3.2f) continue;
        float w = 7.0f + hash2(a, 7) * 7.0f, d = 6.0f + hash2(a, 8) * 4.0f, hg = 3.0f * (1 + (int)(hash2(a, 9) * 2.6f));
        glPushMatrix();
        glTranslatef(lx, h, lz);
        glRotatef((hash2(a, 10) < 0.5f ? 0.0f : 90.0f) + (hash2(a, 11) - 0.5f) * 20.0f, 0, 1, 0);
        houseGeom(w, d, hg, a);
        glPopMatrix();
        placed++;
    }
    glEndList();

    // night window lights for the town (colour set by caller)
    dlTownLights[i] = glGenLists(1);
    glNewList(dlTownLights[i], GL_COMPILE);
    placed = 0;
    for (int a = 0; a < 1400 && placed < 150; a++)
    {
        float lx = 150.0f + hash2(a, 200 + i) * 340.0f, lz = (hash2(a, 300 + i) * 2.0f - 1.0f) * 390.0f;
        if (lx < 160.0f && fabsf(lz) < 160.0f) continue;
        float h = portTerrainH(i, lx, lz);
        if (h < 3.0f) continue;
        float sl = fabsf(portTerrainH(i, lx + 8, lz) - h) + fabsf(portTerrainH(i, lx, lz + 8) - h);
        if (sl > 3.2f) continue;
        float w = 7.0f + hash2(a, 7) * 7.0f, d = 6.0f + hash2(a, 8) * 4.0f, hg = 3.0f * (1 + (int)(hash2(a, 9) * 2.6f));
        glPushMatrix();
        glTranslatef(lx, h, lz);
        glRotatef((hash2(a, 10) < 0.5f ? 0.0f : 90.0f) + (hash2(a, 11) - 0.5f) * 20.0f, 0, 1, 0);
        houseLights(w, d, hg, a);
        glPopMatrix();
        placed++;
    }
    winX(24.9f, -69.0f, -19.0f, 3.2f, 7.6f, -1, 12);
    winX(24.9f, -69.0f, -19.0f, 8.4f, 12.8f, -1, 12);
    glEndList();

    // trees on the hills behind the town
    for (int a = 0; a < 1700; a++)
    {
        float lx = 120.0f + hash2(a, 500 + i) * 900.0f, lz = (hash2(a, 600 + i) * 2.0f - 1.0f) * 1500.0f;
        if (lx < 500.0f && fabsf(lz) < 400.0f && hash2(a, 3) < 0.75f) continue;
        float h = portTerrainH(i, lx, lz);
        if (h < 4.0f) continue;
        float sl = fabsf(portTerrainH(i, lx + 4, lz) - h) + fabsf(portTerrainH(i, lx, lz + 4) - h);
        if (sl > 2.6f) continue;
        if (fbm(lx * 0.008f + i, lz * 0.008f, 3) < 0.45f && hash2(a, 4) < 0.7f) continue;
        Tree t = { portWX(i, lx), h - 0.3f, ports[i].bz + lz, hash2(a, 81) * 360.0f, 0.8f + hash2(a, 17) * 0.6f, h > 30.0f ? 1 : 2 };
        trees.push_back(t);
    }
}

// ------------------------------------------------------------------ buoys & radar echo map
static void buildBuoys()
{
    buoys.clear();
    for (int i = 0; i < 2; i++)
    {
        int s = ports[i].side;
        float xs[2] = { -270.0f, -420.0f };
        for (int k = 0; k < 2; k++)
        {
            Buoy r = { portWX(i, xs[k]), ports[i].bz - s * 55.0f, 0 };
            Buoy g = { portWX(i, xs[k]), ports[i].bz + s * 55.0f, 1 };
            buoys.push_back(r);
            buoys.push_back(g);
        }
    }
    float yz[4] = { -1200.0f, -420.0f, 420.0f, 1200.0f };
    for (int k = 0; k < 4; k++)
    {
        Buoy y = { -10.0f, yz[k], 2 };
        buoys.push_back(y);
    }
}
static void buildRadarMap()
{
    radarLand.clear();
    for (int i = 0; i < 2; i++)
    {
        for (float lz = -5800.0f; lz <= 5800.0f; lz += 22.0f)
            for (float lx = -110.0f; lx <= 260.0f; lx += 22.0f)
                if (portTerrainH(i, lx, lz) > 0.5f)
                {
                    radarLand.push_back(portWX(i, lx));
                    radarLand.push_back(ports[i].bz + lz);
                }
        for (int sg = -1; sg <= 1; sg += 2)
            for (float lx = -BW_LEN; lx <= 0.0f; lx += 8.0f)
            {
                radarLand.push_back(portWX(i, lx));
                radarLand.push_back(ports[i].bz + sg * BW_Z);
            }
    }
    for (int i = 0; i < NUM_ISL; i++)
    {
        float ext = isl[i].r * 1.3f;
        for (float z = -ext; z <= ext; z += 14.0f)
            for (float x = -ext; x <= ext; x += 14.0f)
                if (islandH(i, x, z) > 0.5f)
                {
                    radarLand.push_back(isl[i].x + x);
                    radarLand.push_back(isl[i].z + z);
                }
    }
}

// Bangla text bitmaps (512 x 128, 16 grey levels, run-length coded, base64)
// rendered from FreeSans (GNU FreeFont) with complex-script shaping
static const char* BN_NAME[] = {
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f38egYWJjI7f",
    "jo2MioiFgn9/f2uDiY3//46Lh4N/f39mg4r//++MhoF/f39hgYj///+vjoiCf39/XoOM////74mDf39/W4b/////r4mCf39/WIj/",
    "////z46IgX9/f1WJ//////+NhH9/f1OJ//+PjoyN///viYF/f39Qh//vioaDgQCBgoSHi47//6+Mgn9/f06E/9+JggmBhYqO//+P",
    "joV/f39MgY3/v4yDDoKHjf//j4h/f39Lif+/ioERgYaN//+KgX9/f0iC/7+JFYGHjv/vjIJ/f39Hif+viRiCiv/vjoR/f39FgY7/",
    "n4sbhY3/74Z/f39Ehv+fjYEcgYn/74h/f39Div+fhB+Gjv/fiX9/f0GBjf+PiSGCjP/fgVmL7YyBf2qH/YU6h/2FIoP/j46BIoGJ",
    "/7+OgVmN746Bf2qI/4Y6if+GIoT/j46DJIf/v4JZje+NgX9qiP+GOoj/hiKD/5+MJYX/n4uBWY3vjYF/aoj/hjqI/4YihP+vhyWE",
    "ju+MgVqN742Bf2qI/4Y6iP+GIoP/v4Mlg43PjYJbje+NgX9qiP+GOoj/hiOI/6+MJoKNr46DXI3vjYF/aoj/hjqI/4Ykiv+vhyeE",
    "g4SBXY3vjX9riP+GOoj/hSC2iP+/h/b29vbmtfb29vb29vb29vb2hoWCAo3vjvb29vb29vb29vb29vb29uaBMoKFiJmKh/b29vb2",
    "1oWDAYj/ivb29vb29uaFgwGI/4nmhRj////////////////////////vjomCAI3/////////////////////74MvgoeLjv//////",
    "/9+Mhoj//////////5+Mhon//40Y/////////////////////////4+OhYz/////////////////////74Mtg4mO/////////6+O",
    "//////////+/jv//jBj/////////////////////////r47/////////////////////74MrgYn///////////////////////+/",
    "jBj///////////////////////////////////////////////+vgyqFjf///////////////////////8+MGP//////////////",
    "/////////////////////////////////6+DKIGJ////////////////////////74wY////////////////////////////////",
    "////////////////r4Mngoz/////////////////////////jBj///////////////////////////////////////////////+v",
    "gyaDjv////////////////////////+PjBj///////////////////////////////////////////////+vgyWEjv//////////",
    "//////////////+fjRj2h/+O9o7//4+OiIX29qaJ/4r2lYaKjq+O9vb1tfbmi/+Z//+O9vaGjf//j46K9vb21or/ifb29vaWif+L",
    "1oEkhI7//46Jpo3/h/b29taHi//vivaGh4z//4+IhfaGh/+MloeL/++J5oUggY7vjQeN//+fjYQShP+HB4SIjI7Pgg6Eh4mKu4qI",
    "hYEOh/+EAIOM/9+ND4j//4yGgR6G/4UhhP+HKoOO/++OiIIDjP+BH4SN/8+GCoaN/++MgwiC/4oDhI3/z4Uogo7vjQaBjf//v4cR",
    "hf+HBoH/j4YLgYeO/7+MhQyI/4UBgYv/z42BDYj/74yFHoKFio7/hh6BhYmN/4gpgo3/74mCBYz/gyCCjP+/hguBif//hgeD/4oE",
    "goz/v4Yogo7vjQaBjv//z4YQhf+HBoGO/4oKgoz//4uDCoj/hQKBjP+/jYEMhv/fjocdgYWKjv+vhhuBhYqO/6+IKYz/34uDB4z/",
    "giGBjP+vhg2Ejf/vhgaD/4oFgYz/r4Yogo7vjQeEiIuO//+vhA+F/4cGgY7/jQmBjf//r4YJiP+FA4KO/6+NgQuCjv/Pi4MchImO",
    "/9+GGYOIjf/fiCiJ/9+HCYz/giKCjf+fhg6Bif/vhgWD/4oGgo7/n4Yogo7vjQqBhIiM//+NgQ6F/4cGgY7/j4MIi///z4gIiP+F",
    "BIX/r42BC4z/z4gbgYaM//+PhhaBhYv//4+IJ4X/z4yDCoz/giOE/5+GEIWO/9+EBIP/igeE/5+GKIKO740Og4eM/9+IDoX/hweL",
    "/4+HB4b//++IB4j/hQWK/5+NgQqH/8+GGoKIjv//r4YUgYeN//+viCaCjv+/ioELjP+CE4GDhbaBCIn/j4YRgov/z42BA4P/igiK",
    "/4+GKIKO740RhYv/v46CDYX/hweI/4+LBoGN////hwaI/4UFgY7/j42BCYKO/7+FGYOJjv//z4YSgoiO///PiCaK/7+JDYz/gg+C",
    "homMjt+NhAeC/4+GE4j/z4kDg/+KCIP/j4Yogo7vjROFjf+viAKBwoEDhf+HB4T/j46CBYX///+fhAWI/4UGh/+PjYEJif+/hRiC",
    "if///4YQgoiO///viCWF/7+IDoz/ggyCh4z/z4cHjP+GFIb/v4sDg/+KCYz/hiiCju+NFIGK/5+OgoaLjs+NiYIBhf+HB4GO/4+G",
    "BYr///+fjYEEiP+FB43/jYEIg/+/hheBiI7///+Phg6Bh47///+PiCSBjf+viQ+M/4IKhIqO//+KggWI/4YTg4z/v4sDg/+KCYn/",
    "hiiCju+NFov/n47/n46HAIX/hwiL/4+LBIGO/5+LhYaL/8+JBIj/hQeG/42BCIr/r4gXh47///+vhg2Fjf///6+IJIf/r4oQjP+C",
    "CISL//+/iQWI/4YSho7/z4sDg/+KCYj/hiiCju+NFoGO///fiYX/hwiH/5+CA4T/n4kDhY3/v4MDiP+FB4GO742BB4L/r4sWhIz/",
    "/7+O/4YLg4v//7+O/4gjgY7/n4yBEIz/ggaCiv//34kFiP+GEYj/346EA4P/igmI/4Yogo7vjReG///vjf+HCIL/n4gDhv+PjAWC",
    "jP+viwOI/4UIje+NgQeI/5+OghSBif//v4uEh/+GCYGI//+/i5X/iCOH/5+OghGM/4IFho7//++JBYj/hg+Bi//fjIIEg/+KCYj/",
    "hiiCju+NGI3////vhwmM/4+NgQKF/4+DBoGM/6+DAoj/hQiN742BBoGO/5+GFIWN//+fjomDAYf/hgiEjP//r4qEAYT/iCON/5+G",
    "Eoz/ggOBiv///4+IBYj/hg6Djf/fioEFg/+KCYj/hiiCju+NGIf////vhwmH/5+GAob/iwiCjv+fiAKI/4UIje+NgQaF/5+ME4GK",
    "//+fjoiCA4f/hgeI//+fjomDA4X/iCKF/5+LE4z/ggKDjf///5+DBYj/hg2Ejv/fhweD/4oJiP+GKIKO740Ygv///++HCYL/n40C",
    "g4uN34YJhP+fjAKI/4UIje+NgQaK/5+EEoSN//+PjoeBBYf/hgWDjP//j46IggWF/4giiv+fghOM/4IBhY7///+fiQaI/4YMhv/f",
    "joUIg/+KCYj/hiiCju+NGYz////fhwqL/5+GA4GDhbmCCon/j46BAYj/hQiN742BBYGO/4+LEoj//4+OiIEHh/+GBIaO//+OiYIH",
    "hf+IIYGO/4+JFIz/gwCH////v4MGiP+GC4j/342DCYP/igmI/4Yogo7vjRmJ////34cKhf+fjYEVgo7/j4MBiP+FCI3vjYEFhf+f",
    "hBGI//+OiIIJh/+GA4b//4+JggmF/4ghhf+PjoIUjP+Bh///j5v/j4sHiP+GCon/34uBCoP/igmI/4Yogo7vjQqDqIYJhf+/h4SN",
    "/++HCoGN/5+HFon/j4QBiP+FCI3vjYEFif+PjBKJ/9+OiYILh/+GA4f/74qDC4X/iCGJ/4+KFYzvjon//4qDAIn/j4UHiP+GCYr/",
    "34oMg/+KCYj/hiiCju+NCIKJz4QIif+vhQGBjP/fhwuH/5+OghWE/4+EAYj/hQiN742BBYz/j4cSif/fjoUMh/+GA4f/346GDIX/",
    "iCGM/4+EFYz//++LhAKN/46BB4j/hgeBi//fiA2D/4oJiP+GKIKO740GgYiO34wHgo7/n4cDgY3/z4cLgY7/n4sVgY7/hAGI/4UI",
    "je+NgQSBjv+PghKJ//+NhgqH/4YDh///joeBCYX/iCCBjv+OgRWM///fhwOC/4+KCIj/hgaBi//fhw6D/4oJiP+GKIKO740Gh/+P",
    "hQaJ/5+LBYKO/7+HDIj/r4cVjP+EAYj/hQiN742BBIP/j4wTg///n4yFCIf/hgOCjv//j42GCIX/iCCD/4+KFoz//7+NgwSE/4+G",
    "CIj/hgaC/8+OhQ+D/4oJiP+GKIKO740Gh/+PjYEEg/+fjoIGhf+/hwyBjv+vgxOBjf+EAYj/hQiN742BBIX/j4gUif//r4uDBof/",
    "hgSG//+vjIQGhf+IIIX/j4cWjP//r4uBBYf/j4IIiP+GBoKO/7+NhYEOg/+KCYj/hiiCju+NBof/n4gEjP+fhwiJ/6+HDYf/r42C",
    "EoP/j4wBiP+FCI3vjYEEh/+PhBSBjf//v4iBBIf/hgWM//+/iYEEhf+IIIb/j4QWjP//n4oHif+NCYj/hgaC/++OioWBC4P/igmI",
    "/4Yogo7vjQaF/6+EAon/n42BCIGN/5+HDYGN/6+MgRGI/5+IAIj/hQiN742BBIj/j4IVhf//z4yEA4f/hgWD///PjYUDhf+IIIf/",
    "joEWjP//j4oIi/+KCYj/hgaBjP//j42IggmD/4oJiP+GKIKO740Hjf+fjYIAiP+vhgqE/5+HDoX/v4uBD4GO/6+Ch/+FCI3vjYEE",
    "iP+NF4v//9+HAof/hgaJ///fiYEBhf+IIIj/jReM//+LCYz/hwmI/4YHgo7//6+JggeD/4oJiP+GKIKO740HhP+vjIr/r42BC4r/",
    "j4cPi/+/jIEOif+/i4j/hQiN742BBIn/ixeCiYqLjf//r4uBAIf/hgaBiYqLjf//r4yCAIX/iCCI/4sXjP/vjIEIgY7/hQmI/4YI",
    "hP//v46HBoP/igmI/4Yogo7vjQiK///vhwyC/4+HD4L/z42DDIX/347/hQiN742BBIn/iRuBg4aL//+PjYKG/4YLgoaKjv//joOE",
    "/4ggiP+KF4z/342BCYKO/4MJiP+GCYb//8+LgwSD/4oJiP+GKIKO740Igo7//8+NgQ2J/4cQh//PjoYKhI7//++FCI3vjYEEif+I",
    "H4KIjv/vjYn/hg6Ch43/746J/4ggiP+IF4z/34MKg/+OgQmI/4YKif//z46GA4P/igmI/4Yogo7vjQmF///PhQ6F/4cRi//fi4QH",
    "hv///4+FCI3vjYEEif+HIYKI////hhCBh47//++IIIj/hxeM/8+GC4P/jYEJiP+GC4v//9+JAoP/igmI/4Yogo7vjQqJ//+vig+F",
    "/4cRgY3/74uGggGBhYv///+fhQiN742BBIn/hiODi///34YSgor//9+IIIj/hxeM/7+KDIT/jAqI/4YLgYaJjf//v4uBAIP/igmI",
    "/4Yogo7vjQuL//+PjIEPhf+HEoOO//+PjIuO////v4UIje+NgQSI/4gliP//z4YUho7//7+IIIf/iReM/6+OgQyF/4sKiP+GD4OH",
    "jP//n4yBgv+KCYj/hiiCju+NC4GL/++NghCF/4cThP///////4UIje+NgQSI/4omhY7//6+GFYON//+viCCH/4wXiP+vhQ2F/4sK",
    "iP+GEoOJjv//i4P/igmI/4Yogo7vjQyBiv/PjIIRhf+HFISO///////fhQiN742BBIf/jCeDjf//n4YWgYv//5+IIIb/joEXiP+P",
    "ig6F/4oKiP+GFIKHjf/vjY7vigmI/4Yogo7vjQ6Gjf+PjoiBEoX/hxWDjf///7+Njv/vhQiN742BBIb/joIngYz//4+GF4GK//+P",
    "iCCF/4+EGIjvjoEOhf+JCoj/hhaBh43//9+KCYj/hiiCju+ND4GFiYuMq4qHghSF/4cWgYr///+fjYGG/++FCI3vjYEEhP+PhSiB",
    "i///hhmK//+IIIP/j4gZiN+GD4X/igqI/4YYgYeO//+/igmI/4Yogo7vjS+F/4cYho7//++LggGL/9+FCI3vjYEEg/+PiimBi//v",
    "hhqJ/++IIIL/j4wah7+MEIX/iwqI/4Yagon//6+KCYj/hiiCju+NL4X/hxmCiY7//7+JA4KO/8+FCI3vjYEEgY7/joEpgYv/34Yb",
    "iv/fiCCBjf+PghqHqoQQhf+LCoj/hhyEjf//j4oJiP+GKIKO740vhf+HG4KIjf//i4QFh//PhQiN742BBYz/j4YqgYz/z4Yciv/P",
    "iCGL/4+HMIX/jAqI/4YdgYn//4oJiP+GKIKO740vhf+HHoOHio2O746MiIQIjP+/hQiN742BBYn/j40rgY3/v4Ydi/+/iCGI/4+M",
    "MIX/jQqI/4Yfhv/vigmI/4Yogo7vjS+F/4cigYLDgoELg/+/hQiN742BBYb/n4YWgoeKzIqHgQmCjv+vhgiBhorMi4eCCYGN/6+I",
    "IYX/n4MvhP+OgQmI/4YghI7/z4oJiP+GKIKO740vhf+HOIf/r4UIje+NgQWD/5+NgRSGjv+PjYQJhP+vhgeEjf+PjoUJg47/n4gh",
    "go7/j4ovg/+PggmI/4Yhg47/v4oJiP+GKIKO740vhf+HOYz/n4UIje+NgQaM/5+IE4X/v46DCYj/n4YGg//PhAmG/5+IIoz/n4Mu",
    "g/+PhAmI/4YQgoaJuomGggeDjv+vigmI/4Yogo7vjS+F/4c5g/+fhQiN742BBoj/r4QHgbiBBI3/z4sKjP+PhgaL/8+NCov/j4gi",
    "h/+fjAiFiYiJhCCC/4+GCYj/hg+Ijv+OhweE/6+KCYj/hiiCju+NL4X/hzqI/4+FCI3vjYEGg/+vjoIFgYu/jYQCg//vggmE/4+G",
    "BYGO/9+DCYL/j4gigv+vigaEz4cfgY7/iAmI/4YOiv+/hweG/5+KCYj/hiiCju+NL4X/hzuM/4UIje+NgQeL/6+NgwOCi++IgQCF",
    "/++ECov/hgWD/++GCon/iCOK/6+JBISO34uCHo3/igmI/4YNhP/fggeK/4+KCYj/hiiCju+NL4X/hzuI/4UIje+NgQeE/7+Oh5KH",
    "jv+PiwCG/++FCof/hgWD/++HCoX/iCOD/7+MhACBhY7/joMdi/+MCYj/hg2J/9+IB4GN/4oJiP+GKIKO740vhf+HO4j/hQiN742B",
    "CIv/z57/r44Ahf/vhQqH/4YFg//vhwqF/4gki//Pnf+vhR2J/46BCIj/hg2M/9+LCIX/igmI/4Yogo7vjS+F/4c7iP+FCI3vjYEI",
    "g////5+NAIX/74UKh/+GBYP/74cKhf+IJIP///+fhR2H/4+DCIj/hg2M/9+MCIL/igmI/4Yogo7vjS+F/4c7iP+FCI3vjYEJif//",
    "/4+OAIX/74UKh/+GBYP/74cKhf+IJYj///+PhR2E/4+GCIj/hg2M/9+MCIP/igmI/4Yogo7vjS+F/4c7iP+FCI3vjYEJgYz///+H",
    "AIX/74QKh/+GBYP/74YKhf+IJoz//++Ogh2C/4+JCIj/hg2M/9+MCIP/igmI/4Yogo7vjS+F/4c7iP+FCI3vjYEKgo3//9+KAYL/",
    "74IKh/+GBYGO/9+DCoX/iCaBjf//34Yfjf+MCIj/hg2M/9+MCIP/igmI/4Yogo7vjS+F/4c7iP+FCI3vjYELgo3//7+KA4z/z4oL",
    "h/+GBon/z4wLhf+IJ4KM//+/iSCK/40IiP+GDYz/34wIg/+KCYj/hiiCju+NL4X/hzuI/4UIje+NgQyBiv//n4gEhP+/joILh/+G",
    "BoKO/7+EC4X/iCiBiv//n4khhv+MCIj/hg2K/9+JCIP/igmI/4Yogo7vjS+F/4c7iP+FCI3vjoEOhYz/34yEBoaO/4+NgwyH/4YH",
    "hI7/j46FDIX/iCqFjP/fjYYigv+NCIj/hg2F/9+FCIP/igmI/4Yogo7vjS+F/4c7iP+FCIzvjYEQhIiMjY7PjoyJhAmCh4vMioaB",
    "DYf/hgiCh4rMioeBDYX/iCyEiIuNjs+OjYqFgSSNv46MiYYIiP+GDoz/v4sJg/+KCYj/hinygS+B8oE7gfKBCIHyFJHCgSWB8oEh",
    "gfKBL5HCgSiDpYOBC4HygQ6Cjf+fi4EK8oEJgfKBf39/SoGIjc+OjId/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/",
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f38+",
    0
};
static const char* BN_SANDWIP[] = {
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/HIGDhYeJi4ydnv+OnYyKiIaEgn9hiL6JgX92goWJi47///+fjoyKhoN/",
    "XIXfjIR/coOHjP////+/jYmEgX9XgY7/iH9vhYv//////5+NiIN/VYn/n4yCf2uFjP//////74uEf1KD/7+Hf2mBiv///////6+L",
    "hH9Qiv+/hn9ogoz////////fioN/TYGO/7+Gf2eBjP////////+Oh39Mhf/Ph39niv////////+vi4J/Soj/v46Df2aD////////",
    "/8+OhH9Jif+/hn9nif///4+OjZybjI2O////z4V/SIn/r4x/aI3//5+Ni4mGhYOCkQWBgoOFiIuO////hn9Hif+vhH9ngY7/342J",
    "hYIUgYSHjP//34Z/Ron/n4x/aIL/z4yFgRuDiI3//7+Ff0WJ/5+Mf2iC/7+Mgx+Bhoz//5+Og39Eif+viRSxf06C/8+OjYyLmtmY",
    "l4aFhIOCDoaN//+PjYJ/Q4j/v4yFgQeBgoSHiYqMrb6NjIuIhH9Jgv////+Pjo2MioeFggmBiP//j4t/Q4X/342KiIaFh4iKi43/",
    "/5+Mhn9Hgv/////vjo2JhYIHhI3//4h/QoL//////7+MhH9FgY7//////5+Oi4UGgYv//4N/Qoz//////8+Hf0WL///////PjIUG",
    "if/vjH9Chv//////34h/RIX//////++KgQWI/++Gf0KM///////fh39EiP//////74yBBYf/346BO4f9nYR5g///////74R/RIf/",
    "/////++LBoj/34c7iP+fhGeE/Z2IBoX//////9+Mf0WDio7//////8+GBor/z46BOof/n4Rnhf+fiQeFjv//////z4V/RoKHi47/",
    "/////5+NBoGN/8+GOof/n4Rnhf+fiQiDi///////v4t/SYGDhoiKi4yNrv////+PhAaD/8+LOof/n4Rnhf+fiQqEio7//8+OjYyN",
    "//+OgX9PodKThIWGiIqMjv//r4cHiP/PgjmH/5+EZ4X/n4kMgoeLjv+/joyKh4WDkQGChYv/34V/YIGDh4v//4gHgY3/v4c5h/+f",
    "hGeF/5+JD4GDheaFhIKBC4SO/7+If2SCif/fiQiF/7+LOYf/n4Rnhf+fiSqDjv+vin9mg43/v4kJjP+vjYE4h/+fhGeF/5+JK4f/",
    "r4t/ZYEAg47/r4kJhv+/gziH/5+FZ4X/n4krgv+vjX9oiv+viAqN/6+EOIf/n4Rnhf+fiSuC/6+NYPn5+fn5+fn5+fn5+fn5+fn5",
    "jv+vjPmZiI3/r4vpiImFLof/n4rJiImDGYeJiPn5+fn5+fnZiIaDAYX/n4z5+fn5+bmL/6+OuYiJh1n/////////////////////",
    "////////34kQgpO0o4KBEYf//5+GGY3//////////6+MhoX///////////+fjVn/////////////////////////////34gMgoaK",
    "jY7/j46NjImGgw2H//+fhRmM///////////Pjf///////////5+MWf/////////////////////////////fiAmBhYv//7+NiIMK",
    "h///n4YZjP///////////////////////4xZ/////////////////////////////9+ICIaN////j4uFCIf//5+GGYz/////////",
    "//////////////+MWf/////////////////////////////fiAaEjP///8+LhAaH//+fhhmM////////////////////////jFn/",
    "////////////////////////////34gEgYn/////j4iBBIf//5+GGYz///////////////////////+MWf//////////////////",
    "///////////fiAODjf////+vjIMDh///n4YZjP///////////////////////4xZ/////////////////////////////9+IAob/",
    "////346FAof//5+GGYz///////////////////////+MWf/////////////////////////////fiAGH//////+PhgGH//+fhhmM",
    "////////////////////////jFn////Pjv////////////////////////+IAIj//////6+GAIj//5+GGYz/////////////////",
    "//////+MWdKM///fivLy8oKF/5+J8vLy8rKH/5+J8vLy8vLSiP+fiPKCgYf//////8+Eh/+fhuKBGdKG/8+H8vLygof/n4iihYr/",
    "/5+K8uKN/4+Og/Ly8vLCX4z//++LgRaD/5+II4b/n4cth/+fhgiE///PjoyKi43//7+Oiv+fhCeH/7+HGYX/n4YEhI3//4kOjP+P",
    "jX8FjP///42DFYT/n4gjhv+fiA2C44KBFYf/n4cHgY7//5+OioWCA4OHjP///8+EJ4n/r4oahf+fhgWBi//viQ6M/4+OgX8EjP//",
    "/4+OgxSE/5+II4b/n4gJgYaKjY7vjo2Lh4MSh/+fhweJ//+PjoiCCYSL////r4Qnif+fjoIahf+fhgaBi//fiQ6M/4+OfwWKjv//",
    "/4+NgROE/5+II4b/n4gHgomO//+LhBCH/5+HBoL//46IgQ2FjP///4+EJ4n/n4obhf+fhgeBjP/PiQ6M/4+OfwaChYiLjv//34sT",
    "hP+fiBKC04KBB4b/n4gFgYiO//+/iYEOh/+fhwaI//+MhoMOgo7///+EJ4n/n42BD7IGhf+fhgiCjv+/iQ6M/4+OfwqChYmN//+/",
    "hhKE/5+IDoGGio2O742KhoEEhv+fiASEjP//74yCDYf/n4cFgY3//6+LgwuCjP///4+EJ4n/r4sNgYq+iAWF/5+GCYX/v4kOjP+P",
    "jn8OhImN//+PjoIRhP+fiAyBh47/342HA4b/n4gDh////5+OgwyH/5+HBYP//8+OhQmBjP///5+EJ4n/v4yDCoOM34cEhf+fhgqK",
    "/6+JDoz/j45/EIGFi///iRGE/5+IC4OM//+fjIMBhv+fiAKJ////v42CC4f/n4cFhP//74QHgYz///+vhCeJ/9+KhIEFgYf/j4YD",
    "hf+fhgqD/6+JDoz/j44PgtOCe4SM/++CEIT/n4gKhI7//7+OhgCG/5+IAYr////fiwuH/5+HBYT//++OggWBjP///7+EJ4f//42J",
    "hoOChImO/6+FAoX/n4YLi/+fiQ6M/4+ODISJjY7fjo2Jg3qH/9+JAYGEhreIh4SBA4T/n4gJg47//++Hhv+fhwCK/////4QKh/+f",
    "hwWE////iwSBjP///8+EJ4T//7+O/++DAYX/n4YLh/+fiQ6M/4+OCoWM/9+JgXmEjv+/joSJjv+PjYiBAYT/n4gIgY3///+Pjf+f",
    "h4j/////j4gKh/+fhwWE////j4UCgYz////fhCeBjv////+vhQGF/5+GC4X/n4kOjP+PjgiCi///j4yBeYT///+vjYQAhP+fiAiH",
    "/////8+O/////5+KCof/n4cFgYr///+MAYGM////74Qoif////+vhQGF/5+GC4X/n4kOjP+PjgeFjv//r4yBeYf///+/hoP/n4gH",
    "gY3/////////jYz/34oKh/+fhweK////g4GN/////4Qogo7/////n4UBhf+fhguF/5+JDoz/j44HiP//z4l6jP///7+K/5+IB4T/",
    "///////vjIWBAIOJ/7+KCof/n4cIi///74qM//+K//+EKYb/////n4UBhf+fhguF/5+JDoz/j44HiP//34N5hP/////viAeH////",
    "////34cFhI7/n4oKh/+fhwmL/42O////z4YAjP/vhCqI/////4kChf+fhguF/5+JDoz/j44HiP//34p6jP/////fiAeJ/8+Ojf//",
    "///PjYMHhf+figqH/5+HCYGJuoiFgoGCiv///6+GAYT/74QriP///9+IA4X/n4YLhf+fiQ6M/4+OB4j//9+OgXmG/////9+IB4r/",
    "v4uCgYWM/////5+MgQiBjv+PigqH/5+HFYn///+PhwOJ/9+ELIWO////r4gEhf+fhguF/5+JDoz/j44Hg47//9+EeYKO/////8+I",
    "B4r/r4oEiP////+LgQmBjv+PigqH/5+HFoz//++HBIGO/8+ELYKK////j4cFhf+fhguF/5+JDoz/j44IhP//34Z6i//////PiAeK",
    "/5+NgQWF////34yBCoGO/4+KCof/n4cWhP//34cGh//PhC+Eio7//8+HBoX/n4YLhf+fiQ6M/4+OCYX/i/+/iHqH/////8+IB4r/",
    "n4wHhf///7+NgQuBjv+PigqH/5+HF43//7+HB4GN/7+EMYKGiI3//4+HB4X/n4YLhf+fiQ6M/4+OCobPioMAhf+viHqE//+M//+/",
    "iAeK/6+HB4X///+fjoIMgY7/j4oKh/+fhxeJ//+viAmG/7+EM4KN//+GCIX/n4YLhf+fiQ6M/4+OC4OEg4SDA4v/n4hohryJC4L/",
    "346EAIaO//+fiAeK/7+FB4j///+PhA2Bjv+PigqH/5+HF4z//5+IC43/r4Qyg47//4YJhf+fhguF/5+JDoz/j44UiP+fiGaFjN+E",
    "Cob/z46DAoOO//+PiAeJ/7+OgQeL///vhwyBh43/n4oKh/+fhxaD//+fiAyH/6+EMYKN//+GCoX/n4YLhf+fiQ6M/4+OFIn/n4hk",
    "hIv/jAqN/8+EBIOO//+IB4b/v46CB4GO///PiQuBiI7/v4oKh/+fhxaK//+PiQ2Bjv+fhDCCjf//hQuF/5+GC4X/n4kOjP+PjhSL",
    "/5+IY4X/r4UIh//PhwaF//+IB4KO/6+OggiF//+/jIEJgYeO/9+KCof/n4cVhP//j4kPiv+fhC+BjP//hQyF/5+GC4X/n4kOjP+P",
    "jhOBjv+fiGOG/6+NgQaBjv+/jAiI/++ICIn/v4IJiv//n46DCYaN//+KCof/n4cUgY3//4kQh/+fhC6BjP//hQ2F/5+GC4X/n4kO",
    "jP+PjhOD/6+HY4b/v4cGiv/PgwmL/9+ICIKO/5+NgQmCjv//j4YIg4v//5+KCof/n4cUi///ihGI/5+ELor/746EDoX/n4YLhf+f",
    "iQ6M/4+OE4f/r4Zjhv+/joIEhf/PiAqCjv/PiAmF/4+MgguH//+KB4GI//+/igqH/5+HE4n//4oSh/+fhC6M/++HD4X/n4YLhf+f",
    "iQ6M/4+OE4z/r4Rjhf/PjAOCjv+/joELhv/PiAqG74qBDIGN/9+OggaFjf//z4oKh/+fhxKE//+KE4f/n4QujP//jIeCDIX/n4YL",
    "hf+fiQ6M/4+OEoP/v4JkjP/PiQGBjP/Phw2L/7+IC4WOv4kPhf/fhgWBif//74oKh/+fhxKE/++KFIf/n4QujP//n46JggqF/5+G",
    "C4X/n4kOjP+PjhKI/6+NZYT/34iDjf/PjoENgv+/iAyCsxGM/7+LBYSN////igqH/5+HEoT/34sVh/+fhC6M//+/jomCCIX/n4YL",
    "hf+fiQ6M/4+OEYGO/6+KZor////PiA+I/6+II4b/v4MEiP///5+KCof/n4cShP/PixaH/5+ELoj//9+OiIEGhf+fhguF/5+JDoz/",
    "j44Rh/+/hmaCjv///6+Ogg+Bjv+fiCOG/6+KA4KM////r4oKh/+fhxKCjv+vi4EWh/+fhC6C////jYUFhf+fhguF/5+JDoz/j44Q",
    "gY7/v4Jnhv///6+IEYj/n4gjhv+vggKFjv///7+KCof/n4cTg47/j4uBF4f/n4Qvi////4+KgQOF/5+GC4X/n4kOjP+PjhCI/7+M",
    "aYr///+PjYERhP+fiCOF/Z2JAoj////figqH/5+HFIKN74yBGIf/n4Qvhf///5+NgwKF/5+GC4X/n4kOjP+Pjg+Cjv+/h2mBjf//",
    "/4QShP+fiDCCi///r42Gjv+PigqH/5+HFYKNz4yBGYf/n4QvgYz///+vhgGF/5+GC4X/n4kOjP+Pjg+L/7+OgWqDjv//34cThP+f",
    "iC+Ejf//r4mR/5+KCof/n4cWgYqMi4yKgRqH/5+EMIGDhYmM////iACF/5+GC4X/n4kOjP+Pjg6G/8+JbIX//8+KFIT/n4gug///",
    "r42EAYP/n4oKh/+fhziH/5+ENYKGi///34mG/5+GC4X/n4kOjP+Pjg2Cjv/Pg22F//+vihWE/5+ILoX//5+JgQKC/5+KCof/n4c4",
    "h/+fhDiCh4z//7+O/5+GC4X/n4kOjP+Pjg2M/8+Lb4SN//+KFoT/n4guhf//jYUEgv+figqH/5+HOIf/n4Q7hYv////PhguF/5+J",
    "Doz/j44Mif/fg3CCiv/PjoYXhP+fiC6F//+HBYL/n4oKh/+fhziH/5+EPYSL////r4YLhf+fiQ6M/4+OgQqH/9+Kc4SKju+OjIiC",
    "GIT/n4guhf//j4uCA4L/n4oKh/+fhziH/5+EP4WN////j4YLhf+fiQ6M/4+OgQmG/9+OgnWBg9SCG4T/n4gug///n46GAoL/n4oK",
    "h/+fhziH/5+EQIGI////hguF/5+JDoz/n4MIh//vh38bhP+fiC6Bjv//r4mBAIP/n4oKh/+fhziH/5+EQoOM///fhguF/5+JDoz/",
    "n4UHif/vjH8chP+fiC+M//+/jIKB/5+KCof/n4c4h/+fhESI///PhguF/5+JDoz/n4sFhIz/746DfxyE/5+IL4n//8+Oh47/j4oK",
    "h/+fhziH/5+ERYWO//+vhguF/5+JDov/r4UCg4n//4+Gfx2E/5+IL4f/////j4oKh/+fhziH/5+ERoON//+fhguF/5+JDor/r46X",
    "jP//n4l/HoT/n4gvgYmO////74oKh/+fhziH/5+ER4KN//+PhguF/5+JDoj/////i38fhP+fiDGBhov////PigqH/5+HOIf/n4RI",
    "goz//4YLhf+fiQ6E////74yBfx+E/5+INIOIjf///5+KCof/n4c4h/+fhEmCjf/vhguF/5+JDoGO////z4yBfyCE/5+INoGFi///",
    "/4oKh/+fhziH/5+ESoOO/9+GC4X/n4kPiv///7+LgX8hhP+fiDmDi///34oKh/+fhziH/5+ES4X/34YLhf+fiQ+E////r4qBfyKE",
    "/5+IO4WN//+/igqH/5+HOIf/n4RMif/PhguF/5+JEIv///+PiH8khP+fiDyBif//r4oKh/+fhziH/5+ETIGN/7+GC4X/n4kQg///",
    "746FfyWE/5+IPoWO//+PigqH/5+HOIf/n4RNhP+/hguF/5+JEYb//8+Jgn8mhP+fiD+Djv//igqH/5+HOIf/n4ROi/+vhguF/5+J",
    "Eob//5+LhH8ohP+fiECDjv/vigqH/5+HOIf/n4ROg/+vhguF/5+JE4OKjv+/jYiDfyqE/5+IQYOO/9+KCof/n4c4h/+fhE+L/5+G",
    "C4X/n4kVgoWIicqJiIWDfy2E/5+IQoX/34oKh/+fhziH/5+ET4X/n4YLhf+fiX9QhP+fiEOI/8+KCof/n4c4h/+fhE+F/5+GC4X/",
    "n4l/UIT/n4hEi/+/igqH/5+HOIf/n4RPhf+fhguF/5+Jf1CE/5+IRIKO/6+KCof/n4c4h/+fhE+F/5+GC4X/n4l/UIT/n4hFhf+v",
    "igqH/5+HOIf/n4RPhf+fhguF/5+Jf1CE/5+IRon/n4oKh/+fhziH/5+ET4X/n4YLhf+fiX9QhP+fiEaCjv+PigqH/5+HOIf/n4RP",
    "hf+fhguF/5+Jf1CE/5+IRoKO/4+KCof/n4c4h/+fhE+F/5+GC4X/n4l/UIT/n4hGgo3+jokKh/+fhziH/5+ET4X/n4YLhf+fiX9/",
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f2w=",
    0
};
static const char* BN_SITAKUNDA[] = {
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39QgoSHiYuMjY7/jo2Mi4iGg4F/fy6Kroh/L4GFiYyO///fjYuHg39/KobP",
    "i4N/K4SJjv///9+Mh4J/fyaCjt+Ohn8og4v/////r46Kg39/JIr/j4F/Jof//////4qDf38hgv+PjoF/JYj//////6+If38gh/+P",
    "joF/JIX//////8+Mg39/Hor/j4x/JY3//////9+OhX9/HYv/j4N/JIT/746Ni4mIh4alh4iKjI7//6+Ff38ci/+JfyWG/6+OioaE",
    "ggyBhIeLjv//hX9/G4vvjoJ/JYf/j42GFYKHjP/vhH9/GovvjoJ/JYf/j4qFhJPSkQ2FjP/PjoN/fxmL/42DCYGDhNWEgn8Ph///",
    "r56djIuJiIWDgQeHjv+/jYF/fxiJ/5+KhoSCg4SGiIqNjv+fjIeBfwyH////z46LiISBBIKL/7+Kf38Yhv////+PjYV/C4b/////",
    "j42IggSJ/7+Ff38Xgo7/////n4h/CoL/////r46HBIf/r42Bf38Xif////+viX8Kh/////+/igSH/6+Hf38XgY3/////r4Z/CoaO",
    "/////6+IBIj/n46BQ4P9gn87iu2IBIOO/////5+OgX8KgoiN/////5+DBIr/n4dDhP+DfzuM74kFg4z/////n4d/DYOGiYuNnv//",
    "/6+JBIGN/4+NQ4T/g387i++JB4aN//+fnv+/jH8SgZLDlIWHiIqN/9+MBYT/n4NChP+DfzuL74kJhImMju+OjYuIhoOCgYKEiY7/",
    "n4J/IIKFi/+vjQaK/4+IQoT/g387i++JDILTgoEJgo3/j4R/I4OM/4+NgQWC/4+LQoT/g387i++JIIP/j4Z/JIGM/40Hiv+OgUGE",
    "/4N/O4vviSGK/4h/I4EAiP+NgQaE/4+DQYT/g0+BhLaFhIEIoVaM74khi/+Iff39/f39/5/9jf+Pjv39/f39/f3ti4iT//39/f39",
    "/f39nYsLhYuO746KhAWJroMfi/39/f39/Y2MioUAi++O/f39/Z3/j469i3j/////////////////////74v///////////+fjQmF",
    "jP/PioICg7+MH43///////+/jI3/////////jnj//////////////////////////////////5+NB4GK//+OhAGMz4Yejf//////",
    "///////////fjXj//////////////////////////////////5+NBoGM//+vhIXfjoEdjf/////////////////fjXj/////////",
    "/////////////////////////5+NBov//7+e74kdjf/////////////////fjXj//////////////////////////////////5+N",
    "BYb////vgxyN/////////////////9+NeP//////////////////////////////////n46GhIIBgY3////vixyN////////////",
    "/////9+NeP//////////////////////////////////z46Ng4T/////j4Ubjv/////////////////fjni2iP//j4yVhoX25oj/",
    "h+aH/4j29vbmlYT1hYSV9saHjP/fh/b29vaWje+K9vaWiP+HiP+fi4SDif//r42BGoWGhZaN/4+Lhfb2loj/pomO/8+L9qaK7432",
    "9vaWhYaFfIP//5+JEYPvjoEGgv+DHoGEh4nriYeDD4aO/7+CIYzvhxGC/5v/j4gDhY7//5+HH47/jIESg++OA4KL/7+ICofvjH8Z",
    "hP//r4yCD4TvjoIGg/+EHISKjv/PjomCDYSO/6+DHoKGiv+Oi4iFgg2Bjv+O/4oFhP//n46BHYP/j4MThO+OggSK/6+JCofvjH8Z",
    "hP//v4yBDoPvjoIGg/+EB/EKgYn//5+OiA2Ejv+fgxuChouO/9+Oi4aCC4v//46CBof//5+IHYP/iRSE746BBYv/n4kKh++MfxqD",
    "hYmM//+PiQ6D746CBoP/hAaC/oUIgoz//8+MggyF/5+DGIGFio7//7+OioMJh///igiM//+PjoEcg/+LC4GiBITvjoEFgY3/j4kK",
    "h++Mfx6ChouO/9+FDYPvjoIGg/+EBoL/iAiM///vjoMMif+PgxaDiI3///+fi4QHg///iQiD//+fhxyD/4+ICYONr4gDhO+OgQaD",
    "/4+JCofvjH8hgoeM/7+NDYPvjoIGg/+EBoKO74sHh////4+OgwuCjv+DFISK////74qCBYGN/++NCYr//4+NHIL/n4uEBoaOz4cC",
    "hO+OgQeJ/4kKh++MfySFjP+vhgyD746CBoP/hAaBju+NBoKO////n42BC4n/gxKFjP////+fjoUFiv//hQiCjv//j4UbgY7/r42I",
    "hJKGjP+FAYTvjoEHg/+JCofvjAmFiYy9jIqGgX8RiP+fjQCBhYi5iIQCg++OggaD/4QHjP+CBYj///+/iguF/4MQhYz/////34cE",
    "hv//jYIIid+OjP+PihyM/9+O/7+DAITvjoEIje+JCofvjAeGjf+fjYV/EYb/n4qO/4yEAIPvjoIGg/+EB4r/hAWN/7+MiYuO/8+G",
    "CoT/gw6Ei///////j4YDgv//j4y0BIKOz4qC/4+OgRuI////r4QAhO+OgQiL74kKh++MBYKL/9+GfxGI///Ph4PvjoIGg/+EB4j/",
    "hwSD/5+OiIMCgYeO/6+OgQmE/4MMgon///+vnv/vhAOM///PggSJz4IAiv+PgxuCjv///5+EAITvjoEIi++JCofvjAWK//+DfxGN",
    "///Pi++OggaD/4QHhf+KBIX/j4yCBoKK/6+HCYT/gwuHjv//n42Ije+IgYaL/8+NgQKH//+/joIEgr+IAYT/j4Ychv///5+DAITv",
    "joEIi++JCofvjAWK//+MfxGG////z46CBoP/hAeD/4wEhv+OggmJ/5+OgQiE/4MJg4v//5+LhYEAjO+IAoSM/7+IAoP//7+OggWJ",
    "jp2CAoz/hh2I////hgGE746BCIvviQqH74wFiv//j4N/EIGN////v46CBoP/hAeBju+OgQOG/4cLiv+fhQiE/4MIh///j46JgwON",
    "74gEiP+/ggKM//+vjA6G/4Yeh///34YChO+OgQiL74kKh++MBYj//4+IfxGJ////v46CBoP/hAiM/4QDhv+EC4GN/4+KCIT/gwaC",
    "i///joiCBYzviAWFjv+fiAKI//+vhwaBhLaFg4z/hh+DjP//r4YDhO+OgQiL74kKh++MBor//4p/EYT///+/joIGg/+ECIr/hwOG",
    "/4oMhP+PjoEHhP+DBYWO/++Nh4EHjO+IBoOO/4+NAoP//5+OggWGjf//hiGFi47/74YEhO+OgQiL74kKh++MB4vPiYz/jH8RgY7/",
    "//+vjoIGg/+ECIf/igOE/4+DDIr/j4QHhP+DBIP/746HgQmM74gHhP+fgwKM/4+O74sFiv//n4YjgYf/z4UFhO+OgQiL74kKh++M",
    "B4GqiYMAgo7vjH8DgYeZiIEIjP+fjYSG/9+OggaD/4QIhf+NA4L/j4YMg/+PhweE/4MEhP/PjoeBC4zviAiI/4+GAof/j4mFibqI",
    "ggSG//+vhSOCjf+/hQaE746BCIvviQqH74wPi++MfwKGjb+IB4KO/4+NggGEjv+/joIGg/+ECIL/j4MDjf+FDYv/igeE/4MEhP/P",
    "joeCC4zviAiBjf+JAoL/j44MjP//r4Iigo7/v4UHhO+OgQiL74kKh++MD4vvjH8AhIzfjoIGif+fgwOF/7+OggaD/4QJjf+GA4n/",
    "hg2G/4wHhP+DBIP//4mDCYzviAmH/4oDi/+PiAqBjv//n4sigo3/v4UIhO+OgQiL74kKh++MD43vjH8Ai/+JBYP/n4cFh/+vjoIG",
    "g/+ECYr/iQOE74mCDYL/jQeE/4MFi///jomBB4zviAmC/4sDhv+PjoEJgY7//5+CIYGN/7+ECYTvjoEIi++JCofvjA6D/4t/AIr/",
    "j4MEi/+PjAeL/5+OggaD/4QJh/+NBIy/i4QQje+OgQaE/4MFhP//n46GBozviAqM74sDgY7/j4gJgY7//46FIov/r42ECoTvjoEI",
    "i++JCofvjA6G/4p/AIv/j4wDhv+fhAeCjv+PjoIGg/+ECYP/j4MDhKmFEorvjoEGhP+DBoz//6+LgwSM74gKjO+LBIn/j46CCIGO",
    "//+OgSGBjf+vioIKhO+OgQiL74kKh++MDov/iH8Ah/+fiAGE/5+LCYX/j46CBoP/hAqN/4cbiO+OggaE/4MGhf//z4cDjO+IAqED",
    "gv+LBIL/n4oIgY7//4+KIYGN/8+LhQiE746BCIvviQqH74wNgv+Phn8AgY3/n4aEjv+fhAqL/46CBoP/hAqK/4sbhu+OggaE/4MH",
    "i47//7+LgQGM74gBhJ2OjIMBiP+LBYv/n4QHgY7//5+DIY3/74uEBoTvjoEIi++JCofvjA2I/4+DfwGF///fiwuD/46CBoP/hAqF",
    "/46BGobvjoIGhP+DCIKDhomN//+PjYMAje+IAIKOv46Gg47/iwWE/5+NgQeM//+fiCGK//+Pi4MEhO+OgQiL74kKh++MDIGO/41/",
    "A4r//8+EDIrvjoIGg/+ECoKO/4Yah++OggaE/4MMgYSK//+OhIzvhwCN//+PiAaM/5+JB4b//5+MIYT//6+IA4TvjoEIi++JCofv",
    "jAyH/4+JfwOCjv//r4sNhO+OggaD/4QLi/+MGonvjoEGhP+DD4OK/++e74eJ//+fhQaE/6+FB4z//4+NgSGN//+vjIIBhO+OgQiL",
    "74kKh++MC4KO/4+EfwSF//+fjoINg++OggaD/4QLh/+PgxmM746BBoT/gxGEjP//34mN//+PjoEHjP+fjoMGgYv//46BIYaO//+v",
    "joUAhO+OgQiL74kKh++MC4r/j41/Bof//4+FDoPvjoIGg/+EC4P/j4oYgY7vjQeE/4MTh///z4mN//+PhwiE/6+NggeGjI6/jv+O",
    "gSKBg4eKjv//j4aD746BCIvviQqH74wKhf+fh38HiP/vhw+D746CBoP/hAyM/4+DF4X/jAeE/4MUg4z//6+Jjv//jYEJi/+vjYII",
    "gcKO746BJoGFiv//i++OgQiL74kKh++MCYKO/4+OgX8IiP/PhxCD746CBoP/hAyI/4+KF4r/igeE/4MVgYn//5+Hhv//hAqC/7+N",
    "gwyBju+OgSmCiI7//8+OgQiL74kKh++MCYz/n4h/CoSM/4+MhBGD746CBoP/hAyD/5+DFYL/j4gHhP+DF4b//4+IAIWN/8+GDIj/",
    "v46FC4j/joErgoiO//+vjoEIi++JCofvjAiK/5+OgX8MhYnLiYUTg++OggaD/4QNjP+PjBWJ/4+FB4T/gxiEjv/viAGBiI7/j46F",
    "DYGN/8+IgQiE/4+NgS2Civ//n46BCIvviQqH740Hif+vhn8qg++OggaD/4QNhv+fhhOD/4+OggeE/4MZgo3/34gDgYWJy4qGgQ+E",
    "/9+NhQaFjv+PjDCFjf//joEIi++JCofvjoIEgYr/r4t/K4PvjoIGg/+EDYGN/5+DEYGN/4+LCIT/gxqCjf/PiB+I/++Mh4MBhIr/",
    "r4kxgov/746BCIvviQqH/4YDhIz/r46CfyuD746CBoP/hA6H/5+OgxCL/5+GCIT/gxuCjf+/iCCL//+Pnf/PhTOI/9+OgQiL74kK",
    "hv+Og4GEiv/PhX8sg++OggaD/4QOgY7/n46FDYGK/5+OgQiE/4Mcg47/r4gggY3////fjYE0hv/PjoEIi++JCoT/j46N/9+Ify2D",
    "746CBoP/hA+G/7+KgwqEjP+viAmE/4MdhP+viCGCjv///8+HNob/v46BCIvviQqCjv//74p/LoPvjoIGg/+EEIr/z4qEgQWEiv+/",
    "joIJhP+DHof/n4gig47///+vjDiG/6+OgQiL74kLjP//34p/L4PvjoIGg/+EEIGM/9+NioeGh4qN/9+HCoT/gx+L/4+II4ON////",
    "j46DOYn/n46BCIvviQuG///PiX8wg++OggaD/4QRgo3/////j4sLhP+DH4GO/4gkgov//++OhDuM/4+OgQiL74kLgY3//6+IfzGD",
    "746CBoP/hBKCjP///++NgguE/4Mghv+IJoj//8+NgzyD/4+OgQiL74kMhf//j42FfzKD746CBoP/hBOBiv///8+OgwyE/4MggY3v",
    "iCeDiv//n4mBPoj/joEIi++JDYj/74mBfzOD746CBoP/hBWHjv///5+Ogw2E/4MhjO+IKYOJjf+/jYmDQIGO746BCIvviQ6Gjf+f",
    "jYiCfzWD746CBoP/hBaDi////4uCDoT/gyGN74grgYOGiNmIhoOBQ4jvjoEIi++JD4GEiNmGhIF/N4PvjoIGg/+EGIaN//+/jocQ",
    "hP+DIYzviX2E746BCIvviX9Tg++OggaD/4QZgYaL//+NiIIRhP+DIYzviX2E746BCIvviX9Tg++OggaD/4QcgoaJi43ejYyKh4QU",
    "hP+DIYzviX2E746BCIvviX9Tg++OggaD/4Qh4RiE/4MhjO+JfYTvjoEIi++Jf1OD746CBoP/hEGE/4Mhje+JfYTvjoEIi++Jf1OD",
    "/4IGg/+EQYT/gxaChMaFgwGM74l9hP+BCIzviX9Tg+2MgQaC/YNBg/2CFIaM/4+MiI3viX2D7YyBCIrth39/TYKM///PiH9/f2aB",
    "jf//34h/f39mi///74h/f39lhv///4h/f39ljf///4h/f39khP///4+OhH9/f2OG////r4Z/f39ihv+PioOCho7/34h/f39hhv+J",
    "AoOO/++Kf39/YIb/joiEif//n4uBf39/Xob////vjIJ/f39dhf////+NgX9/f1yC/////4+MgX9/f1yL/////4+Lf39/XIT//6+V",
    "/8+If39/XIj//4yEAYSO/7+Ff39/XIj/z42HgQOEjv+vjoJ/f39chIuO742KhoEGg47/r4x/f39egoO0g4ILg47/r4l/f39yhI7/",
    "r4R/f39yhf+vhn9/f3OG/5+Gf39/dIj/j4Z/f391iu+IgX9/f3WBjL+OhX9/f3iDjZ6Mg39/f39/f39/f39/f39/f39/f39/f39/",
    "f39/f39/f39/f3w=",
    0
};
static const char* BN_RIVAL[] = {
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f39/f38dgoSGiIqLjI2e/56NjIuKh4WDgX9/f1+DhoqMjv///5+Oi4iFgn9/",
    "f1iEiY3/////r46Lh4J/f39SgYeM//////+fi4WBf39/TYGHjv//////342Hgn9/f0qDjP///////5+OiIF/f39HhY7////////P",
    "jYZ/f39FhP////////+Pi4N/f39CgY3/////////n46Gf39/QYj/////////z4l/f38/gY3///+Pjp2sjY7////PioF/f389g///",
    "n46Ni4mHhYOCkQSBgoOFh4qN////i4F/f388hv/vjYiEghSDhoqO///Pi39/fzyG/8+LhAaBE4GGi///v4p/f387hv+/iSCEiv//",
    "r4l/f386hv+/jo2MipnYl5aFhIOCgQ6Di///n4Z/f385hv////+OjYyKh4WCCoWN//+Pg39/fziG/////++NioaCB4GK//+NgX9/",
    "fzeG//////+vjIeCBof//4l/f383g///////z46IgQWEjv/vhH9/fzeL///////fjYQFg47/34x/f383go7//////++FBYOO/9+G",
    "fzOE/JyHSIGL/IyLfyKDjP//////74MFg47/z42BfzKF/5+JSIGO/4+OgX8igYeN///////PjQaF/9+GfzKF/5+JSIGN/4+NgX8k",
    "gYaKjv//////r4UGiP/PjH8yhf+fiUiBjf+PjYF/J4GEhomLjI2O/////7+LB4v/z4N/MYX/n4lIgY3/j42Bfy2BkqPEhYaHiImL",
    "jY7//6+NgQaCjv+/iH8xhf+fiUiBjf+PjYF/P4GEh4uO//+CB4j/v41/MYX/n4lIgY3/j42Bf0OCh43/34IHgY3/v4N/MIX/n4lI",
    "gY3/j42Bf0WBiv/PggiG/7+GfzCF/5+JSIGN/4+NgX9Hiv+/gwiBjv+viX8whf+fiEiBjf+PjX9Igf+/gQmH/6+LX4GEh7qJ9vb2",
    "9vb29va2hYOBAYX/n4v29vb29vb29saEggGBjf+Pjvb29vb29vbmgxmB9vb29vb29vb29vb29taI/7+H9paI/6+O9pZSgYWKjv//",
    "/////////8+NioOE/////////////4+Oi4aBjf///////////4+JGYT/////////////////////////z1CCiI3/////////////",
    "r4z/////////////v4yO////////////j4kZhP/////////////////////////PToKJjv//////////////////////////////",
    "/////////8+JGYT/////////////////////////z0yBh47////////////////////////////////////////viRmE////////",
    "/////////////////89LhIz/////////////////////////////////////////j4kZhP/////////////////////////PSof/",
    "////////////////////////////////////////r4kZhP/////////////////////////PSIGK////////////////////////",
    "/////////////////7+JGYT/////////////////////////z0eCjP/////////////////////////////////////////PiRmE",
    "/////////////////////////89Gg43/////////////////////////////////////////34kZhP//////////////////////",
    "///PRYOO/////////////////////////////////////////++JGYT/////////////////////////z0SDjv//z4uGi///34uF",
    "9vb2h/+fjKaIjf//n4v29vb29vaWi/+fiJaHi///n4729vb29raI/5+L5oMZgvb29vb29eX29vb29vb2po7/j432po7/j472lkOC",
    "jf//v4qDAYj//9+OiBeB/5+JA4GH//+PiDGI/5+DA4SN//+NK4L/n4dKgYSGh+iHhYM7jf+PjAqN/4+NTIGM//+vioMDiP///4yC",
    "FYL/n4oFhI7/74kxiP+fhASBi//vjYEogYSJ/5+IR4SJjf/fjoyHgjWDh47/j4wJgY7/j41Mi///n4yEBYj///+PjYIUgv+figaD",
    "jf/fiTGI/5+DBor/342BJYGEiY3/v4hFhYz//7+OiYMwg4eM/7+MCYGO/4+NS4j//4+OhweI////n42BE4L/n4oHg47/z4kxiP+f",
    "gweL/8+NgSOEiI3/74hDgov///+PiIErgoeM/++MCYGO/4+NSoX//4+LggiBhYiLjv//74oTgv+figiE/8+JMYj/n4MHgY3/v42B",
    "IIKHjP//n4gphP2diAyEjv///6+MgyeBhYv//5+MCYGO/4+NSYKO//+HDoGEiIz//8+GEoL/n4oJiP+/iTGI/5+DCIP/v42BHoSK",
    "jv//v4gphf+fjAuDjv///8+OhCSCiI3//7+MCYGO/4+NSYv/746FE4KHi///n46CEYL/n4oKjP+viTGI/5+DCYj/r42BG4GGi///",
    "74gphf+fjoEJgY3/////hSGEiv//74wJgY7/j41Ih//vjYMXg4iO//+JEYL/n4oKhf+viTGI/5+DCYGN/5+NgRmBh43///+PiCmF",
    "/6+DCYj/////n4QehYv///+PjAmBjv+PjUeCjv/fjIIagYeO/++CEIL/n4oLjf+fiTGI/5+DCoj/n42BF4GHjf///6+IKYT/r4UI",
    "go7/////n46DG4WM////r4wJgY7/j41Hiv/fjIEdgYn/34kDgtOBBIL/n4oLiP+fiRqChYfIh4aFg4EJiP+fgwqD/5+NgRWBh43/",
    "///PiCmCjv+fiAiJ/////7+MgRiFjP///8+MCYGO/4+NRoT/342CIIb/z46Bg4mNjt+OioQCgv+figuF/5+JF4KIjP+/jYqGgQaI",
    "/5+DCoGO/4+NgRSGjf///++IKo3/n4sHgY7/////z4kWhIv////vjAmBjv+PjUaM/8+OgyKF/8+N/8+KggCC/5+KC4X/n4kVhIr/",
    "/5+OiYIEiP+fgwqBjf+PjYEShIv/////j4gqi/+fjQeF//+MiYaHi///n4QTgon/////j4wJgY7/j41Fhf/fhCSH////r42Dgf+f",
    "iguF/5+JE4OK///fjocDiP+fgwqBjf+PjYEQgon/////r4gqif+vggaJ/9+JhASCiP//jBKHjv////+fjAmBjv+PjUWM/8+HJoz/",
    "//+vjoeO/4+KC4X/n4kSiI7///+Pi4IBiP+fgwqBjf+PjYEPho7///+Niv+fiCqG/6+EBoz/v4yDCIOL/++FD4SM////joqO/4+M",
    "CYGO/4+NRIX/z4onhP/////viguF/5+JEIKM////v46EAIj/n4MKgY3/j42BDYOL////jIaBg/+fiCqE/6+HBo3/r4yBC4n/34wN",
    "gYn///+NiIIAjf+PjAmBjv+PjUSL/7+OgSiL/////9+KC4X/n4kPg47////fjoOH/5+DCoGN/4+NgQyH////i4UChP+fiCqCjv+f",
    "igaN/5+Ogw2I/9+EC4WN///vjIaBAYGN/4+MCYGO/4+NQ4P/z4Uphf/////figuF/5+JDoOO/////42L/5+DCoGN/4+NgQqDjP//",
    "74qEBIT/n4grjf+fjAaN/5+JD4r/z4oJgYn//++MhQSBjf+PjAmBjv+PjUOI/7+LKoGO/////8+KC4X/n4kNgY3//////8+DCoGN",
    "/4+NgQmGjv//34qDBoT/n4gri/+fjoEFjf+fhQ+Bjf+/joEHhI3//9+LhQaBjf+PjAmBjv+PjUON/7+DK4r/////z4oLhf+fiQ2J",
    "///////fgwqBjf+PjYEHgYr//9+JgwiE/5+IK4j/r4QFjf+fiRCD/8+FBof//9+LhQiBjf+PjAmBjv+PjUKD/7+JLIb/////z4oL",
    "hf+fiQyE///////vgwqBjf+PjYEGhI3//8+KgwqE/5+IK4b/r4cFjP+fjoIQif+/iQSCi///z4yFCoGN/4+MCYGO/4+NQof/v4Ms",
    "g//////PiguF/5+JDIz//4+MiYeKjv///4+DCoGN/4+NgQWBjv//v4uEDIT/n4grg/+vigWL/6+JEIGO/6+NBIr//7+NhgyBjf+P",
    "jAmBjv+PjUKL/6+LHIaHhoeGDI3/34uEif//r4oLhf+fiQuE//+KgwOCh47//++DCoGN/4+NgQWBjf//n4yFDoT/n4grgY7/n40F",
    "if+vixGI/7+CA4r//5+OiIENgY3/j4wJgY7/j41BgY7/r4UahYzPhAqCjv/PiQKG//+figuF/5+JC4v/342EB4KL///fgwqBjf+P",
    "jYEFgY3//4+Ngw+E/5+ILIz/r4MEhv+vixGCjv+vhAOK//+PjoYPgY3/j4wJgY7/j41Bg/+vjoEYhIvvjAqI/8+KBIb//4+KC4X/",
    "n4kKgo7/z4yCCoj//8+DCoGN/4+NgQWBjv//n46Jgw2E/5+ILIr/r4YEgv+vixKK/6+GA4r//6+LhQ2Bjf+PjAmBjv+PjUGG/6+L",
    "F4GK/5+FCIGO/7+NgQWH//+KC4X/n4kKhv/PjIEMh///v4MKgY3/j42BBo3//8+JgguE/5+ILIf/r4oFjP+fjBKF/6+IA4n//8+L",
    "hAuBjf+PjAmBjv+PjUGJ/6+HF4P/r42BB4n/z4QHiv/viguF/5+JCor/v42BDoj//6+DCoGN/4+NgQaF///fjoiBCYT/n4gshP+v",
    "jQWH/4+MhBKCjv+figOCjv//34qDCYGN/4+MCYGO/4+NQYr/r4MXg/+/hwaD/8+JCIGN/9+KC4X/n4kKjP+/gxCJ//+fgwqBjf+P",
    "jYEHiv//742GCIT/n4gsgY7/r4MEgY7fjYYVjP+fiwSG///vjoiBB4GN/4+MCYGO/4+NQYz/n46BF4P/v46CBYz/v42BCYT/34oL",
    "hf+fiQmBjv+viBKL//+PgwqBjf+PjYEHgo7///+LggaE/5+ILYv/r4YFiL+OiIEWif+fjAWM////jYUGgY3/j4wJgY7/j41Bjf+f",
    "jBiD/8+LBIj/z4YLiP/PiguF/5+JCYP/r46BEoGN//+DCoGN/4+NgQiH////j46HBYT/n4gth/+vigWBhZSFghiG/5+MBYP///+f",
    "ioEEgY3/j4wJgY7/j41Bjv+fiRmM/8+HAoX/z40Njf+/iguF/5+JCYT/r4kUg///gwqBjf+PjYEJjP///5+LggOE/5+ILYP/r46B",
    "I4X/n4wGif///5+NhQOBjf+PjAmBjv+PjUGO/5+HGYT/34UAhf/fhg2E/7+KC4X/n4kJhP+vhBWI/++DCoGN/4+NgQmE////r46F",
    "AoT/n4gtgY3/r4Qjg/+fjAaBjv///6+IAoGN/4+MCYGO/4+NQY7/n4Uaiv/fi//fjYEOiv+viguF/5+JCYX/n46BFo3/34MKgY3/",
    "j42BCoaIiYuN////iAGE/5+ILor/r4gjgv+fjAeEiImKjI7//++LgQCBjf+PjAmBjv+PjUGO/5+EGoKO////v4cPgv+viguF/5+J",
    "CYX/n4sXhf/fgwqBjf+PjYEPgoWJjf//z4oAg/+fiC6F/6+NI4P/n4wMgYSIjP//z42CAI7/j4wJgY7/j41Bjv+fgxuH////r46B",
    "EIn/n4oLhf+fiQmF/5+NGIv/z4MKgY3/j42BEoGFi///v4uF/5+ILoKO/6+EIoT/n4wQhIqO//+vjoSN/4+MCYGO/4+NQY7/n4Ic",
    "jP///5+GEYP/n4oLhf+fiQmF/6+DF4X/z4MKgY3/j42BFYSL//+vjv+fiC+L/6+KIob/n4wSgon//6+e/4+MCYGO/4+NQY7/j46B",
    "HIKO////ixKC/5+KC4X/n4kJhf+vhxiM/7+DCoGN/4+NgReFjf///7+IL4f/r46CIYj/n4wUg4v///+/jAmBjv+PjUGO/5+CHYX/",
    "/++OghKC/5+KC4X/n4kJhf+vjYEXhv+/gwqBjf+PjYEYgYn///+viC+D/7+IIYv/n4sWho7///+fjAmBjv+PjUGN/5+DHof//9+E",
    "E4L/n4oLhf+fiQmE/7+HF4GO/6+DCoGN/4+NgRqFjf///4+IMIz/r46BH4GO/5+KF4KL////j4wJgY7/j41Bjf+fhh+I//+/hhSC",
    "/5+KC4X/n4kJg/+/joMXif+vgwqBjf+PjYEbgov///+IMIj/v4cfhf+viRmI////jAmBjv+PjUGM/5+JIIj//5+GFYL/n4oLhf+f",
    "iQmBjv+/jYEWhP+vgwqBjf+PjYEdif//74gwg/+/joEeiv+vhxqG///vjAmBjv+PjUGL/5+MIYWO/9+OhRaC/5+KC4X/n4kKjP/P",
    "jIEVgY3/n4MKgY3/j42BHoj//9+IMYz/v4gdgY7/r4UbhY7//8+MCYGO/4+NQYr/n46BIYKJjv+fjoqCF4L/n4oLhf+fiQqI/8+O",
    "gRaK/5+DCoGN/4+NgR+H///PiDGH/7+OghyI/7+CHISO//+/jAmBjv+PjUGI/6+FI4KGituKhoIZgv+figuF/5+JCoP/z46BFoj/",
    "n4MKgY3/j42BIIb//7+IMYL/z4kbgY7/r40eg47//6+MCYGO/4+NQYb/r4lJgv+figuF/5+JC4v/v46BFoj/n4MKgY3/j42BIYb/",
    "/6+IMov/z4Qaif+/ih+Djf//n4wJgY7/j41BhP+vjUmC/5+KC4X/n4kLhP+/joEWiP+fgwqBjf+PjYEihv//n4gyhf/PjYEYhP/P",
    "hiCDjv//j4wJgY7/j41Bgo7/r4NIgv+figuF/5+JDIr/r4gXiP+fgwqBjf+PjYEjhv//j4gzjP/PixeCjv+/joIhg47//4wJgY7/",
    "j41Cjf+viEiC/5+KC4X/n4kMgY3/j4oYiP+fgwqBjf+PjYEkh///iDOG/9+KFYGM/8+KI4OO/++MCYGO/4+NQor/r41Igv+figuF",
    "/5+JDYOO74yBGIj/n4MKgY3/j42BJYj/74g0jP/fjIISgoz/34Ukhf/vjAmBjv+PjUKH/7+FR4L/n4oLhf+fiQ6Ejs+NghmI/5+D",
    "CoGN/4+NgQyBhorci4mEDYr/34g0hP/vjocQhI3/340NhYmL3ImFgQyG/9+MCYGO/4+NQoP/v4tHgv+figuF/5+JD4OMvYMaiP+f",
    "gwqBjf+PjYELho7/r4uCC4GN/8+INYr//4yFDIKI//+FC4SM/6+NhAyJ/8+MCYGO/4+NQoGO/7+ERoL/n4oLhf+fiRGhHIj/n4MK",
    "gY3/j42BCoj/342CC4OO/7+INYGN//+PjIeCB4OJjv//jAuF/++EDIz/v4wJgY7/j41Div+/jYFFgv+figuF/5+JMYj/n4MKgY3/",
    "j42BCYX//4sMh/+/iDaDjv//r4yJhpSHiY3//6+ECoGO/++OgguD/7+MCYGO/4+NQ4X/z4kJgryKgjSC/5+KC4X/n4kxiP+fgwqB",
    "jf+PjYEJi///j4QMjP+viDeE///////PiAuH//+PiAyI/6+MCYGO/4+NQ4GN/8+GB4GMz42EM4L/n4oLhf+fiTGI/5+DCoGN/4+N",
    "gQiBjv//j4kMg/+viDiEjv//////n4wMi///j40MgY3/n4wJgY7/j41EiP/fhQaK/4gygv+figuF/5+JMYj/n4MKgY3/j42BCIP/",
    "/5+LDYv/n4g5g43//////46CDI3//4+OggyG/5+MCYGO/4+NRIL/74iBAoGK/5+MgzCC/5+KC4X/n4kxiP+fgwqBjf+PjYEIhP//",
    "n4wNhf+fiDqCjP/////fjoMMgY7//5+CDIGO/4+MCYGO/4+NRYn/742HhIeN/7+KMIL/n4oLhf+fiTGI/5+DCoGN/4+NgQiE//+f",
    "jA2E/5+IPIn/////v46DDYGO//+fggyBjf+PjAmBjv+PjUWCjv///++JMIL/n4oLhf+fiTGI/5+DCoGN/4+NgQiE//+fjA2E/5+I",
    "PYWN/////4+Ngw6Bjv//n4IMgY3/j4wJgY7/j41GiP///++JMIL/n4oLhf+fiTGI/5+DCoGN/4+NgQiE//+fjA2E/5+IPoGJ////",
    "74mBD4GO//+fggyBjf+PjAmBjv+PjUaBjf///9+KMIL/n4oLhf+fiTGI/5+DCoGN/4+NgQiE//+fjA2E/5+IQISL////r4yFEYGO",
    "//+fggyBjf+PjAmBjv+PjUeE////34cwgv+figuF/5+JMYj/n4MKgY3/j42BCIP//5+MDYT/n4hChIqO///fjIaBE43//5+CDIGN",
    "/4+MCYGO/4+NSIb///+/jYEwgv+figuF/5+JMYj/n4MKgY3/j42BCIL//5+KDYT/n4hEgoaKjf/vjoyIhBaM//+PjoEMgY3/j4wJ",
    "gY7/j41JiP///6+EMYL/n4oLhf+fiTGI/5+DCoGN/4+NgQmM//+Phg2E/5+ISIKEhoj5iIaEghmI//+Piw2Bjf+PjAmBjv+PjUqH",
    "////j4Yygv+figuF/5+JMYj/n4MKgY3/j42BCYb//46BDYT/n4hygv//j4QNgY3/j4wJgY7/j41LhY7//9+GM4L/n4oLhf+fiTGI",
    "/5+DCoGN/4+NgQqM/++GDoT/n4hziP/vig6Bjf+PjAmBjv+PjUyCif//r4yENIKO/4+KC4X/n4kxiP+fgwqBjf+PjYEKgo3/z4cP",
    "hP+fiHSL/8+KgQ6Bjf+PjAmBjf+PjU6CiIz/z46LhjaC/5+KC4X/n4kxiP+fgwqBjv+PjoELgomN/46LhBCE/5+IdYeM/46MhhCB",
    "jv+PjAmBjv+PjlGDhoiau5qIhoI4gYrriouHC4P7iouGMYj/n4MKgYn7i4kOgYPVhIISg/uKi4V3g+WDE4nriouICYGK+4uJf39/",
    "f39/f39/f39/f39/f39/f39/f39/f39/f39/f38l",
    0
};

// decode one embedded Bangla bitmap into an alpha texture (white letters, colour set by glColor)
static int b64val(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}
static void makeBanglaTexture(GLuint tex, const char* const* lines)
{
    const int TW = 512, TH = 128;
    static unsigned char px[TW * TH * 4];
    std::vector<unsigned char> rle;
    unsigned acc = 0;
    int bits = 0;
    for (int l = 0; lines[l]; l++)
        for (const char* c = lines[l]; *c; c++)
        {
            int v = b64val(*c);
            if (v < 0) continue;                       // '=' padding
            acc = ((acc << 6) | (unsigned)v) & 0xFFFFu;
            bits += 6;
            if (bits >= 8)
            {
                bits -= 8;
                rle.push_back((unsigned char)((acc >> bits) & 0xFF));
            }
        }
    int n = 0;
    for (size_t i = 0; i < rle.size() && n < TW * TH; i++)
    {
        int b = rle[i], val, run;
        if (b < 128)
        {
            val = 0;
            run = b + 1;
        }
        else
        {
            val = b & 15;
            run = ((b >> 4) & 7) + 1;
        }
        for (int r = 0; r < run && n < TW * TH; r++, n++)
        {
            // the bitmap is stored top row first; GL wants the bottom row first
            int x = n % TW, y = TH - 1 - n / TW, o = (y * TW + x) * 4;
            px[o] = px[o + 1] = px[o + 2] = 255;
            px[o + 3] = (unsigned char)(val * 17);
        }
    }
    for (; n < TW * TH; n++)
    {
        int x = n % TW, y = TH - 1 - n / TW, o = (y * TW + x) * 4;
        px[o] = px[o + 1] = px[o + 2] = 255;
        px[o + 3] = 0;
    }
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    gluBuild2DMipmaps(GL_TEXTURE_2D, GL_RGBA, TW, TH, GL_RGBA, GL_UNSIGNED_BYTE, px);
}
// a textured quad of Bangla text, centred on (0,0) in its own x-y plane, facing +z
static void banglaQuad(GLuint tex, float w, float h)
{
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, tex);
    glEnable(GL_ALPHA_TEST);
    glAlphaFunc(GL_GREATER, 0.35f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glNormal3f(0, 0, 1);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0);
    glVertex3f(-w * 0.5f, -h * 0.5f, 0);
    glTexCoord2f(1, 0);
    glVertex3f(w * 0.5f, -h * 0.5f, 0);
    glTexCoord2f(1, 1);
    glVertex3f(w * 0.5f, h * 0.5f, 0);
    glTexCoord2f(0, 1);
    glVertex3f(-w * 0.5f, h * 0.5f, 0);
    glEnd();
    glDisable(GL_BLEND);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_TEXTURE_2D);
}

// ------------------------------------------------------------------ chars (sandbar meshes) and ghat signboards
static void buildChars()
{
    for (int i = 0; i < NUM_CHAR; i++)
    {
        const Char& c = chars[i];
        float cr = cosf(c.rot), sr = sinf(c.rot);
        const int NA = 60, NB = 26;
        dlChar[i] = glGenLists(1);
        glNewList(dlChar[i], GL_COMPILE);
        for (int bj = 0; bj < NB; bj++)
        {
            glBegin(GL_QUAD_STRIP);
            for (int ai = 0; ai <= NA; ai++)
                for (int q = 0; q < 2; q++)
                {
                    float a = (-1.25f + 2.5f * ai / NA) * c.rx, b = (-1.25f + 2.5f * (bj + q) / NB) * c.rz;
                    float dx = a * cr - b * sr, dz = a * sr + b * cr;
                    float wx = c.x + dx, wz = c.z + dz;
                    float hgt = charH(i, wx, wz);
                    float nx = -(charH(i, wx + 2.0f, wz) - charH(i, wx - 2.0f, wz)) / 4.0f;
                    float nz = -(charH(i, wx, wz + 2.0f) - charH(i, wx, wz - 2.0f)) / 4.0f;
                    V3 n = norm(mk(nx, 1.0f, nz));
                    float nn = vnoise(wx * 0.05f, wz * 0.05f);
                    float wet = smooth(-0.6f, 0.4f, hgt);
                    float r = mixf(0.40f, 0.80f, wet), g = mixf(0.34f, 0.73f, wet), bl = mixf(0.24f, 0.55f, wet);
                    float grass = smooth(0.35f, 0.6f, hgt) * smooth(0.45f, 0.65f, nn);
                    r = mixf(r, 0.42f, grass);
                    g = mixf(g, 0.55f, grass);
                    bl = mixf(bl, 0.22f, grass);
                    glNormal3f(n.x, n.y, n.z);
                    glColor3f(r * (0.92f + 0.16f * nn), g * (0.92f + 0.16f * nn), bl * (0.92f + 0.16f * nn));
                    glVertex3f(dx, hgt, dz);
                }
            glEnd();
        }
        glEndList();
    }
}
static float strokeW(const char* t)
{
    float w = 0;
    for (; *t; t++) w += glutStrokeWidth(GLUT_STROKE_ROMAN, *t);
    return w;
}
static void strokeText3D(const char* t, float cx, float y, float z, float hgt)
{
    float sc = hgt / 119.05f;
    glPushMatrix();
    glTranslatef(cx - strokeW(t) * sc * 0.5f, y, z);
    glScalef(sc, sc, sc);
    for (; *t; t++) glutStrokeCharacter(GLUT_STROKE_ROMAN, *t);
    glPopMatrix();
}
static void buildSigns()
{
    static const char* en[2] = { "SANDWIP FERRY GHAT", "SITAKUNDA FERRY GHAT" };
    static const char* to[2] = { "SITAKUNDA  4.4 KM  >>>", "SANDWIP  4.4 KM  >>>" };
    for (int i = 0; i < 2; i++)
    {
        dlSign[i] = glGenLists(1);
        glNewList(dlSign[i], GL_COMPILE);
        // two steel poles, a green board with a red frame (board-local: text along +x, facing +z)
        cylY(-9.0f, 0.0f, -0.4f, 0.28f, 0.24f, 15.5f, 0.45f, 0.46f, 0.48f);
        cylY(9.0f, 0.0f, -0.4f, 0.28f, 0.24f, 15.5f, 0.45f, 0.46f, 0.48f);
        box(0, 12.8f, 0, 24.0f, 8.4f, 0.35f, 0.0f, 0.42f, 0.31f);
        box(0, 17.05f, 0.02f, 24.4f, 0.35f, 0.42f, 0.85f, 0.12f, 0.15f);
        box(0, 8.55f, 0.02f, 24.4f, 0.35f, 0.42f, 0.85f, 0.12f, 0.15f);
        box(-12.1f, 12.8f, 0.02f, 0.35f, 8.8f, 0.42f, 0.85f, 0.12f, 0.15f);
        box(12.1f, 12.8f, 0.02f, 0.35f, 8.8f, 0.42f, 0.85f, 0.12f, 0.15f);
        box(0, 10.6f, 0.19f, 22.0f, 0.06f, 0.02f, 0.95f, 0.95f, 0.95f);   // rule under the Bangla name
        // the lettering is lit from within (unlit white), so it reads at night as well
        glDisable(GL_LIGHTING);
        glPushMatrix();
        glTranslatef(0, 13.85f, 0.2f);
        glColor3f(1.0f, 1.0f, 1.0f);
        banglaQuad(texBN[1 + i], 19.0f, 4.75f);
        glPopMatrix();
        glLineWidth(3.0f);
        glColor3f(1.0f, 1.0f, 1.0f);
        strokeText3D(en[i], 0, 9.45f, 0.2f, 0.95f);
        glLineWidth(2.0f);
        glColor3f(1.0f, 0.85f, 0.20f);
        strokeText3D(to[i], 0, 8.8f, 0.2f, 0.5f);
        glLineWidth(1.0f);
        glEnable(GL_LIGHTING);
        // the back of the board
        box(0, 12.8f, -0.25f, 24.0f, 8.4f, 0.1f, 0.40f, 0.41f, 0.43f);
        glEndList();
    }
}
static void signPose(int i)
{
    glTranslatef(portWX(i, 12.0f), 2.5f, ports[i].bz + 56.0f);
    glRotatef(ports[i].side > 0 ? -90.0f : 90.0f, 0, 1, 0);
}

// ------------------------------------------------------------------ goat, chickens, seagulls (drawn live)
static void goatGeom(float legPh, float run)
{
    const float BLK[3] = { 0.13f, 0.12f, 0.11f };              // a Black Bengal goat
    glColor3f(BLK[0], BLK[1], BLK[2]);
    ellAt(0, 0.55f, 0, 0.42f, 0.20f, 0.17f, 10, 7);
    for (int k = 0; k < 4; k++)
    {
        float lx = k < 2 ? 0.28f : -0.28f, lz = (k % 2) ? 0.1f : -0.1f;
        float sw = sinf(legPh + (k == 0 || k == 3 ? 0.0f : PI)) * 30.0f * run;
        glPushMatrix();
        glTranslatef(lx, 0.5f, lz);
        glRotatef(sw, 0, 0, 1);
        box(0, -0.25f, 0, 0.06f, 0.5f, 0.06f, BLK[0], BLK[1], BLK[2]);
        box(0, -0.49f, 0, 0.07f, 0.04f, 0.07f, 0.35f, 0.30f, 0.25f);   // hooves
        glPopMatrix();
    }
    glColor3f(BLK[0], BLK[1], BLK[2]);
    glPushMatrix();
    glTranslatef(0.40f, 0.70f, 0);
    glRotatef(-35.0f + sinf(legPh * 2.0f) * 8.0f * run, 0, 0, 1);
    ellAt(0.08f, 0.0f, 0, 0.10f, 0.07f, 0.07f, 8, 6);            // neck
    glPopMatrix();
    ellAt(0.55f, 0.80f, 0, 0.13f, 0.08f, 0.07f, 8, 6);          // head
    ellAt(0.52f, 0.76f, 0.08f, 0.08f, 0.02f, 0.035f, 6, 4);     // floppy ears
    ellAt(0.52f, 0.76f, -0.08f, 0.08f, 0.02f, 0.035f, 6, 4);
    glColor3f(0.20f, 0.19f, 0.18f);
    ellAt(0.62f, 0.70f, 0, 0.02f, 0.05f, 0.02f, 5, 4);          // beard
    glColor3f(0.55f, 0.52f, 0.48f);
    for (int sg = -1; sg <= 1; sg += 2)                          // little horns
    {
        glPushMatrix();
        glTranslatef(0.50f, 0.87f, sg * 0.035f);
        glRotatef(-120.0f, 0, 0, 1);
        glutSolidCone(0.018, 0.10, 5, 1);
        glPopMatrix();
    }
    glColor3f(BLK[0], BLK[1], BLK[2]);
    glPushMatrix();
    glTranslatef(-0.42f, 0.66f, 0);
    glRotatef(55.0f + sinf(legPh * 3.0f) * 25.0f, 0, 0, 1);    // wagging tail
    ellAt(0.05f, 0, 0, 0.06f, 0.02f, 0.02f, 5, 4);
    glPopMatrix();
}
static void chickenCrate()
{
    for (int k = 0; k < 5; k++)                                  // bamboo slats
    {
        box(-0.6f + k * 0.3f, 0.35f, 0.4f, 0.05f, 0.7f, 0.05f, 0.70f, 0.58f, 0.32f);
        box(-0.6f + k * 0.3f, 0.35f, -0.4f, 0.05f, 0.7f, 0.05f, 0.70f, 0.58f, 0.32f);
    }
    box(0, 0.02f, 0, 1.25f, 0.04f, 0.85f, 0.62f, 0.50f, 0.28f);
    box(0, 0.70f, 0, 1.25f, 0.04f, 0.85f, 0.62f, 0.50f, 0.28f);
    for (int k = 0; k < 4; k++)
    {
        float cx = -0.4f + k * 0.27f, cz = (k % 2 ? 0.15f : -0.15f);
        glColor3f(k % 2 ? 0.55f : 0.92f, k % 2 ? 0.30f : 0.90f, k % 2 ? 0.15f : 0.85f);
        ellAt(cx, 0.25f, cz, 0.14f, 0.12f, 0.11f, 7, 5);
        ellAt(cx + 0.12f, 0.40f, cz, 0.06f, 0.06f, 0.05f, 6, 4);
        glColor3f(0.85f, 0.10f, 0.10f);
        ellAt(cx + 0.12f, 0.47f, cz, 0.03f, 0.025f, 0.012f, 5, 3);
    }
}
static void drawGull(const Gull& g)
{
    float yaw = atan2f(g.vz, g.vx), hs = sqrtf(g.vx * g.vx + g.vz * g.vz);
    float pitch = atan2f(g.vy, fmaxf(hs, 0.1f));
    float flap = g.state == 1 ? -15.0f : sinf(simT * (g.state == 3 ? 14.0f : 7.0f) + g.ph) * 32.0f;
    glPushMatrix();
    glTranslatef(g.x, g.y, g.z);
    glRotatef(-yaw * DEG, 0, 1, 0);
    glRotatef(pitch * DEG, 0, 0, 1);
    glScalef(1.4f, 1.4f, 1.4f);
    glColor3f(0.97f, 0.97f, 0.97f);
    ellAt(0, 0, 0, 0.26f, 0.08f, 0.08f, 8, 5);
    ellAt(0.22f, 0.04f, 0, 0.07f, 0.06f, 0.06f, 6, 4);
    glColor3f(1.0f, 0.75f, 0.1f);
    ellAt(0.31f, 0.03f, 0, 0.05f, 0.015f, 0.015f, 5, 3);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        glPushMatrix();
        glRotatef(sg * flap, 1, 0, 0);
        glNormal3f(0, 1, 0);
        glBegin(GL_QUADS);
        glColor3f(0.70f, 0.72f, 0.75f);
        glVertex3f(0.08f, 0.02f, 0);
        glVertex3f(-0.10f, 0.02f, 0);
        glVertex3f(-0.12f, 0.02f, sg * 0.42f);
        glVertex3f(0.04f, 0.02f, sg * 0.42f);
        glColor3f(0.15f, 0.15f, 0.17f);
        glVertex3f(0.04f, 0.02f, sg * 0.42f);
        glVertex3f(-0.12f, 0.02f, sg * 0.42f);
        glVertex3f(-0.16f, 0.02f, sg * 0.62f);
        glVertex3f(-0.04f, 0.02f, sg * 0.62f);
        glEnd();
        glPopMatrix();
    }
    glPopMatrix();
}

// ------------------------------------------------------------------ procedural textures
static void makeTextures()
{
    const int N = 256;
    static unsigned char img[N * N * 4];
    const float cover[5] = { 0.35f, 0.50f, 0.88f, 1.0f, 1.0f };
    glGenTextures(5, texCloud);
    for (int t = 0; t < 5; t++)
    {
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
            {
                float n = 0, a = 0.5f, nn = 0;
                for (int o = 0; o < 5; o++)
                {
                    int P = 4 << o;
                    float sx = t == 1 ? 0.5f : 1.0f;                       // sunset: stretched stratocumulus
                    n += a * vnoiseP(x * P * sx / (float)N + t * 3.0f, y * P / (float)N, (int)(P * sx) > 0 ? (int)(P * sx) : 1);
                    nn += a;
                    a *= 0.5f;
                }
                n /= nn;
                float c = cover[t];
                float al = smooth(1.0f - c - 0.08f, 1.0f - c + 0.30f, n);
                if (t >= 2) al = fmaxf(al, c * 0.75f);
                float shade = 1.0f - 0.45f * smooth(0.45f, 0.95f, n);
                int o = (y * N + x) * 4;
                img[o] = img[o + 1] = img[o + 2] = (unsigned char)(255 * shade);
                img[o + 3] = (unsigned char)(255 * clampf(al, 0, 1));
            }
        glBindTexture(GL_TEXTURE_2D, texCloud[t]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, N, N, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
    }
    // soft round sprite (smoke, glows)
    const int S = 64;
    static unsigned char spr[S * S * 4];
    for (int y = 0; y < S; y++)
        for (int x = 0; x < S; x++)
        {
            float fx = (x + 0.5f) / S * 2 - 1, fy = (y + 0.5f) / S * 2 - 1;
            float r2 = fx * fx + fy * fy;
            float a = expf(-r2 * 3.2f) * (1.0f - smooth(0.8f, 1.0f, sqrtf(r2)));
            int o = (y * S + x) * 4;
            spr[o] = spr[o + 1] = spr[o + 2] = 255;
            spr[o + 3] = (unsigned char)(255 * clampf(a, 0, 1));
        }
    glGenTextures(1, &texSoft);
    glBindTexture(GL_TEXTURE_2D, texSoft);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, S, S, 0, GL_RGBA, GL_UNSIGNED_BYTE, spr);
    // foam patch: soft blob broken up by noise
    for (int y = 0; y < S; y++)
        for (int x = 0; x < S; x++)
        {
            float fx = (x + 0.5f) / S * 2 - 1, fy = (y + 0.5f) / S * 2 - 1;
            float r = sqrtf(fx * fx + fy * fy);
            float n = vnoise(x * 0.25f, y * 0.25f) * 0.6f + vnoise(x * 0.6f + 9, y * 0.6f) * 0.4f;
            float a = (1.0f - smooth(0.35f, 1.0f, r)) * smooth(0.30f, 0.70f, n + 0.25f * (1 - r));
            int o = (y * S + x) * 4;
            spr[o] = spr[o + 1] = spr[o + 2] = 255;
            spr[o + 3] = (unsigned char)(255 * clampf(a, 0, 1));
        }
    glGenTextures(1, &texFoam);
    glBindTexture(GL_TEXTURE_2D, texFoam);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, S, S, 0, GL_RGBA, GL_UNSIGNED_BYTE, spr);
    glGenTextures(4, texBN);
    makeBanglaTexture(texBN[0], BN_NAME);
    makeBanglaTexture(texBN[1], BN_SANDWIP);
    makeBanglaTexture(texBN[2], BN_SITAKUNDA);
    makeBanglaTexture(texBN[3], BN_RIVAL);
}

// ------------------------------------------------------------------ optional OBJ model (scaled to 42 m)
static bool loadObj(const char* fn)
{
    FILE* f = fopen(fn, "r");
    if (!f) return false;
    std::vector<V3> v, vn;
    struct Face
    {
        std::vector<int> a, n;
    };
    std::vector<Face> faces;
    char line[1024];
    while (fgets(line, sizeof(line), f))
    {
        if (line[0] == 'v' && line[1] == ' ')
        {
            V3 p = { 0, 0, 0 };
            sscanf(line + 2, "%f %f %f", &p.x, &p.y, &p.z);
            v.push_back(p);
        }
        else if (line[0] == 'v' && line[1] == 'n')
        {
            V3 p = { 0, 1, 0 };
            sscanf(line + 3, "%f %f %f", &p.x, &p.y, &p.z);
            vn.push_back(p);
        }
        else if (line[0] == 'f' && line[1] == ' ')
        {
            Face fc;
            char* tok = strtok(line + 2, " \t\r\n");
            while (tok)
            {
                int a = 0, b = 0, c = 0;
                if (sscanf(tok, "%d/%d/%d", &a, &b, &c) == 3) {}
                else if (sscanf(tok, "%d//%d", &a, &c) == 2) {}
                else if (sscanf(tok, "%d/%d", &a, &b) == 2)
                {
                    c = 0;
                }
                else
                {
                    sscanf(tok, "%d", &a);
                    c = 0;
                }
                if (a < 0) a = (int)v.size() + a + 1;
                if (c < 0) c = (int)vn.size() + c + 1;
                fc.a.push_back(a - 1);
                fc.n.push_back(c - 1);
                tok = strtok(NULL, " \t\r\n");
            }
            if (fc.a.size() >= 3) faces.push_back(fc);
        }
    }
    fclose(f);
    if (v.empty() || faces.empty()) return false;
    V3 mn = v[0], mx = v[0];
    for (size_t i = 0; i < v.size(); i++)
    {
        mn.x = fminf(mn.x, v[i].x);
        mn.y = fminf(mn.y, v[i].y);
        mn.z = fminf(mn.z, v[i].z);
        mx.x = fmaxf(mx.x, v[i].x);
        mx.y = fmaxf(mx.y, v[i].y);
        mx.z = fmaxf(mx.z, v[i].z);
    }
    float ext = fmaxf(mx.x - mn.x, mx.z - mn.z);
    if (ext < 1e-5f) return false;
    float sc = 2.0f * HL / ext, cx = (mn.x + mx.x) * 0.5f, cz = (mn.z + mx.z) * 0.5f;
    dlObj = glGenLists(1);
    glNewList(dlObj, GL_COMPILE);
    glColor3f(0.85f, 0.86f, 0.9f);
    glBegin(GL_TRIANGLES);
    for (size_t k = 0; k < faces.size(); k++)
    {
        Face& fc = faces[k];
        for (size_t t = 1; t + 1 < fc.a.size(); t++)
        {
            int id[3] = { 0, (int)t, (int)t + 1 };
            V3 p[3];
            bool ok = true;
            for (int q = 0; q < 3; q++)
            {
                int vi = fc.a[id[q]];
                if (vi < 0 || vi >= (int)v.size())
                {
                    ok = false;
                    break;
                }
                p[q] = mk((v[vi].x - cx) * sc, (v[vi].y - mn.y) * sc - DRAFT, (v[vi].z - cz) * sc);
            }
            if (!ok) continue;
            V3 fn2 = norm(cross(sub(p[1], p[0]), sub(p[2], p[0])));
            for (int q = 0; q < 3; q++)
            {
                int ni = fc.n[id[q]];
                if (ni >= 0 && ni < (int)vn.size()) glNormal3f(vn[ni].x, vn[ni].y, vn[ni].z);
                else glNormal3f(fn2.x, fn2.y, fn2.z);
                glVertex3f(p[q].x, p[q].y, p[q].z);
            }
        }
    }
    glEnd();
    glEndList();
    return true;
}

// =============================================================================
//  SIMULATION
// =============================================================================
static float ferryAwLat = 0.0f, sprayAcc = 0.0f, sprayPrevRel = 0.0f;
static std::vector<V3> bolt2;

static void initShips()
{
    Ship s;
    memset(&s, 0, sizeof(s));
    s.type = 0;
    s.x = 200.0f;
    s.z = 900.0f;
    s.a = -PI / 2;
    s.cruise = s.spd = 6.5f;
    s.len = 160.0f;
    s.beam = 25.0f;
    s.turn = 0.02f;
    s.path = pathNB;
    s.np = 2;
    s.wp = 1;
    s.loop = false;
    ships[0] = s;
    s.type = 1;
    s.x = -220.0f;
    s.z = -700.0f;
    s.a = PI / 2;
    s.cruise = s.spd = 7.5f;
    s.len = 180.0f;
    s.beam = 30.0f;
    s.turn = 0.02f;
    s.path = pathSB;
    s.np = 2;
    s.wp = 1;
    s.loop = false;
    ships[1] = s;
    s.type = 2;
    s.x = pathYacht[0].x;
    s.z = pathYacht[0].z;
    s.a = 0.6f;
    s.cruise = s.spd = 3.2f;
    s.len = 12.0f;
    s.beam = 3.8f;
    s.turn = 0.15f;
    s.path = pathYacht;
    s.np = 4;
    s.wp = 1;
    s.loop = true;
    ships[2] = s;
    s.type = 3;
    s.x = pathTrawl[0].x;
    s.z = pathTrawl[0].z;
    s.a = 0.0f;
    s.cruise = s.spd = 4.0f;
    s.len = 22.0f;
    s.beam = 6.8f;
    s.turn = 0.08f;
    s.path = pathTrawl;
    s.np = 5;
    s.wp = 1;
    s.loop = true;
    ships[3] = s;
    // local boats
    const WP* lp[4] = { pathBdA, pathBdB, pathNouka, pathSpeed };
    const int lt[4] = { 4, 4, 5, 6 };
    const float lsp[4] = { 3.6f, 3.2f, 1.8f, 12.0f }, llen[4] = { 18.0f, 18.0f, 11.0f, 7.0f }, lbeam[4] = { 5.0f, 5.0f, 2.6f, 2.4f };
    const float ltr[4] = { 0.10f, 0.10f, 0.12f, 0.60f };
    for (int k = 0; k < 4; k++)
    {
        s.type = lt[k];
        s.x = lp[k][0].x;
        s.z = lp[k][0].z;
        s.a = atan2f(lp[k][1].z - s.z, lp[k][1].x - s.x);
        s.cruise = s.spd = lsp[k];
        s.len = llen[k];
        s.beam = lbeam[k];
        s.turn = ltr[k];
        s.path = lp[k];
        s.np = 4;
        s.wp = 1;
        s.loop = true;
        ships[4 + k] = s;
    }
    s.type = 7;                                // MV SONAR TORI, starting mid-strait heading east
    s.wp = 7;
    s.x = pathRival[6].x;
    s.z = pathRival[6].z;
    s.a = atan2f(pathRival[7].z - s.z, pathRival[7].x - s.x);
    s.cruise = s.spd = 6.5f;
    s.len = 2.0f * HL;
    s.beam = 2.0f * BH;
    s.turn = 0.12f;
    s.path = pathRival;
    s.np = 21;
    s.loop = true;
    ships[8] = s;
}

static void initGulls()
{
    for (int i = 0; i < NUM_GULLS; i++)
    {
        Gull& g = gulls[i];
        memset(&g, 0, sizeof(g));
        g.ang = i * TWO_PI / NUM_GULLS;
        g.rad = 22.0f + hash2(i, 401) * 22.0f;
        g.hgt = 16.0f + hash2(i, 402) * 12.0f;
        g.ph = hash2(i, 403) * TWO_PI;
        g.x = F.x + cosf(g.ang) * g.rad;
        g.y = g.hgt;
        g.z = F.z + sinf(g.ang) * g.rad;
    }
}

static void resetGame()
{
    memset(&F, 0, sizeof(F));
    curPort = 0;
    destPort = 1;
    awayPort = -1;
    F.x = berthX(0);
    F.z = berthZ(0);
    F.a = berthHdg(0);
    F.ramp = 1.0f;
    phase = 1;
    stage = 1;
    waitQ[0] = 70;
    waitQ[1] = 60;
    onBoard = 0;
    delivered = 0;
    collisions = 0;
    trips = 0;
    arrAcc[0] = arrAcc[1] = 0;
    flowAcc = 0;
    comfort = 100;
    tripT = 0;
    coolT = 0;
    lastTrip = 0;
    wakeDist = 0;
    smokeAcc = 0;
    sprayAcc = 0;
    parts.clear();
    foam.clear();
    camInit = false;
    orbitYaw = 0.0f;
    orbitPitch = 0.20f;
    camDist = 105.0f;
    bridgeYaw = 0.0f;
    bridgePitch = -0.04f;
    initShips();
    initGulls();
    hullDamage = 0.0f;
    breachWarned = false;
    scrapes.clear();
    propFoulT = 0.0f;
    netHits = 0;
    for (int i = 0; i < NUM_NETS; i++) nets[i].torn = false;
    goatOn = goatLoose = chickensOn = false;
    sickWarned = shallowWarned = false;
    lateState = 0;
    lateUsedThisTrip = kalUsedThisTrip = false;
    if (kalPhase == 2) wxTarget = kalPrevWx;
    kalPhase = 0;
    setMsg("Welcome aboard the MV CR-ER DOA, Captain. Boarding at Sandwip Ghat - press E to cast off. Destination: Sitakunda Ghat, 4.4 km across the strait.");
}

// ------------------------------------------------------------------ collision geometry
static const float hullPts[9][2] =
{
    { HL, 0.0f }, { 0.62f * HL, 0.85f * BH }, { 0.62f * HL, -0.85f * BH }, { 0.1f * HL, BH }, { 0.1f * HL, -BH },
    { -0.6f * HL, 0.97f * BH }, { -0.6f * HL, -0.97f * BH }, { -HL, 0.8f * BH }, { -HL, -0.8f * BH }
};
// 0 none, 1 breakwater, 2 quay, 3 shore, 4 island, 5 buoy, 6 vessel, 7 chart edge, 8 char (sandbar)
static int pointHit(float x, float z)
{
    if (fabsf(z) > WORLD_Z) return 7;
    for (int i = 0; i < NUM_CHAR; i++)
    {
        if (fabsf(x - chars[i].x) > chars[i].rx * 1.4f || fabsf(z - chars[i].z) > chars[i].rx * 1.4f) continue;
        if (charH(i, x, z) - tideLevel > -DRAFT + 0.3f) return 8;
    }
    for (int i = 0; i < 2; i++)
    {
        float lx = portLX(i, x);
        if (lx < -260.0f) continue;
        float lz = portLZ(i, z), az = fabsf(lz);
        const float hw = 0.5f * (BW_CREST + (BW_BASE - BW_CREST) * (BW_TOP + DRAFT) / (BW_TOP - BW_BOT));
        float dxs = lx < -BW_LEN ? lx + BW_LEN : (lx > 0.0f ? lx : 0.0f);
        if (sq(dxs) + sq(az - BW_Z) < hw * hw) return 1;
        if (lx > QFACE && az < BW_Z) return 2;
        if (lx > -110.0f && portTerrainH(i, lx, lz) > -DRAFT + 0.3f) return 3;
    }
    for (int i = 0; i < NUM_ISL; i++)
    {
        float dx = x - isl[i].x, dz = z - isl[i].z;
        if (dx * dx + dz * dz > sq(isl[i].r * 1.45f)) continue;
        if (islandH(i, dx, dz) > -DRAFT + 0.3f) return 4;
    }
    for (size_t b = 0; b < buoys.size(); b++)
        if (sq(x - buoys[b].x) + sq(z - buoys[b].z) < 2.2f * 2.2f) return 5;
    return 0;
}
// echo sounder: depth of water under a point (open strait ~16-20 m)
static float waterDepth(float x, float z)
{
    float bed = -16.0f - 4.0f * vnoise(x * 0.002f, z * 0.002f);
    for (int i = 0; i < 2; i++)
    {
        float lx = portLX(i, x);
        if (lx > -320.0f) bed = fmaxf(bed, portTerrainH(i, lx, portLZ(i, z)));
    }
    for (int i = 0; i < NUM_ISL; i++)
    {
        float dx = x - isl[i].x, dz = z - isl[i].z;
        if (dx * dx + dz * dz < sq(isl[i].r * 1.45f)) bed = fmaxf(bed, islandH(i, dx, dz));
    }
    for (int i = 0; i < NUM_CHAR; i++) bed = fmaxf(bed, charH(i, x, z));
    return tideLevel - bed;
}
static float distSeg(float px, float pz, float ax, float az, float bx, float bz, float* tOut)
{
    float dx = bx - ax, dz = bz - az, L = dx * dx + dz * dz;
    float t = L > 0.0f ? clampf(((px - ax) * dx + (pz - az) * dz) / L, 0.0f, 1.0f) : 0.0f;
    if (tOut) *tOut = t;
    return sqrtf(sq(px - ax - t * dx) + sq(pz - az - t * dz));
}
static bool inShip(const Ship& s, float x, float z)
{
    float ca = cosf(s.a), sa = sinf(s.a), dx = x - s.x, dz = z - s.z;
    float lx = dx * ca + dz * sa, lz = -dx * sa + dz * ca, hl = s.len * 0.5f;
    if (fabsf(lx) > hl) return false;
    float t = lx / hl;
    float hb = s.beam * 0.5f * (t > 0.3f ? fmaxf(0.15f, 1.0f - (t - 0.3f) / 0.7f * 0.85f) : 1.0f);
    return fabsf(lz) < hb;
}
static int ferryHit(float x, float z, float a)
{
    float ca = cosf(a), sa = sinf(a);
    for (int k = 0; k < 9; k++)
    {
        float px = x + ca * hullPts[k][0] - sa * hullPts[k][1], pz = z + sa * hullPts[k][0] + ca * hullPts[k][1];
        int h = pointHit(px, pz);
        if (h) return h;
        for (int s = 0; s < NUM_SHIPS; s++) if (inShip(ships[s], px, pz)) return 6;
    }
    for (int s = 0; s < NUM_SHIPS; s++)
    {
        const Ship& sh = ships[s];
        float c = cosf(sh.a), d = sinf(sh.a);
        for (int e = -1; e <= 1; e += 2)
        {
            float px = sh.x + c * e * sh.len * 0.48f - x, pz = sh.z + d * e * sh.len * 0.48f - z;
            float lx = px * ca + pz * sa, lz = -px * sa + pz * ca;
            if (fabsf(lx) < HL && fabsf(lz) < BH) return 6;
        }
    }
    return 0;
}

// ------------------------------------------------------------------ ferry manoeuvring model
static void ferryStep(float dt)
{
    float ca = cosf(F.a), sa = sinf(F.a);
    // engine (controllable-pitch propeller responds at a finite rate)
    float target = teleThr[F.tele + 3];
    bool crash = keys[' '];
    if (crash) target = F.u > 0.15f ? -1.0f : (F.u < -0.15f ? 0.5f : 0.0f);
    float er = crash ? 0.35f : 0.20f;
    F.eng += clampf(target - F.eng, -er * dt, er * dt);
    // steering gear: ~11.5 deg/s, returns midships when released
    float steer = (keys['d'] ? 1.0f : 0.0f) - (keys['a'] ? 1.0f : 0.0f);
    const float RRATE = 0.20f;
    if (steer != 0.0f) F.rudder = clampf(F.rudder + steer * RRATE * dt, -RMAX, RMAX);
    else F.rudder -= clampf(F.rudder, -RRATE * 0.8f * dt, RRATE * 0.8f * dt);
    float thrCmd = (keys['z'] ? 1.0f : 0.0f) - (keys['q'] ? 1.0f : 0.0f);
    F.thr += clampf(thrCmd - F.thr, -1.5f * dt, 1.5f * dt);

    // environment: tidal current (weaker in shelter), apparent wind in ship axes
    float sh = shelter(F.x, F.z);
    float curZ = current * 0.3f * fminf(1.0f, sh * 1.5f);
    float wx = cosf(W.windDir) * W.wind * gust, wz = sinf(W.windDir) * W.wind * gust;
    float gvx = ca * F.u - sa * F.v, gvz = sa * F.u + ca * F.v;
    float awx = wx - gvx, awz = wz - gvz;
    float awLong = awx * ca + awz * sa, awLat = -awx * sa + awz * ca;
    ferryAwLat = awLat;

    // surge: thrust - quadratic & linear resistance (+ speed loss in turns) + wind drag
    float thrust = F.eng * 0.36f * (F.eng < 0.0f ? 0.7f : 1.0f);
    thrust *= 1.0f - 0.40f * smooth(35.0f, 100.0f, hullDamage);    // damaged hull: drag + flooding
    if (propFoulT > 0.0f) thrust *= 0.35f;                         // net wrapped round the propeller
    float du = thrust - 0.0029f * F.u * fabsf(F.u) - 0.006f * F.u + 0.55f * F.v * F.r + 0.00002f * awLong * fabsf(awLong);
    // sway: large lateral resistance, outward drift in turns, bow thruster, windage
    float thrEff = 1.0f - smooth(1.0f, 3.5f, fabsf(F.u));
    float dv = -0.06f * F.v * fabsf(F.v) - 0.03f * F.v - 0.30f * F.u * F.r + 0.035f * F.thr * thrEff + 0.00012f * awLat * fabsf(awLat);
    // yaw: first-order Nomoto response, rudder works on (hull speed + propeller slipstream)
    float wash = F.eng > 0.0f ? 3.2f * sqrtf(F.eng) : 0.0f;
    float flow = F.u + wash;
    if (F.eng <= 0.0f && F.u < 0.0f) flow = 0.55f * F.u;
    float rss = 0.0115f * F.rudder * flow;
    float dr = (rss - F.r) / 7.0f + 0.0035f * F.thr * thrEff - 0.0000025f * awLat * fabsf(awLat);
    F.u += du * dt;
    F.v += dv * dt;
    F.r += dr * dt;

    // integrate pose. On contact the ship slides along the obstacle (axis-separated moves),
    // keeping only the velocity it could actually achieve: no tunnelling, no sticking, no jitter.
    float ox = F.x, oz = F.z, oa = F.a;
    float na = F.a + F.r * dt;
    float nca = cosf(na), nsa = sinf(na);
    float dX = (nca * F.u - nsa * F.v) * dt, dZ = (nsa * F.u + nca * F.v + curZ) * dt;
    int hit = ferryHit(ox + dX, oz + dZ, na);
    if (!hit)
    {
        F.x = ox + dX;
        F.z = oz + dZ;
        F.a = na;
    }
    else
    {
        const float cand[5][3] = { { dX, 0, 1 }, { 0, dZ, 1 }, { dX, 0, 0 }, { 0, dZ, 0 }, { 0, 0, 1 } };
        F.x = ox;
        F.z = oz;
        F.a = oa;
        for (int c = 0; c < 5; c++)
        {
            float ta = cand[c][2] > 0.5f ? na : oa;
            if (!ferryHit(ox + cand[c][0], oz + cand[c][1], ta))
            {
                F.x = ox + cand[c][0];
                F.z = oz + cand[c][1];
                F.a = ta;
                break;
            }
        }
        float ca2 = cosf(F.a), sa2 = sinf(F.a);
        float wvx = (F.x - ox) / dt, wvz = (F.z - oz) / dt - curZ;
        float nu = wvx * ca2 + wvz * sa2, nv = -wvx * sa2 + wvz * ca2;
        float impact = sqrtf(sq(F.u - nu) + sq(F.v - nv)) + (F.a == oa ? fabsf(F.r) * HL : 0.0f);
        F.u = nu * 0.985f;
        F.v = nv * 0.985f;                   // scraping friction
        if (F.a == oa) F.r *= -0.3f;
        if (impact > 0.45f && coolT <= 0.0f)
        {
            collisions++;
            comfort = fmaxf(0.0f, comfort - (6.0f + impact * 6.0f));
            coolT = 1.5f;
            triggerCrash(clampf(0.4f + impact * 0.25f, 0.4f, 1.2f));
            // hull damage + a visible scrape where she hit (direction of travel in ship axes)
            if (hit != 7)
            {
                hullDamage = fminf(100.0f, hullDamage + 5.0f + impact * 12.0f);
                float along = dX * ca + dZ * sa, side = -dX * sa + dZ * ca;
                Scrape sc;
                if (fabsf(along) > fabsf(side))
                {
                    sc.u = along > 0.0f ? 0.70f + frand() * 0.22f : -0.92f + frand() * 0.2f;
                    sc.side = frand() < 0.5f ? -1 : 1;
                }
                else
                {
                    sc.u = -0.7f + frand() * 1.3f;
                    sc.side = side > 0.0f ? 1 : -1;
                }
                sc.s = 0.45f + frand() * 0.3f;
                sc.size = 0.05f + clampf(impact * 0.04f, 0.0f, 0.08f);
                if (scrapes.size() < 16) scrapes.push_back(sc);
            }
            static const char* what[9] = { "", "Struck the breakwater!", "Hit the quay wall too fast!", "Ran aground on the shore!",
                                           "Grounded on an island reef!", "Hit a buoy!", "COLLISION with another vessel!", "Edge of the chart - turn back.",
                                           "Ran aground on a char (sandbar)! Check the tide and the echo sounder."
                                         };
            char b[220];
            if (hit != 7) snprintf(b, sizeof(b), "%s  Impact %.1f kn, hull damage %.0f%%.", what[hit], impact * MS2KN, hullDamage);
            else snprintf(b, sizeof(b), "%s", what[hit]);
            setMsg(b);
            if (hullDamage >= 100.0f && !breachWarned)
            {
                breachWarned = true;
                setMsg("HULL BREACHED! She is taking water and listing - make for the nearest ghat, slowly!");
            }
        }
    }
    float vx = cosf(F.a) * F.u - sinf(F.a) * F.v, vz = sinf(F.a) * F.u + cosf(F.a) * F.v + curZ;
    F.sog = sqrtf(vx * vx + vz * vz);
    F.cog = F.sog > 0.05f ? atan2f(vz, vx) : F.a;

    // hilsa nets: running over one tears it and fouls the propeller
    float fca = cosf(F.a), fsa = sinf(F.a);
    for (int n = 0; n < NUM_NETS; n++)
    {
        Net& net = nets[n];
        if (net.torn) continue;
        if (distSeg(F.x, F.z, net.ax, net.az, net.bx, net.bz, 0) > HL + 10.0f) continue;
        for (int k = 0; k < 9; k++)
        {
            float px = F.x + fca * hullPts[k][0] - fsa * hullPts[k][1], pz = F.z + fsa * hullPts[k][0] + fca * hullPts[k][1];
            float t;
            if (distSeg(px, pz, net.ax, net.az, net.bx, net.bz, &t) < 1.2f)
            {
                net.torn = true;
                net.tornT = 0.0f;
                net.tearAt = t;
                net.angryT = 14.0f;
                netHits++;
                propFoulT = 25.0f;
                comfort = fmaxf(0.0f, comfort - 4.0f);
                hullDamage = fminf(100.0f, hullDamage + 2.0f);
                static const char* shout[3] =
                {
                    "You ran straight through a hilsa net! The fisherman is shaking his fist at you. Propeller fouled - reduced power for 25 s.",
                    "Another hilsa net torn! The fisherman is shouting that his whole season's catch was in there. Propeller fouled!",
                    "Net wrapped round the propeller! The fishermen will be talking about this ferry for years."
                };
                setMsg(shout[(netHits - 1) % 3]);
                break;
            }
        }
    }
}

// heave / pitch / roll: damped oscillators excited by the sea along the hull
static void ferryMotions(float dt)
{
    float ca = cosf(F.a), sa = sinf(F.a);
    const float LA = 0.8f * HL, BA = 0.9f * BH;
    float hb = waveH(F.x + ca * LA, F.z + sa * LA);
    float hs = waveH(F.x - ca * LA, F.z - sa * LA);
    float hp = waveH(F.x + sa * BA, F.z - ca * BA);
    float hS = waveH(F.x - sa * BA, F.z + ca * BA);
    float hc = waveH(F.x, F.z);
    float hm = (hb + hs + hp + hS + 2.0f * hc) / 6.0f;
    const float wh = 1.15f, zh = 0.35f;
    float ah = wh * wh * (hm - F.heave) - 2.0f * zh * wh * F.hvel;
    F.hvel += ah * dt;
    F.heave += F.hvel * dt;
    float pw = atanf((hb - hs) / (2.0f * LA));
    const float wp = 1.0f, zp = 0.32f;
    F.pvel += (wp * wp * (pw - F.pitch) - 2.0f * zp * wp * F.pvel) * dt;
    F.pitch += F.pvel * dt;
    float rwave = -atanf((hS - hp) / (2.0f * BA)) * 1.3f;
    float rturn = -0.06f * F.u * F.r;                            // heel outward in a turn
    float rwind = 0.00025f * ferryAwLat * fabsf(ferryAwLat);     // wind heel
    float rlist = 0.12f * smooth(50.0f, 100.0f, hullDamage);     // flooded compartments: permanent list to starboard
    const float wr = 0.75f;                                      // ~8.4 s natural roll period
    float zr = 0.08f + 0.011f * fabsf(F.u);                      // roll damping rises with speed (bilge keels, hull lift)
    F.rvel += (wr * wr * (rwave + rturn + rwind + rlist - F.roll) - 2.0f * zr * wr * F.rvel) * dt;
    F.roll = clampf(F.roll + F.rvel * dt, -0.45f, 0.45f);

    if (phase == 0)
    {
        // motion-sickness style penalty: vertical acceleration, roll, pitch, lateral 'g' in turns
        float bad = 1.5f * fmaxf(0.0f, fabsf(ah) - 0.25f) + 2.5f * fmaxf(0.0f, fabsf(F.roll) - 0.05f)
                    + 4.0f * fmaxf(0.0f, fabsf(F.pitch) - 0.03f) + 4.0f * fmaxf(0.0f, fabsf(F.u * F.r) - 0.35f);
        comfort = fmaxf(0.0f, comfort - bad * dt);
    }
    // bow slamming: water rising fast relative to the bow throws spray
    float bowY = F.heave + sinf(F.pitch) * LA;
    float rel = hb - bowY;
    float vrel = (rel - sprayPrevRel) / dt;
    sprayPrevRel = rel;
    if (phase == 0 && F.u > 2.0f && rel > -0.8f && vrel > 0.6f)
        sprayAcc += dt * clampf(vrel - 0.6f, 0.0f, 3.0f) * 90.0f * fminf(1.0f, F.u / 5.0f);
}

static void dockedStep(float dt)
{
    int p = curPort;
    float k = fminf(1.0f, 0.5f * dt);
    F.x += (berthX(p) - F.x) * k;
    F.z += (berthZ(p) - F.z) * k;
    F.a += angDiff(berthHdg(p), F.a) * k;
    F.u = F.v = F.r = 0.0f;
    F.sog = 0.0f;
    F.cog = F.a;
    ferryAwLat = 0.0f;
    F.eng -= F.eng * fminf(1.0f, dt);
    F.rudder -= clampf(F.rudder, -0.2f * dt, 0.2f * dt);
    F.thr = 0.0f;
    F.tele = 0;
    propFoulT = 0.0f;                                  // divers clear the propeller in port
    if (hullDamage > 0.0f)                             // dock workers patch the hull
    {
        hullDamage = fmaxf(0.0f, hullDamage - 4.0f * dt);
        if (hullDamage <= 0.0f)
        {
            scrapes.clear();
            breachWarned = false;
            setMsg("The ghat workers have welded and painted the hull. Repairs complete.");
        }
    }
    if (stage == 3)                                    // casting off: raise the ramp first
    {
        F.ramp = fmaxf(0.0f, F.ramp - dt / 6.0f);
        if (F.ramp <= 0.0f)
        {
            phase = 0;
            awayPort = curPort;
            destPort = 1 - curPort;
            tripT = 0.0f;
            comfort = 100.0f;
            triggerHorn(2.4f);
            kalUsedThisTrip = lateUsedThisTrip = sickWarned = shallowWarned = false;
            goatLoose = false;
            goatOn = goatEnabled && onBoard > 15 && frand() < 0.65f;
            chickensOn = goatEnabled && onBoard > 15 && frand() < 0.7f;
            goatBleatT = 6.0f;
            char b[220];
            if (goatOn)
                snprintf(b, sizeof(b), "Lines gone! %d passengers (and one goat) for %s. Keep the ride smooth or the goat will break loose. SLOW ASTERN (S) to back out.", onBoard, ports[destPort].name);
            else
                snprintf(b, sizeof(b), "Lines gone! %d passengers for %s. Go SLOW ASTERN (S) to back out of the berth, then swing her round.", onBoard, ports[destPort].name);
            setMsg(b);
        }
        return;
    }
    if (F.ramp < 1.0f)
    {
        F.ramp = fminf(1.0f, F.ramp + dt / 6.0f);
        return;
    }
    flowAcc += gwidth * 0.8f * dt;                      // pax per second through the gangway
    if (stage == 0)
    {
        while (flowAcc >= 1.0f && onBoard > 0)
        {
            flowAcc -= 1.0f;
            onBoard--;
            delivered++;
        }
        if (onBoard == 0)
        {
            stage = 1;
            flowAcc = 0.0f;
            if (goatOn) setMsg("Passengers ashore - the goat too, finally. Boarding for the return crossing...");
            else setMsg("Passengers ashore. Boarding for the return crossing...");
            goatOn = goatLoose = chickensOn = false;
        }
    }
    else
    {
        while (flowAcc >= 1.0f && onBoard < CAP && waitQ[p] > 0)
        {
            flowAcc -= 1.0f;
            onBoard++;
            waitQ[p]--;
        }
        if (stage == 1 && (onBoard >= CAP || waitQ[p] == 0))
        {
            stage = 2;
            triggerBell(1.2f);
            setMsg("Boarding complete - press E to raise the ramp and cast off.");
        }
        if (stage == 2) flowAcc = fminf(flowAcc, 1.0f);
    }
}
static void depart()
{
    if (phase != 1 || stage == 3) return;
    if (stage == 2 || (stage == 1 && onBoard > 0))
    {
        stage = 3;
        triggerBell(0.8f);
        setMsg("Gangway clear - raising the bow ramp and letting go...");
    }
    else setMsg("Passengers are still disembarking - wait for the gangway to clear.");
}
static void checkDocking()
{
    for (int i = 0; i < 2; i++)
    {
        float dx = F.x - berthX(i), dz = F.z - berthZ(i), d = sqrtf(dx * dx + dz * dz);
        if (i == awayPort)
        {
            if (d > 350.0f) awayPort = -1;
            continue;
        }
        if (d < 7.0f && fabsf(F.u) < 0.75f && fabsf(F.v) < 0.5f && fabsf(angDiff(F.a, berthHdg(i))) < 0.2f)
        {
            phase = 1;
            curPort = i;
            stage = onBoard > 0 ? 0 : 1;
            flowAcc = 0.0f;
            F.tele = 0;
            trips++;
            lastTrip = tripT;
            triggerBell(1.5f);
            for (int n = 0; n < NUM_NETS; n++) nets[n].torn = false;    // the fishermen mend their nets
            goatLoose = false;
            char b[200];
            snprintf(b, sizeof(b), "All fast at %s - crossing %d:%02d, comfort %.0f%%. Lowering the ramp...",
                     ports[i].name, (int)tripT / 60, (int)tripT % 60, comfort);
            setMsg(b);
            return;
        }
    }
}

// ------------------------------------------------------------------ AI vessels
static void shipStep(Ship& s, float dt)
{
    const WP& w = s.path[s.wp];
    float dx = w.x - s.x, dz = w.z - s.z;
    float arrive = s.type < 2 ? 150.0f : 35.0f;
    if (dx * dx + dz * dz < arrive * arrive)
    {
        if (s.wp + 1 < s.np) s.wp++;
        else if (s.loop) s.wp = 0;
        else
        {
            s.x = s.path[0].x;
            s.z = s.path[0].z;
            s.wp = 1;
            s.a = atan2f(s.path[1].z - s.z, s.path[1].x - s.x);
            s.spd = s.cruise;
        }
        return;
    }
    s.a += clampf(angDiff(atan2f(dz, dx), s.a), -s.turn * dt, s.turn * dt);
    float ca = cosf(s.a), sa = sinf(s.a);
    float fx = F.x - s.x, fz = F.z - s.z;
    float ahead = fx * ca + fz * sa, side = -fx * sa + fz * ca;
    float target = s.cruise;
    if (ahead > 0.0f && ahead < s.len * 3.0f + 60.0f && fabsf(side) < s.beam + 35.0f) target = s.cruise * 0.25f;   // slows for the ferry
    s.spd += clampf(target - s.spd, -0.06f * dt, 0.06f * dt);
    s.x += ca * s.spd * dt;
    s.z += sa * s.spd * dt;
    float L = s.len * 0.4f, B = s.beam * 0.45f;
    float hb = waveH(s.x + ca * L, s.z + sa * L), hs = waveH(s.x - ca * L, s.z - sa * L);
    float hp = waveH(s.x + sa * B, s.z - ca * B), hS = waveH(s.x - sa * B, s.z + ca * B);
    float hm = (hb + hs + hp + hS) * 0.25f;
    float wn = s.type < 2 ? 0.55f : 1.3f;
    s.hvel += (wn * wn * (hm - s.heave) - 0.7f * wn * s.hvel) * dt;
    s.heave += s.hvel * dt;
    s.pvel += (wn * wn * (atanf((hb - hs) / (2 * L)) - s.pitch) - 0.6f * wn * s.pvel) * dt;
    s.pitch += s.pvel * dt;
    float heel = 0.0f;
    if (s.type == 2 || s.type == 5)
    {
        float awLat = -cosf(W.windDir) * W.wind * sa + sinf(W.windDir) * W.wind * ca;
        heel = clampf(0.025f * awLat, -0.38f, 0.38f);
    }
    s.rvel += (wn * wn * 0.6f * (-atanf((hS - hp) / (2 * B)) * 1.2f + heel - s.roll) - 0.25f * wn * s.rvel) * dt;
    s.roll += s.rvel * dt;
}

// ------------------------------------------------------------------ v3.0: goat, gulls, late runners, squalls, tide
static void triggerBleat(float dur);
static void triggerSquawk(float dur);
static void startKalbaishakhi(bool now)
{
    if (kalPhase != 0) return;
    kalPrevWx = wxTarget == 4 ? 0 : wxTarget;
    if (now)
    {
        kalPhase = 2;
        kalT = 150.0f;
        wxPrev = wxTarget;
        wxTarget = 4;
        wxBlend = 0.0f;
        nextLightning = 3.0f;
        setMsg("KALBAISHAKHI! The squall line is on top of us - 40+ kn gusts from the north-west. Head into the wind or run for shelter!");
    }
    else
    {
        kalPhase = 1;
        kalT = 25.0f;
        setMsg("Dark anvil clouds building fast to the north-west... a Kalbaishakhi is coming. You have about 25 seconds.");
    }
}
static void kalStep(float dt)
{
    if (kalPhase == 0)
    {
        // a rare surprise squall during a crossing (at most once per trip)
        if (phase == 0 && !kalUsedThisTrip && tripT > 45.0f && wxTarget != 4 && frand() < dt / 300.0f)
        {
            kalUsedThisTrip = true;
            startKalbaishakhi(false);
        }
        return;
    }
    kalT -= dt;
    if (kalPhase == 1 && kalT <= 0.0f)
    {
        kalPhase = 0;
        startKalbaishakhi(true);
    }
    else if (kalPhase == 2 && kalT <= 0.0f)
    {
        kalPhase = 0;
        wxPrev = wxTarget;
        wxTarget = kalPrevWx;
        wxBlend = 0.0f;
        setMsg("The Kalbaishakhi has blown through. Wind easing, visibility improving.");
    }
}
static V3 ferryLocalToWorldFlat(float lx, float lz)
{
    float ca = cosf(F.a), sa = sinf(F.a);
    return mk(F.x + ca * lx - sa * lz, 0.0f, F.z + sa * lx + ca * lz);
}
static void goatStep(float dt)
{
    if (!goatOn) return;
    goatT += dt * (goatLoose ? 1.0f : 0.15f);
    goatBleatT -= dt;
    if (goatBleatT <= 0.0f)
    {
        triggerBleat(goatLoose ? 0.8f : 0.6f);
        goatBleatT = goatLoose ? 20.0f + frand() * 20.0f : 90.0f + frand() * 60.0f;
    }
    if (phase != 0) return;
    if (!goatLoose && comfort < 55.0f)
    {
        goatLoose = true;
        goatLooseT = 0.0f;
        goatMsgT = 12.0f;
        triggerBleat(1.0f);
        setMsg("The goat broke loose and is charging round the foredeck! Two passengers are chasing it. Smooth her out!");
    }
    if (goatLoose)
    {
        goatLooseT += dt;
        comfort = fmaxf(0.0f, comfort - 0.15f * dt);
        goatMsgT -= dt;
        if (goatMsgT <= 0.0f)
        {
            static const char* gm[5] =
            {
                "The goat is eating a passenger's newspaper.",
                "The goat just head-butted the chicken crate. Feathers everywhere.",
                "A passenger slipped chasing the goat. Everyone is filming it.",
                "The goat is standing on the anchor winch, looking very pleased with itself.",
                "Someone is offering the goat a banana to calm it down. It is not working."
            };
            setMsg(gm[(int)(frand() * 4.99f)]);
            goatMsgT = 14.0f + frand() * 10.0f;
        }
        if (comfort > 70.0f && goatLooseT > 20.0f && fabsf(F.roll) < 0.05f)
        {
            goatLoose = false;
            setMsg("The goat has been caught and tied up again. The passengers applaud.");
        }
    }
}
static void gullStep(float dt)
{
    if (gullScareT > 0.0f) gullScareT -= dt;
    gullDiveT -= dt;
    bool underway = phase == 0 && F.sog > 0.8f;
    V3 target = ferryXf(mk(-12.0f, 10.4f, 0.0f));         // snack-eaters on the upper sun deck
    for (int i = 0; i < NUM_GULLS; i++)
    {
        Gull& g = gulls[i];
        g.t += dt;
        float tx, ty, tz, sp;
        if (g.state == 3 && gullScareT <= 0.0f) g.state = 0;
        if (g.state == 0)
        {
            g.ang += dt * (7.0f / g.rad) * (i % 2 ? 1.0f : -1.0f);
            tx = F.x + cosf(g.ang) * g.rad;
            ty = F.heave + g.hgt + sinf(g.t * 0.7f + g.ph) * 2.0f;
            tz = F.z + sinf(g.ang) * g.rad;
            sp = 12.0f;
            if (underway && gullDiveT <= 0.0f && gullScareT <= 0.0f && i == (int)(simT * 3.0f) % NUM_GULLS)
            {
                g.state = 1;
                g.t = 0.0f;
                gullDiveT = 25.0f + frand() * 25.0f;
                triggerSquawk(0.5f);
            }
        }
        else if (g.state == 1)
        {
            tx = target.x;
            ty = target.y;
            tz = target.z;
            sp = 16.0f;
            if (sq(g.x - tx) + sq(g.y - ty) + sq(g.z - tz) < 2.5f * 2.5f || g.t > 8.0f)
            {
                g.state = 2;
                g.t = 0.0f;
                if (onBoard > 0)
                {
                    static const char* snack[6] = { "jhalmuri", "a hot singara", "a whole packet of chanachur", "a piece of piyaju", "a boiled egg", "someone's paratha" };
                    char b[160];
                    snprintf(b, sizeof(b), "A seagull swooped down and stole %s from a passenger! (Sound the horn - H - to scare them off.)", snack[(int)(frand() * 5.99f)]);
                    setMsg(b);
                    comfort = fmaxf(0.0f, comfort - 2.0f);
                }
                triggerSquawk(0.7f);
            }
        }
        else if (g.state == 2)
        {
            tx = g.x + g.vx;
            ty = F.heave + g.hgt + 10.0f;
            tz = g.z + g.vz;
            sp = 13.0f;
            if (g.t > 5.0f) g.state = 0;
        }
        else
        {
            float dx = g.x - F.x, dz = g.z - F.z, d = fmaxf(1.0f, sqrtf(dx * dx + dz * dz));
            tx = g.x + dx / d * 50.0f;
            ty = 45.0f;
            tz = g.z + dz / d * 50.0f;
            sp = 15.0f;
        }
        // steer the velocity towards the target (smooth, bird-like turns)
        float dx = tx - g.x, dy = ty - g.y, dz = tz - g.z, d = sqrtf(dx * dx + dy * dy + dz * dz) + 1e-3f;
        float k = fminf(1.0f, 2.2f * dt);
        g.vx += (dx / d * sp - g.vx) * k;
        g.vy += (dy / d * sp * 0.6f - g.vy) * k;
        g.vz += (dz / d * sp - g.vz) * k;
        g.x += g.vx * dt;
        g.y += g.vy * dt;
        g.z += g.vz * dt;
        if (g.y < 2.5f) g.y = 2.5f;
        // stragglers left far behind (e.g. after a restart) catch up instantly
        if (sq(g.x - F.x) + sq(g.z - F.z) > 600.0f * 600.0f)
        {
            g.x = F.x + cosf(g.ang) * g.rad;
            g.z = F.z + sinf(g.ang) * g.rad;
            g.y = g.hgt;
        }
    }
}
static void scareGulls()
{
    bool any = false;
    for (int i = 0; i < NUM_GULLS; i++)
        if (gulls[i].state != 3)
        {
            gulls[i].state = 3;
            any = true;
        }
    if (any && gullScareT <= 0.0f && phase == 0) setMsg("The horn sent the seagulls flapping off in a panic.");
    gullScareT = 30.0f;
}
static void lateStep(float dt)
{
    int home = awayPort >= 0 ? awayPort : curPort;
    if (lateState == 0)
    {
        if (phase == 0 && !lateUsedThisTrip && tripT > 25.0f && tripT < 100.0f)
        {
            lateUsedThisTrip = true;
            if (frand() < 0.75f)
            {
                lateState = 1;
                lateN = 2 + (int)(frand() * 3.99f);
                lateT = 0.0f;
                lateX = portWX(home, -30.0f);
                lateZ = ports[home].bz + 35.0f;
                lateA = ports[home].side > 0 ? PI : 0.0f;
                lateSpd = 0.0f;
                triggerHorn(0.4f);
                char b[200];
                snprintf(b, sizeof(b), "%d late passengers missed the boat and hired a dinghy to chase you! Slow below 3 kn (or stop) and let them come alongside to starboard.", lateN);
                setMsg(b);
            }
        }
        return;
    }
    lateT += dt;
    float ca = cosf(F.a), sa = sinf(F.a);
    V3 side = ferryLocalToWorldFlat(-2.0f, BH + 3.2f);          // starboard side, amidships
    float tx = side.x, tz = side.z, maxSp = 7.0f;
    if (lateState == 3)
    {
        tx = portWX(home, -30.0f);
        tz = ports[home].bz + 35.0f;
        maxSp = 6.0f;
    }
    float dx = tx - lateX, dz = tz - lateZ, d = sqrtf(dx * dx + dz * dz);
    if (lateState == 2)
    {
        // alongside: hold station with the ferry while people climb over the rail
        lateX += (tx - lateX) * fminf(1.0f, 3.0f * dt);
        lateZ += (tz - lateZ) * fminf(1.0f, 3.0f * dt);
        lateA += angDiff(F.a, lateA) * fminf(1.0f, 2.0f * dt);
        lateTransfer -= dt;
        if (F.sog > 1.9f)
        {
            lateState = 1;
            setMsg("Too fast! The dinghy fell back - slow down and hold her steady.");
        }
        else if (lateTransfer <= 0.0f)
        {
            int n = std::min(lateN, CAP - onBoard);
            onBoard += n;
            comfort = fminf(100.0f, comfort + 5.0f);
            char b[200];
            snprintf(b, sizeof(b), "%d late passengers scrambled aboard, soaked but happy. They paid double fare!", n);
            setMsg(b);
            triggerBell(0.6f);
            lateState = 3;
        }
        return;
    }
    float want = atan2f(dz, dx);
    lateA += clampf(angDiff(want, lateA), -1.2f * dt, 1.2f * dt);
    float spT = lateState == 3 ? maxSp : fminf(maxSp, d * 0.35f + F.sog);
    lateSpd += clampf(spT - lateSpd, -2.0f * dt, 1.5f * dt);
    lateX += cosf(lateA) * lateSpd * dt;
    lateZ += sinf(lateA) * lateSpd * dt;
    (void)ca;
    (void)sa;
    if (lateState == 1)
    {
        if (d < 7.0f && F.sog < 1.6f && phase == 0)
        {
            lateState = 2;
            lateTransfer = 5.0f;
            setMsg("Dinghy alongside - hold her steady while they climb aboard...");
        }
        else if (lateT > 160.0f || phase == 1)
        {
            lateState = 3;
            setMsg("The dinghy gave up and turned back. Those passengers will be complaining on Facebook tonight.");
        }
    }
    else if (lateState == 3 && (d < 20.0f || lateT > 400.0f)) lateState = 0;
}
static void worldStep(float dt)
{
    tideLevel = TIDE_AMP * sinf(TWO_PI * simT / TIDE_PERIOD + 1.2f);
    if (dayCycle)
    {
        clockH += dt / GAME_SEC_PER_HOUR;
        if (clockH >= 24.0f) clockH -= 24.0f;
    }
    if (propFoulT > 0.0f)
    {
        propFoulT -= dt;
        if (propFoulT <= 0.0f && phase == 0) setMsg("The crew cut the net off the propeller. Full power available again.");
    }
    for (int n = 0; n < NUM_NETS; n++)
    {
        if (nets[n].torn) nets[n].tornT += dt;
        if (nets[n].angryT > 0.0f) nets[n].angryT -= dt;
    }
    kalStep(dt);
    goatStep(dt);
    gullStep(dt);
    lateStep(dt);
    if (phase == 0)
    {
        if (comfort < 40.0f && !sickWarned)
        {
            sickWarned = true;
            setMsg("Passengers are getting seasick and hanging over the rails! Slow down or turn to take the waves on the bow.");
        }
        float ukc = waterDepth(F.x, F.z) - DRAFT;
        if (ukc < 1.5f && !shallowWarned)
        {
            shallowWarned = true;
            setMsg("SHALLOW WATER! Under-keel clearance below 1.5 m - there is a char (sandbar) close by.");
        }
        if (ukc > 4.0f) shallowWarned = false;
    }
}

// ------------------------------------------------------------------ wake, smoke, spray, lightning
static void spawnFoam(float x, float z, float vx, float vz, float size, float grow, float life, float alpha)
{
    if (foam.size() > 2200) return;
    Foam f = { x, z, vx, vz, 0.0f, life, size, grow, alpha, hash2((int)(simT * 997.0f) + (int)foam.size(), 5) * 360.0f };
    foam.push_back(f);
}
static void effects(float dt)
{
    float ca = cosf(F.a), sa = sinf(F.a), sx = -sa, sz = ca;   // (sx, sz) = starboard
    if (phase == 0)
    {
        float spd = fabsf(F.u);
        wakeDist += F.sog * dt;
        while (wakeDist > 1.6f)
        {
            wakeDist -= 1.6f;
            if (spd < 0.4f && fabsf(F.eng) < 0.1f) continue;
            float j = hash2((int)(simT * 100.0f) + (int)foam.size(), 3) - 0.5f;
            float wash = fabsf(F.eng), aw = clampf(spd / 6.0f, 0.05f, 1.0f);
            float px = F.x - ca * (HL + 1.0f) + sx * j, pz = F.z - sa * (HL + 1.0f) + sz * j;
            spawnFoam(px, pz, -ca * F.eng * 1.2f, -sa * F.eng * 1.2f, 3.0f + wash * 2.5f, 0.35f, 40.0f, 0.30f + 0.4f * fmaxf(aw, wash));
            if (spd > 1.0f && F.u > 0.0f)
            {
                float kv = 0.354f * spd;             // tan(19.47 deg): Kelvin wedge for any speed in deep water
                for (int sg = -1; sg <= 1; sg += 2)
                {
                    spawnFoam(F.x - ca * HL * 0.95f + sx * sg * BH, F.z - sa * HL * 0.95f + sz * sg * BH, sx * sg * kv, sz * sg * kv, 2.6f, 0.32f, 26.0f, 0.34f * aw);
                    if (F.u > 2.0f)
                        spawnFoam(F.x + ca * HL * 0.75f + sx * sg * BH * 0.8f, F.z + sa * HL * 0.75f + sz * sg * BH * 0.8f, sx * sg * kv, sz * sg * kv, 2.2f, 0.30f, 20.0f, 0.38f * aw);
                }
            }
        }
        if (fabsf(F.thr) > 0.3f && hash2((int)(simT * 60.0f), 11) < 0.4f)
            spawnFoam(F.x + ca * (HL - 4.0f) - sx * F.thr * (BH + 1.0f), F.z + sa * (HL - 4.0f) - sz * F.thr * (BH + 1.0f),
                      -sx * F.thr * 2.5f, -sz * F.thr * 2.5f, 1.5f, 0.6f, 8.0f, 0.5f);
    }
    // small wakes: the late passengers' dinghy and the speedboat
    if (lateState != 0 && lateSpd > 1.5f && hash2((int)(simT * 40.0f), 21) < 0.5f)
        spawnFoam(lateX - cosf(lateA) * 2.5f, lateZ - sinf(lateA) * 2.5f, 0, 0, 1.2f, 0.4f, 10.0f, 0.35f);
    {
        const Ship& sb = ships[7];
        if (sq(sb.x - F.x) + sq(sb.z - F.z) < 1500.0f * 1500.0f && hash2((int)(simT * 30.0f), 22) < 0.6f)
            spawnFoam(sb.x - cosf(sb.a) * 3.5f, sb.z - sinf(sb.a) * 3.5f, 0, 0, 1.6f, 0.5f, 12.0f, 0.45f);
    }
    {
        const Ship& rv = ships[8];
        if (sq(rv.x - F.x) + sq(rv.z - F.z) < 2000.0f * 2000.0f && hash2((int)(simT * 25.0f), 23) < 0.7f)
        {
            float rc = cosf(rv.a), rs = sinf(rv.a), j = hash2((int)(simT * 77.0f), 24) - 0.5f;
            spawnFoam(rv.x - rc * (HL + 1.0f) - rs * j * 3.0f, rv.z - rs * (HL + 1.0f) + rc * j * 3.0f, -rc * 1.5f, -rs * 1.5f, 3.5f, 0.35f, 30.0f, 0.45f);
        }
    }
    float drift = current * 0.3f;
    for (size_t i = 0; i < foam.size();)
    {
        Foam& f = foam[i];
        f.age += dt;
        if (f.age > f.life)
        {
            foam[i] = foam.back();
            foam.pop_back();
            continue;
        }
        float damp = expf(-0.035f * dt);
        f.vx *= damp;
        f.vz *= damp;
        f.x += f.vx * dt;
        f.z += (f.vz + drift) * dt;
        f.size += f.grow * dt;
        i++;
    }

    // funnel smoke: leaves with the ship's velocity, then relaxes to the wind
    float vx = ca * F.u - sa * F.v, vz = sa * F.u + ca * F.v;
    smokeAcc += (3.0f + fabsf(F.eng) * 7.0f) * dt;
    while (smokeAcc >= 1.0f)
    {
        smokeAcc -= 1.0f;
        if (parts.size() > 900) continue;
        int k = (int)(simT * 137.0f) + (int)parts.size();
        V3 p = ferryXf(mk(-9.9f, 14.1f, hash2(k, 2) < 0.5f ? 0.4f : -0.4f));
        Particle s = { p.x, p.y, p.z, vx * 0.9f, 3.0f + fabsf(F.eng) * 2.0f, vz * 0.9f, 0.0f, 9.0f + hash2(k, 3) * 3.0f, 0.9f, 0.9f + fabsf(F.eng) * 0.5f, hullDamage > 60.0f ? 3 : 0 };
        parts.push_back(s);
    }
    // bow spray
    while (sprayAcc >= 1.0f)
    {
        sprayAcc -= 1.0f;
        if (parts.size() > 1100) continue;
        int k = (int)(simT * 211.0f) + (int)parts.size();
        int sg = hash2(k, 1) < 0.5f ? -1 : 1;
        V3 p = ferryXf(mk(13.0f + hash2(k, 2) * 5.0f, 1.2f, sg * (2.0f + hash2(k, 3) * 1.5f)));
        float out = 2.5f + hash2(k, 4) * 4.0f;
        Particle s = { p.x, p.y, p.z, vx * 0.7f + sx * sg * out, 3.0f + hash2(k, 5) * 6.0f, vz * 0.7f + sz * sg * out, 0.0f, 1.6f + hash2(k, 6), 0.6f, 1.6f, 2 };
        parts.push_back(s);
    }
    float wx = cosf(W.windDir) * W.wind * gust, wz = sinf(W.windDir) * W.wind * gust;
    for (size_t i = 0; i < parts.size();)
    {
        Particle& p = parts[i];
        p.age += dt;
        if (p.age > p.life || (p.type == 2 && p.y < -0.5f))
        {
            parts[i] = parts.back();
            parts.pop_back();
            continue;
        }
        if (p.type == 2)
        {
            p.vy -= GRAV * dt;
            float k = fminf(1.0f, 0.8f * dt);
            p.vx += (wx - p.vx) * k;
            p.vz += (wz - p.vz) * k;
        }
        else
        {
            float k = fminf(1.0f, ((p.type == 0 || p.type == 3) ? 0.55f : 1.2f) * dt);
            p.vx += (wx * 0.95f - p.vx) * k;
            p.vz += (wz * 0.95f - p.vz) * k;
            p.vy += (((p.type == 0 || p.type == 3) ? 0.6f : 1.0f) - p.vy) * k * 0.5f;
        }
        p.x += p.vx * dt;
        p.y += p.vy * dt;
        p.z += p.vz * dt;
        p.size += p.grow * dt;
        i++;
    }

    // lightning: random strike 0.7-3.5 km away, thunder arrives after distance / 343 m/s
    if (W.storm > 0.5f)
    {
        nextLightning -= dt;
        if (nextLightning <= 0.0f)
        {
            int sd = (int)(simT * 31.0f);
            float ang = hash2(sd, 1) * TWO_PI, dist = 700.0f + hash2(sd, 2) * 2800.0f;
            V3 p = mk(F.x + cosf(ang) * dist, 950.0f, F.z + sinf(ang) * dist);
            bolt.clear();
            bolt2.clear();
            for (int k = 0; k < 16; k++)
            {
                bolt.push_back(p);
                p = add(p, mk((hash2(sd, k * 3 + 5) - 0.5f) * 90.0f, -950.0f / 16.0f, (hash2(sd, k * 3 + 6) - 0.5f) * 90.0f));
            }
            bolt.push_back(mk(p.x, 0.0f, p.z));
            V3 q = bolt[5];
            for (int k = 0; k < 6; k++)
            {
                bolt2.push_back(q);
                q = add(q, mk((hash2(sd, k * 3 + 50) - 0.3f) * 80.0f, -45.0f, (hash2(sd, k * 3 + 51) - 0.5f) * 80.0f));
            }
            boltT = 0.45f;
            lightningFlash = clampf(2600.0f / dist, 0.35f, 1.0f);
            thunderDelay = dist / 343.0f;
            thunderVolPending = clampf(1.5f - dist / 2800.0f, 0.25f, 1.0f);
            nextLightning = 8.0f + hash2(sd, 9) * 14.0f;
        }
    }
    if (thunderDelay >= 0.0f)
    {
        thunderDelay -= dt;
        if (thunderDelay < 0.0f) triggerThunder(2.8f, thunderVolPending);
    }
    if (boltT > 0.0f)
    {
        boltT -= dt;
        if (boltT > 0.0f && fmodf(boltT, 0.12f) > 0.06f) lightningFlash = fmaxf(lightningFlash, 0.5f);
    }
    lightningFlash = fmaxf(0.0f, lightningFlash - 3.0f * dt);

    // COLREG Rule 35: one prolonged blast every 2 minutes in restricted visibility
    if (autoFog && phase == 0)
    {
        fogSignalT -= dt;
        if (fogSignalT <= 0.0f)
        {
            triggerHorn(4.5f);
            fogSignalT = 120.0f;
        }
    }
}

// ------------------------------------------------------------------ camera
static void updateCamera(float dt)
{
    if (camMode != 0) return;
    float ang = F.a + orbitYaw;
    float tx = F.x - cosf(ang) * cosf(orbitPitch) * camDist;
    float ty = F.heave + 6.0f + sinf(orbitPitch) * camDist;
    float tz = F.z - sinf(ang) * cosf(orbitPitch) * camDist;
    if (!camInit)
    {
        camX = tx;
        camY = ty;
        camZ = tz;
        camInit = true;
    }
    float k = fminf(1.0f, 4.0f * dt);
    camX += (tx - camX) * k;
    camY += (ty - camY) * k;
    camZ += (tz - camZ) * k;
    float minY = waveH(camX, camZ) + 2.0f;
    if (camY < minY) camY = minY;
}
static void computeCamera()
{
    upX = 0;
    upY = 1;
    upZ = 0;
    if (camMode == 0)
    {
        eyeX = camX;
        eyeY = camY;
        eyeZ = camZ;
        lookX = F.x;
        lookY = F.heave + 6.0f;
        lookZ = F.z;
    }
    else if (camMode == 1)
    {
        V3 e = ferryXf(mk(5.7f, 10.2f, 0.0f));          // just forward of the wheelhouse windows
        V3 d = ferryDir(mk(cosf(bridgePitch) * cosf(bridgeYaw), sinf(bridgePitch), cosf(bridgePitch) * sinf(bridgeYaw)));
        V3 u = ferryDir(mk(0, 1, 0));
        eyeX = e.x;
        eyeY = e.y;
        eyeZ = e.z;
        lookX = e.x + d.x * 50;
        lookY = e.y + d.y * 50;
        lookZ = e.z + d.z * 50;
        upX = u.x;
        upY = u.y;
        upZ = u.z;
    }
    else if (camMode == 2)
    {
        eyeX = F.x;
        eyeY = camDist * 7.0f + 80.0f;
        eyeZ = F.z + 0.01f;
        lookX = F.x;
        lookY = 0;
        lookZ = F.z;
        upX = 0;
        upY = 0;
        upZ = -1;
    }
    else
    {
        int p = phase == 1 ? curPort : destPort;
        float hz = ports[p].bz - ports[p].side * BW_Z;
        eyeX = portWX(p, -BW_LEN + 6.0f);
        eyeY = BW_TOP + 12.0f;
        eyeZ = hz;
        lookX = F.x;
        lookY = F.heave + 4.0f;
        lookZ = F.z;
    }
}

// ------------------------------------------------------------------ main update
static void update(float rdt)
{
    float dt = rdt * simSpeeds[simSpeedIdx];
    Weather tgt = wxPreset[wxTarget];
    if (dayCycle) applyTimeOfDay(tgt, wxTarget);
    float wxTau = wxTarget == 4 ? 2.5f : 7.0f;               // a Kalbaishakhi arrives in seconds, not minutes
    lerpWeather(W, tgt, 1.0f - expf(-dt / wxTau));
    wxBlend = fminf(1.0f, wxBlend + dt / (wxTarget == 4 ? 4.0f : 9.0f));
    gust = 1.0f + (fbm(simT * 0.12f, 7.3f, 3) - 0.5f) * (0.5f + W.storm);
    updateWaveAmps(W.wind, W.hsCap);
    cloudOffX += cosf(W.windDir) * W.wind * 2.0f * dt;
    cloudOffZ += sinf(W.windDir) * W.wind * 2.0f * dt;

    float rate = arrRate / 60.0f;
    for (int i = 0; i < 2; i++)
    {
        arrAcc[i] += rate * dt;
        while (arrAcc[i] >= 1.0f)
        {
            arrAcc[i] -= 1.0f;
            if (waitQ[i] < 300) waitQ[i]++;
        }
    }
    // fixed 120 Hz physics sub-steps: stable at any frame rate / time compression
    int n = std::max(1, (int)ceilf(dt * 120.0f));
    float h = dt / n;
    for (int s = 0; s < n; s++)
    {
        simT += h;
        coolT -= h;
        if (phase == 0)
        {
            ferryStep(h);
            checkDocking();
        }
        else dockedStep(h);
        ferryMotions(h);
        for (int k = 0; k < NUM_SHIPS; k++) shipStep(ships[k], h);
    }
    if (phase == 0) tripT += dt;
    worldStep(dt);
    effects(dt);
    msgT -= rdt;
    radarSweep = fmodf(radarSweep + TWO_PI / 2.5f * rdt, TWO_PI);
    updateCamera(rdt);
    audPower = clampf(fabsf(F.eng), 0.0f, 1.0f);
    audSpeed = clampf(F.sog / 10.0f, 0.0f, 1.0f);
    audWind = W.wind * gust;
    audRain = W.rain;
}

// =============================================================================
//  RENDERING
// =============================================================================
#ifndef GL_MULTISAMPLE
#define GL_MULTISAMPLE 0x809D
#endif
static float lamb = 1.0f;            // overall light level this frame (for unlit geometry)
static float nightLights()
{
    return smooth(0.15f, 0.8f, W.night);
}

static void skyColorDir(V3 d, float* c)
{
    float t = powf(fmaxf(d.y, 0.0f), 0.45f);
    V3 L = mk(W.sdir[0], W.sdir[1], W.sdir[2]);
    float mu = fmaxf(0.0f, dot(d, L)), m2 = mu * mu;
    float glow = m2 * m2 * m2 * 0.45f * (1.0f - W.cloud * 0.75f) * (1.0f - t * 0.6f);
    float fl = lightningFlash * 0.55f;
    for (int k = 0; k < 3; k++) c[k] = clampf(mixf(W.hor[k], W.top[k], t) + W.sun[k] * glow + fl, 0, 1);
}

// ------------------------------------------------------------------ sky dome, sun, cloud deck
static void cloudLayer(GLuint tex, float alpha, float height, float tile, float speed)
{
    if (alpha < 0.01f) return;
    glBindTexture(GL_TEXTURE_2D, tex);
    float cc[3];
    for (int k = 0; k < 3; k++)
        cc[k] = clampf((W.amb[k] * 1.1f + W.dif[k] * 0.55f) * (1.0f - 0.35f * W.storm) + lightningFlash * 0.8f, 0, 1);
    const int N = 20;
    const float E = 9000.0f;
    float h = height - eyeY;
    for (int j = 0; j < N; j++)
    {
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= N; i++)
            for (int s = 0; s < 2; s++)
            {
                float gx = -E + 2 * E * i / N, gz = -E + 2 * E * (j + 1 - s) / N;
                float d = sqrtf(gx * gx + gz * gz);
                glColor4f(cc[0], cc[1], cc[2], alpha * (1.0f - smooth(2500.0f, 8800.0f, d)));
                glTexCoord2f((eyeX + gx - cloudOffX * speed) / tile, (eyeZ + gz - cloudOffZ * speed) / tile);
                glVertex3f(gx, h, gz);
            }
        glEnd();
    }
}
static void drawSky()
{
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glPushMatrix();
    glTranslatef(eyeX, eyeY, eyeZ);
    const int ST = 16, SL = 48;
    const float R = 8000.0f, e0 = -0.25f;
    float c[3];
    for (int a = 0; a < ST; a++)
    {
        glBegin(GL_QUAD_STRIP);
        for (int b = 0; b <= SL; b++)
        {
            float ph = b * TWO_PI / SL;
            for (int s = 0; s < 2; s++)
            {
                float e = e0 + (a + s) * (PI / 2 - e0) / ST;
                V3 d = mk(cosf(e) * cosf(ph), sinf(e), cosf(e) * sinf(ph));
                skyColorDir(d, c);
                glColor3f(c[0], c[1], c[2]);
                glVertex3f(d.x * R, d.y * R, d.z * R);
            }
        }
        glEnd();
    }
    V3 sd = mk(W.sdir[0], W.sdir[1], W.sdir[2]);
    float sunVis = (1.0f - 0.92f * W.cloud) * (1.0f - W.night * 0.7f);
    if (sunVis > 0.02f && sd.y > -0.05f)
    {
        V3 r = norm(cross(mk(0, 1, 0), sd)), u = cross(sd, r);
        V3 cc = scl(sd, R * 0.9f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        for (int layer = 0; layer < 2; layer++)
        {
            float rad = layer == 0 ? 600.0f : 45.0f;
            glBegin(GL_TRIANGLE_FAN);
            glColor4f(W.sun[0], W.sun[1], W.sun[2], (layer == 0 ? 0.45f : 1.0f) * sunVis);
            glVertex3f(cc.x, cc.y, cc.z);
            glColor4f(W.sun[0], W.sun[1], W.sun[2], (layer == 0 ? 0.0f : 0.9f) * sunVis);
            for (int k = 0; k <= 28; k++)
            {
                float a = k * TWO_PI / 28;
                glVertex3f(cc.x + (r.x * cosf(a) + u.x * sinf(a)) * rad, cc.y + (r.y * cosf(a) + u.y * sinf(a)) * rad, cc.z + (r.z * cosf(a) + u.z * sinf(a)) * rad);
            }
            glEnd();
        }
    }
    // two cloud layers, cross-faded when the weather changes
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    float lowA = smooth(0.4f, 0.9f, W.cloud);
    for (int pass = 0; pass < 2; pass++)
    {
        int t = pass == 0 ? wxPrev : wxTarget;
        float w = pass == 0 ? 1.0f - wxBlend : wxBlend;
        if (w < 0.01f) continue;
        cloudLayer(texCloud[t], w, 1600.0f, 3400.0f, 1.0f);
        cloudLayer(texCloud[t], w * lowA * 0.75f, 950.0f, 2100.0f, 1.5f);
    }
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_BLEND);
    glPopMatrix();
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}

// ------------------------------------------------------------------ ocean surface (polar LOD grid around the camera)
static float distEye2(float x, float z);
static void drawFerryReflection();
static const int SEA_SEG = 160;
static std::vector<float> seaRad, seaV, seaC, segC, segS;
static std::vector<GLuint> seaI;
static int seaRings = 0;
static void initSea()
{
    seaRad.clear();
    seaRad.push_back(0.0f);
    float r = 0.0f;
    while (r < 6500.0f)
    {
        r += 1.0f + 0.025f * r;
        seaRad.push_back(r);
    }
    seaRings = (int)seaRad.size();
    seaV.assign(seaRings * (SEA_SEG + 1) * 3, 0.0f);
    seaC.assign(seaRings * (SEA_SEG + 1) * 4, 1.0f);          // RGBA: alpha < 1 next to the ferry lets its reflection show
    segC.resize(SEA_SEG + 1);
    segS.resize(SEA_SEG + 1);
    for (int s = 0; s <= SEA_SEG; s++)
    {
        segC[s] = cosf(s * TWO_PI / SEA_SEG);
        segS[s] = sinf(s * TWO_PI / SEA_SEG);
    }
    seaI.resize((seaRings - 1) * (SEA_SEG + 1) * 2);
    for (int k = 0; k < seaRings - 1; k++)
        for (int s = 0; s <= SEA_SEG; s++)
        {
            seaI[(k * (SEA_SEG + 1) + s) * 2] = (k + 1) * (SEA_SEG + 1) + s;
            seaI[(k * (SEA_SEG + 1) + s) * 2 + 1] = k * (SEA_SEG + 1) + s;
        }
}
static float shoreFoam(float x, float z)
{
    float f = 0.0f;
    for (int i = 0; i < NUM_ISL; i++)
    {
        float dx = x - isl[i].x, dz = z - isl[i].z, d2 = dx * dx + dz * dz;
        if (d2 > sq(isl[i].r * 1.4f)) continue;
        float hb = islandH(i, dx, dz);
        if (hb > -3.0f) f = fmaxf(f, smooth(-3.0f, -0.3f, hb) * (0.55f + 0.45f * fastSin(simT * 1.1f - sqrtf(d2) * 0.35f)));
    }
    for (int i = 0; i < 2; i++)
    {
        float lx = portLX(i, x);
        if (lx < -BW_LEN - 20.0f) continue;
        float lz = portLZ(i, z), az = fabsf(lz);
        float dxs = lx < -BW_LEN ? lx + BW_LEN : (lx > 0.0f ? lx : 0.0f);
        float db = sqrtf(dxs * dxs + sq(az - BW_Z)) - 5.3f;
        if (db < 10.0f)
            f = fmaxf(f, (1.0f - smooth(0.0f, 10.0f, db)) * ((az > BW_Z || lx < -BW_LEN) ? 0.9f : 0.25f) * (0.6f + 0.4f * fastSin(simT * 1.4f + lx * 0.2f)));
        float e = lx - shoreOff(i, lz);
        if (e > -45.0f && e < 12.0f && !(az < BW_Z && lx > -BW_LEN))
        {
            float hb = portTerrainH(i, lx, lz);
            if (hb > -3.0f) f = fmaxf(f, smooth(-3.0f, -0.3f, hb) * (0.55f + 0.45f * fastSin(simT * 1.0f + lx * 0.3f)));
        }
    }
    return f;
}
static void drawSea()
{
    float cx = floorf(eyeX / 8.0f) * 8.0f, cz = floorf(eyeZ / 8.0f) * 8.0f;
    float fx = lookX - eyeX, fz = lookZ - eyeZ, fy = lookY - eyeY;
    float fl = sqrtf(fx * fx + fz * fz), full = sqrtf(fl * fl + fy * fy);
    bool cull = camMode != 2 && fl > 0.3f * full;
    if (fl > 1e-4f)
    {
        fx /= fl;
        fz /= fl;
    }
    V3 L = mk(W.sdir[0], W.sdir[1], W.sdir[2]);
    float sunVis = (1.0f - 0.88f * W.cloud) * smooth(-0.05f, 0.10f, L.y) * (1.0f - W.night * 0.8f);
    float whitecap = smooth(5.0f, 14.0f, W.wind);          // whitecaps start around Beaufort 4
    float wdc = cosf(W.windDir), wds = sinf(W.windDir), streak = smooth(12.0f, 18.0f, W.wind) * 0.35f;
    float shoreAmp = 0.35f + 0.65f * smooth(0.2f, 2.0f, seaHs);
    const float deep[3] = { 0.012f, 0.085f, 0.135f }, scat[3] = { 0.04f, 0.30f, 0.28f };
    float flash = lightningFlash * 0.5f;
    float fogC[3] = { clampf(W.hor[0] + flash, 0, 1), clampf(W.hor[1] + flash, 0, 1), clampf(W.hor[2] + flash, 0, 1) };
    const int stride = SEA_SEG + 1;
    // searchlight cone (the sea is shaded by hand, so we light it here ourselves)
    V3 slP = ferryXf(mk(4.75f, 12.45f, 0)), slD = norm(ferryDir(mk(1.0f, -0.10f, 0)));
    const float slCut = 0.974f;                             // cos 13 deg
    // water reflection: the sea becomes partly transparent around the ferry,
    // showing the mirrored ship that was drawn underneath it
    bool refl = fxOn && eyeY > 1.0f && distEye2(F.x, F.z) < 900.0f * 900.0f && !(useObj && haveObj);
    float fca = cosf(F.a), fsa = sinf(F.a);
    float bowX = F.x + fca * HL, bowZ = F.z + fsa * HL, stX = F.x - fca * HL, stZ = F.z - fsa * HL;
    for (int k = 0; k < seaRings; k++)
    {
        float r = seaRad[k];
        float rin = k > 0 ? seaRad[k - 1] : 0.0f, rout = k + 1 < seaRings ? seaRad[k + 1] : r;
        float sp = fmaxf(0.5f * (rout - rin), r * TWO_PI / SEA_SEG);
        float amul[NW];
        int nAct = 0;
        for (int i = 0; i < NW; i++)
        {
            amul[i] = smooth(2.2f, 3.8f, wv[i].lam / fmaxf(sp, 0.01f));
            if (amul[i] > 0.0f) nAct = i + 1;
        }
        bool nearRing = r < 1500.0f;
        float cullDot = r > 80.0f ? 0.35f : (r > 30.0f ? -0.3f : -2.0f);
        for (int s = 0; s <= SEA_SEG; s++)
        {
            float x = cx + r * segC[s], z = cz + r * segS[s];
            int o = (k * stride + s) * 3, oc = (k * stride + s) * 4;
            if (cull && (segC[s] * fx + segS[s] * fz) < cullDot)          // outside the view: skip shading
            {
                seaV[o] = x;
                seaV[o + 1] = 0.0f;
                seaV[o + 2] = z;
                seaC[oc] = fogC[0];
                seaC[oc + 1] = fogC[1];
                seaC[oc + 2] = fogC[2];
                seaC[oc + 3] = 1.0f;
                continue;
            }
            float shf = r < 4500.0f ? shelter(x, z) : 1.0f;
            float h = 0, gx = 0, gz = 0, ox = 0, oz = 0;
            for (int i = 0; i < nAct; i++)
            {
                const WaveC& c = wv[i];
                float a = c.a * amul[i] * shf;
                if (a < 1e-4f) continue;
                float ph = c.k * (c.dx * x + c.dz * z) - c.w * simT + c.ph0;
                float sn = fastSin(ph), cs = fastCos(ph);
                h += a * sn;
                float ka = a * c.k * cs;
                gx += ka * c.dx;
                gz += ka * c.dz;
                float hz = c.hz * amul[i] * shf * cs;          // Gerstner: water gathers toward the crests
                ox += hz * c.dx;
                oz += hz * c.dz;
            }
            float px = x + ox, pz = z + oz;
            V3 n = norm(mk(-gx, 1.0f, -gz));
            V3 v = norm(mk(eyeX - px, eyeY - h, eyeZ - pz));
            float ndv = fmaxf(dot(n, v), 0.0f);
            float f1 = 1.0f - ndv, f2 = f1 * f1;
            float fres = 0.02f + 0.98f * f2 * f2 * f1;          // Schlick Fresnel, water F0 = 0.02
            V3 rf = sub(scl(n, 2.0f * dot(n, v)), v);
            if (rf.y < 0.02f) rf.y = 0.02f;
            float t = sqrtf(rf.y);
            float mu = fmaxf(0.0f, dot(rf, L));
            float m2 = mu * mu, m4 = m2 * m2, m8 = m4 * m4, m16 = m8 * m8, m32 = m16 * m16, m64 = m32 * m32, m128 = m64 * m64, m256 = m128 * m128;
            float spec = (m256 * 4.0f + m32 * 0.12f) * sunVis;
            float glowS = m4 * m2 * 0.45f * (1.0f - W.cloud * 0.75f) * (1.0f - t * 0.6f);
            float diff = fmaxf(0.0f, dot(n, L));
            float crest = fmaxf(0.0f, h) / (seaHs * 0.5f + 0.15f);
            float sss = crest * 0.35f * (0.4f + 0.6f * fmaxf(0.0f, -dot(v, L))) * sunVis;   // light through thin crests
            float slope = sqrtf(gx * gx + gz * gz);
            // whitecaps: breaking crests (coverage grows ~U^3.4 with wind) + wind-aligned foam streaks in a gale
            float fo = whitecap * smooth(0.35f, 0.95f, crest) * smooth(0.004f, 0.05f, slope)
                       * (0.55f + 0.45f * fastSin(x * 0.21f + z * 0.17f + simT * 0.6f) * fastSin(x * 0.13f - z * 0.27f));
            if (streak > 0.0f)
            {
                float cw = -wds * x + wdc * z, aw = wdc * x + wds * z;
                fo += streak * smooth(0.6f, 0.95f, fastSin(cw * 0.35f + 1.7f * fastSin(aw * 0.012f)));
            }
            if (nearRing) fo = fmaxf(fo, shoreFoam(x, z) * shoreAmp);
            // shallow water over a char: sandy green-brown, with a little surf where it dries
            float shallow = 0.0f;
            for (int ci = 0; ci < NUM_CHAR; ci++)
            {
                if (fabsf(x - chars[ci].x) > chars[ci].rx * 1.4f || fabsf(z - chars[ci].z) > chars[ci].rx * 1.4f) continue;
                float depth = tideLevel - charH(ci, x, z);
                if (depth < 5.0f) shallow = fmaxf(shallow, (1.0f - fmaxf(depth, 0.0f) / 5.0f) * 0.7f);
                if (depth > -0.3f && depth < 0.7f) fo = fmaxf(fo, 0.45f * (1.0f - fabsf(depth - 0.2f) / 0.5f) * (0.6f + 0.4f * fastSin(simT * 1.3f + x * 0.15f)));
            }
            fo = clampf(fo, 0, 1);
            float spot = 0.0f;
            if (searchOn)
            {
                V3 sv = mk(px - slP.x, h - slP.y, pz - slP.z);
                float sd = len3(sv);
                float ca2 = dot(sv, slD) / fmaxf(sd, 0.1f);
                if (ca2 > slCut && sd < 900.0f)
                    spot = powf((ca2 - slCut) / (1.0f - slCut), 0.7f) * 140.0f / (sd + 40.0f) * (0.4f + 0.6f * fmaxf(0.0f, -dot(n, sv) / sd));
            }
            static const float shal[3] = { 0.34f, 0.40f, 0.28f }, spotC[3] = { 1.0f, 0.95f, 0.82f };
            for (int c = 0; c < 3; c++)
            {
                float body = deep[c] * lamb * (0.6f + 0.4f * diff) + scat[c] * sss;
                body = mixf(body, shal[c] * lamb, shallow);
                float sky = clampf(mixf(W.hor[c], W.top[c], t) + W.sun[c] * glowS + flash, 0, 1);
                float col = body * (1.0f - fres) + sky * fres + W.sun[c] * spec + spotC[c] * spot * 0.55f;
                seaC[oc + c] = mixf(col, 0.90f * lamb + 0.04f + spot * 0.5f, fo);
            }
            float alpha = 1.0f;
            if (refl)
            {
                float dseg = distSeg(px, pz, bowX, bowZ, stX, stZ, 0) - BH;
                if (dseg < 40.0f) alpha = 1.0f - (1.0f - smooth(2.0f, 38.0f, dseg)) * (0.22f + 0.40f * fres) * (1.0f - fo);
            }
            seaC[oc + 3] = alpha;
            seaV[o] = px;
            seaV[o + 1] = h;
            seaV[o + 2] = pz;
        }
    }
    glDisable(GL_LIGHTING);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, &seaV[0]);
    glColorPointer(4, GL_FLOAT, 0, &seaC[0]);
    if (refl)
    {
        // 1) the sea, opaque, without writing depth: the background for the reflection
        glDepthMask(GL_FALSE);
        for (int k = 0; k < seaRings - 1; k++)
            glDrawElements(GL_TRIANGLE_STRIP, (SEA_SEG + 1) * 2, GL_UNSIGNED_INT, &seaI[k * (SEA_SEG + 1) * 2]);
        glDepthMask(GL_TRUE);
        glDisableClientState(GL_COLOR_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
        glEnable(GL_LIGHTING);
        // 2) the mirrored ferry
        drawFerryReflection();
        // 3) the sea again, partly transparent next to the hull, so the mirror image shows through
        glDisable(GL_LIGHTING);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_COLOR_ARRAY);
        glVertexPointer(3, GL_FLOAT, 0, &seaV[0]);
        glColorPointer(4, GL_FLOAT, 0, &seaC[0]);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    for (int k = 0; k < seaRings - 1; k++)
        glDrawElements(GL_TRIANGLE_STRIP, (SEA_SEG + 1) * 2, GL_UNSIGNED_INT, &seaI[k * (SEA_SEG + 1) * 2]);
    glDisable(GL_BLEND);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);
    glEnable(GL_LIGHTING);
}

// ------------------------------------------------------------------ land, harbours, vessels
static float distEye2(float x, float z)
{
    return sq(x - eyeX) + sq(z - eyeZ);
}
static void drawWorldStatic()
{
    for (int i = 0; i < NUM_ISL; i++)
    {
        if (distEye2(isl[i].x, isl[i].z) > sq(7500.0f + isl[i].r)) continue;
        glPushMatrix();
        glTranslatef(isl[i].x, 0, isl[i].z);
        glCallList(dlIsl[i]);
        glPopMatrix();
    }
    float nl = nightLights();
    for (int i = 0; i < 2; i++)
    {
        glPushMatrix();
        glTranslatef(0, 0, ports[i].bz);
        glScalef((float)ports[i].side, 1, 1);
        glTranslatef(QUAY, 0, 0);
        glCallList(dlPort[i]);
        if (nl > 0.03f)
        {
            glDisable(GL_LIGHTING);
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(-2.0f, -6.0f);
            glColor3f(0.08f + 0.92f * nl, 0.14f + 0.66f * nl, 0.21f + 0.22f * nl);
            glCallList(dlTownLights[i]);
            glDisable(GL_POLYGON_OFFSET_FILL);
            glEnable(GL_LIGHTING);
        }
        glPopMatrix();
    }
    for (int i = 0; i < 2; i++)                    // ghat signboards (drawn unmirrored so the text reads)
    {
        glPushMatrix();
        signPose(i);
        glCallList(dlSign[i]);
        glPopMatrix();
    }
    static const GLuint* treeLists[3] = { &dlPalm, &dlConifer, &dlBroad };
    for (size_t i = 0; i < trees.size(); i++)
    {
        const Tree& t = trees[i];
        if (distEye2(t.x, t.z) > 2300.0f * 2300.0f) continue;
        glPushMatrix();
        glTranslatef(t.x, t.y, t.z);
        glRotatef(t.rot, 0, 1, 0);
        glScalef(t.sc, t.sc, t.sc);
        glCallList(*treeLists[t.type]);
        glPopMatrix();
    }
}
static void drawPortsDynamic()
{
    for (int i = 0; i < 2; i++)
    {
        int s = ports[i].side;
        float d2 = distEye2(portWX(i, 0), ports[i].bz);
        glPushMatrix();
        glTranslatef(0, 0, ports[i].bz);
        glScalef((float)s, 1, 1);
        glTranslatef(QUAY, 0, 0);
        // flag streams downwind; flutter frequency grows with wind speed
        cylY(22.0f, 2.5f, -15.0f, 0.08f, 0.06f, 12.0f, 0.85f, 0.85f, 0.88f);
        float wlx = s * cosf(W.windDir), wlz = sinf(W.windDir);
        float fdir = atan2f(wlz, wlx);
        glDisable(GL_LIGHTING);
        glPushMatrix();
        glTranslatef(22.0f, 0.0f, -15.0f);
        glRotatef(-fdir * DEG, 0, 1, 0);
        glColor3f((i == 0 ? 0.12f : 0.85f) * lamb, 0.50f * lamb, (i == 0 ? 0.85f : 0.18f) * lamb);
        glBegin(GL_QUAD_STRIP);
        float amp = 0.08f + 0.03f * W.wind, fr = 3.0f + W.wind * 0.45f;
        for (int k = 0; k <= 10; k++)
        {
            float t = k / 10.0f, wvv = sinf(simT * fr - t * 5.0f) * amp * t;
            glVertex3f(t * 3.0f, 14.4f, wvv);
            glVertex3f(t * 3.0f, 12.6f, wvv);
        }
        glEnd();
        glPopMatrix();
        glEnable(GL_LIGHTING);
        // pilot boat moored inside the basin
        {
            float bx = -40.0f, bz = 56.0f;
            float h = waveH(portWX(i, bx), ports[i].bz + bz);
            glPushMatrix();
            glTranslatef(bx, h, bz);
            glRotatef(sinf(simT * 0.9f + i) * 2.0f, 1, 0, 0);
            glCallList(dlPilot);
            glPopMatrix();
        }
        if (s > 0)
        {
            glPushMatrix();
            glTranslatef(60.0f, 34.3f, -105.0f);
            glRotatef(simT * 120.0f, 0, 1, 0);
            box(0, 0, 0, 4.0f, 0.25f, 0.4f, 0.95f, 0.95f, 0.96f);
            glPopMatrix();
        }
        if (d2 < 700.0f * 700.0f)
        {
            int q = std::min(waitQ[i], 120);
            for (int k = 0; k < q; k++)
            {
                float lx = 4.0f + (k / 16) * 0.95f + (hash2(k, i) - 0.5f) * 0.25f;
                float lz = -11.5f + (k % 16) * 1.45f + (hash2(k, i + 5) - 0.5f) * 0.3f;
                float yaw = 180.0f + (hash2(k, i + 9) - 0.5f) * 60.0f + sinf(simT * 0.3f + k) * 6.0f;
                personAt(lx, 2.5f, lz, yaw, k + i * 7, 1.62f + hash2(k, 33) * 0.28f);
            }
        }
        glPopMatrix();
    }
}
static void drawBuoys()
{
    for (size_t i = 0; i < buoys.size(); i++)
    {
        const Buoy& b = buoys[i];
        if (distEye2(b.x, b.z) > 2500.0f * 2500.0f) continue;
        float h = waveH(b.x, b.z);
        float sx = (waveH(b.x + 1.5f, b.z) - waveH(b.x - 1.5f, b.z)) / 3.0f;
        float sz = (waveH(b.x, b.z + 1.5f) - waveH(b.x, b.z - 1.5f)) / 3.0f;
        glPushMatrix();
        glTranslatef(b.x, h - 0.6f, b.z);
        glRotatef(-atanf(sx) * DEG * 0.8f, 0, 0, 1);
        glRotatef(atanf(sz) * DEG * 0.8f, 1, 0, 0);
        if (b.type == 0)
        {
            cylY(0, 0, 0, 1.0f, 1.0f, 2.6f, 0.80f, 0.12f, 0.10f);
            capY(0, 2.6f, 0, 1.0f, 0.80f, 0.12f, 0.10f);
            cylY(0, 2.6f, 0, 0.12f, 0.12f, 1.4f, 0.2f, 0.2f, 0.2f);
            cylY(0, 4.0f, 0, 0.35f, 0.35f, 0.6f, 0.80f, 0.12f, 0.10f);
            capY(0, 4.6f, 0, 0.35f, 0.80f, 0.12f, 0.10f);
        }
        else if (b.type == 1)
        {
            cylY(0, 0, 0, 1.0f, 0.25f, 3.0f, 0.10f, 0.55f, 0.22f);
            cylY(0, 2.9f, 0, 0.12f, 0.12f, 1.1f, 0.2f, 0.2f, 0.2f);
            glColor3f(0.10f, 0.55f, 0.22f);
            glPushMatrix();
            glTranslatef(0, 4.0f, 0);
            glRotatef(-90, 1, 0, 0);
            glutSolidCone(0.4, 0.7, 10, 1);
            glPopMatrix();
        }
        else
        {
            cylY(0, 0, 0, 0.9f, 0.9f, 2.4f, 0.95f, 0.82f, 0.10f);
            capY(0, 2.4f, 0, 0.9f, 0.95f, 0.82f, 0.10f);
            cylY(0, 2.4f, 0, 0.12f, 0.12f, 1.4f, 0.2f, 0.2f, 0.2f);
            glPushMatrix();
            glTranslatef(0, 4.2f, 0);
            glRotatef(45, 0, 0, 1);
            box(0, 0, 0, 0.9f, 0.15f, 0.15f, 0.95f, 0.82f, 0.10f);
            glRotatef(90, 0, 0, 1);
            box(0, 0, 0, 0.9f, 0.15f, 0.15f, 0.95f, 0.82f, 0.10f);
            glPopMatrix();
        }
        glPopMatrix();
    }
}
static void drawShips()
{
    for (int i = 0; i < NUM_SHIPS; i++)
    {
        const Ship& s = ships[i];
        if (distEye2(s.x, s.z) > 6500.0f * 6500.0f) continue;
        glPushMatrix();
        glTranslatef(s.x, s.heave, s.z);
        glRotatef(-s.a * DEG, 0, 1, 0);
        glRotatef(s.pitch * DEG, 0, 0, 1);
        glRotatef(s.roll * DEG, 1, 0, 0);
        static const GLuint* lists[8] = { &dlContainerShip, &dlCarCarrier, &dlYacht, &dlTrawler, &dlBdTrawler, &dlNouka, &dlSpeedboat, &dlRivalLaunch };
        glCallList(*lists[s.type]);
        glPopMatrix();
    }
    // the late passengers' dinghy
    if (lateState != 0)
    {
        float h = waveH(lateX, lateZ);
        glPushMatrix();
        glTranslatef(lateX, h, lateZ);
        glRotatef(-lateA * DEG, 0, 1, 0);
        glRotatef(sinf(simT * 2.3f) * 3.0f + (lateSpd > 3.0f ? -4.0f : 0.0f), 0, 0, 1);
        glCallList(dlDinghy);
        int n = lateState == 3 ? 0 : lateN;
        for (int k = 0; k < n; k++)
        {
            float x = -1.2f + k * 0.9f, z = (k % 2) ? 0.35f : -0.35f;
            if (lateState == 1 && k == 0)                     // one of them stands up and waves frantically
                walkerAt(x, 0.5f, z, 90.0f, 50 + k, 1.70f, simT * 9.0f);
            else personAt(x, 0.35f, z, 90.0f, 50 + k, 1.62f);
        }
        glPopMatrix();
    }
}
// hilsa nets: a line of floats on the surface with a flagged bamboo pole at each end,
// and the fisherman's boat nearby. A torn net drifts apart around the tear.
static void drawNets()
{
    for (int n = 0; n < NUM_NETS; n++)
    {
        const Net& net = nets[n];
        float mx = (net.ax + net.bx) * 0.5f, mz = (net.az + net.bz) * 0.5f;
        if (distEye2(mx, mz) > 1800.0f * 1800.0f) continue;
        float dx = net.bx - net.ax, dz = net.bz - net.az, L = sqrtf(dx * dx + dz * dz);
        float nx = -dz / L, nz = dx / L;                  // sideways direction for the drift
        int cnt = (int)(L / 7.0f);
        std::vector<V3> pts;
        for (int k = 0; k <= cnt; k++)
        {
            float t = (float)k / cnt, x = net.ax + dx * t, z = net.az + dz * t;
            if (net.torn)
            {
                float d = t - net.tearAt, w = expf(-d * d * 60.0f), spread = fminf(15.0f, net.tornT * 0.6f);
                x += nx * w * spread * (d > 0 ? 1.0f : -1.0f) + dx / L * (d > 0 ? 1.0f : -1.0f) * w * spread * 0.6f;
                z += nz * w * spread * (d > 0 ? 1.0f : -1.0f) + dz / L * (d > 0 ? 1.0f : -1.0f) * w * spread * 0.6f;
            }
            pts.push_back(mk(x, waveH(x, z) + 0.12f, z));
        }
        glDisable(GL_LIGHTING);
        glColor3f(0.55f * lamb, 0.50f * lamb, 0.40f * lamb);
        glBegin(GL_LINES);
        for (int k = 0; k + 1 < (int)pts.size(); k++)
        {
            if (net.torn && fabsf((float)k / cnt - net.tearAt) < 0.5f / cnt + 0.01f) continue;   // the gap
            glVertex3f(pts[k].x, pts[k].y, pts[k].z);
            glVertex3f(pts[k + 1].x, pts[k + 1].y, pts[k + 1].z);
        }
        glEnd();
        glEnable(GL_LIGHTING);
        for (size_t k = 0; k < pts.size(); k++)
        {
            if (k % 2) glColor3f(0.98f, 0.45f, 0.08f);
            else glColor3f(0.95f, 0.95f, 0.92f);
            ellAt(pts[k].x, pts[k].y, pts[k].z, 0.55f, 0.38f, 0.55f, 7, 4);
        }
        for (int e = 0; e < 2; e++)                        // marker poles with black flags
        {
            float x = e ? net.bx : net.ax, z = e ? net.bz : net.az, h = waveH(x, z);
            cylY(x, h - 0.3f, z, 0.06f, 0.05f, 3.2f, 0.55f, 0.45f, 0.25f);
            glColor3f(0.05f, 0.05f, 0.05f);
            glNormal3f(0, 0, 1);
            glBegin(GL_QUADS);
            glVertex3f(x, h + 2.9f, z);
            glVertex3f(x, h + 2.3f, z);
            glVertex3f(x + 0.9f, h + 2.4f + sinf(simT * 5.0f) * 0.05f, z);
            glVertex3f(x + 0.9f, h + 2.9f + sinf(simT * 5.0f) * 0.05f, z);
            glEnd();
        }
        // the fisherman's nouka, moored off one end of the net
        float bx = net.ax + nx * 25.0f, bz = net.az + nz * 25.0f, bh = waveH(bx, bz);
        glPushMatrix();
        glTranslatef(bx, bh, bz);
        glRotatef(-atan2f(dz, dx) * DEG, 0, 1, 0);
        glRotatef(sinf(simT * 1.4f + n) * 4.0f, 1, 0, 0);
        glCallList(dlNouka);
        glPopMatrix();
        if (net.angryT > 0.0f)                              // the fisherman jumps up and down, furious
            walkerAt(bx, bh + 0.8f + fabsf(sinf(simT * 9.0f)) * 0.35f, bz, -atan2f(F.z - bz, F.x - bx) * DEG, 77, 1.68f, simT * 16.0f);
    }
}
static void drawChars()
{
    for (int i = 0; i < NUM_CHAR; i++)
    {
        if (distEye2(chars[i].x, chars[i].z) > 6000.0f * 6000.0f) continue;
        glPushMatrix();
        glTranslatef(chars[i].x, -tideLevel, chars[i].z);
        glCallList(dlChar[i]);
        glPopMatrix();
    }
}
static void drawGulls()
{
    for (int i = 0; i < NUM_GULLS; i++)
        if (distEye2(gulls[i].x, gulls[i].z) < 900.0f * 900.0f) drawGull(gulls[i]);
}

// ------------------------------------------------------------------ the ferry (dynamic parts)
static void drawRampAndWalkers()
{
    const float px = HL - 0.6f, py = ferryDeckY(HL - 0.6f), RL = 7.5f;
    float quayY = 2.62f - F.heave;
    float dep = asinf(clampf((quayY - py) / RL, -0.9f, 0.9f)) * DEG;
    float ang = mixf(180.0f, dep, smooth(0.0f, 1.0f, F.ramp));
    glPushMatrix();
    glTranslatef(px, py, 0);
    glRotatef(ang, 0, 0, 1);
    box(RL * 0.5f, 0, 0, RL, 0.3f, 4.6f, 0.42f, 0.43f, 0.45f);
    for (int sg = -1; sg <= 1; sg += 2)
    {
        box(RL * 0.5f, 0.55f, sg * 2.25f, RL, 0.07f, 0.07f, 0.95f, 0.80f, 0.10f);
        for (int k = 0; k <= 4; k++) box(k * RL / 4, 0.28f, sg * 2.25f, 0.06f, 0.55f, 0.06f, 0.95f, 0.80f, 0.10f);
    }
    glPopMatrix();
    if (!(phase == 1 && F.ramp >= 1.0f && (stage == 0 || stage == 1))) return;
    float ra = dep / DEG;
    V3 P[4] = { mk(px + RL * cosf(ra) + 9.0f, quayY, 0), mk(px + RL * cosf(ra), quayY + 0.15f, 0), mk(px, py + 0.15f, 0), mk(8.6f, ferryDeckY(8.6f), 0) };
    float seg[3], tot = 0;
    for (int k = 0; k < 3; k++)
    {
        seg[k] = len3(sub(P[k + 1], P[k]));
        tot += seg[k];
    }
    if (stage == 1 && waitQ[curPort] == 0) return;
    for (int k = 0; k < 8; k++)
    {
        float t = fmodf(simT * 0.09f * gwidth * 0.5f + k / 8.0f, 1.0f);
        if (stage == 0) t = 1.0f - t;
        float d = t * tot;
        int sgi = 0;
        while (sgi < 2 && d > seg[sgi])
        {
            d -= seg[sgi];
            sgi++;
        }
        V3 p = add(P[sgi], scl(sub(P[sgi + 1], P[sgi]), clampf(d / seg[sgi], 0, 1)));
        float z = ((k % 3) - 1) * 1.1f;
        walkerAt(p.x, p.y, z, stage == 1 ? 180.0f : 0.0f, k + 40, 1.72f, simT * 7.0f + k);
    }
}
static const float GREEN_SKIN[3] = { 0.55f, 0.80f, 0.38f };
static void sickPersonAt(float x, float y, float z, int side, int id, float h, float bob)
{
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(side > 0 ? -90.0f : 90.0f, 0, 1, 0);           // face out over the rail
    glTranslatef(0, 0.5f * h, 0);
    glRotatef(-38.0f - 8.0f * bob, 0, 0, 1);                  // and lean over it
    glTranslatef(0, -0.5f * h, 0);
    glScalef(h, h, h);
    skinOverride = GREEN_SKIN;
    personGeom(id * 7 + 3, 0.0f);
    skinOverride = 0;
    glPopMatrix();
}
static void goatPathPos(float t, float& x, float& z, float& yaw)
{
    x = 11.0f + 2.3f * sinf(t * 1.3f);                   // round and round the foredeck, clear of the winch
    z = 2.5f * sinf(t * 2.1f);
    float dx = 2.3f * 1.3f * cosf(t * 1.3f), dz = 2.5f * 2.1f * cosf(t * 2.1f);
    yaw = atan2f(dz, dx);
}
static void drawBangladeshFlag(float lx, float ly, float lz, float L, float awLong, float awLat, float windSpd)
{
    float fa = atan2f(awLat, awLong);
    float Hh = L * 0.6f, amp = 0.04f + 0.012f * windSpd, fr = 3.0f + windSpd * 0.45f;
    glDisable(GL_LIGHTING);
    glPushMatrix();
    glTranslatef(lx, ly, lz);
    glRotatef(-fa * DEG, 0, 1, 0);
    glColor3f(0.0f, 0.42f * lamb, 0.31f * lamb);
    glBegin(GL_QUAD_STRIP);
    for (int k = 0; k <= 12; k++)
    {
        float t = k / 12.0f, w = sinf(simT * fr - t * 5.0f) * amp * L * t;
        glVertex3f(t * L, Hh * 0.5f, w);
        glVertex3f(t * L, -Hh * 0.5f, w);
    }
    glEnd();
    // red disc, slightly towards the hoist (centre at 9/20 of the length, radius 1/5)
    float tc = 0.45f, wc = sinf(simT * fr - tc * 5.0f) * amp * L * tc;
    glColor3f(0.96f * lamb, 0.16f * lamb, 0.25f * lamb);
    for (int sd = -1; sd <= 1; sd += 2)
    {
        glBegin(GL_TRIANGLE_FAN);
        glVertex3f(tc * L, 0, wc + sd * 0.012f);
        for (int k = 0; k <= 20; k++)
        {
            float a = k * TWO_PI / 20, x = tc * L + cosf(a) * 0.2f * L, t = x / L;
            glVertex3f(x, sinf(a) * 0.2f * L, sinf(simT * fr - t * 5.0f) * amp * L * t + sd * 0.012f);
        }
        glEnd();
    }
    glPopMatrix();
    glEnable(GL_LIGHTING);
}
static void drawFerry(bool refl)
{
    glPushMatrix();
    glTranslatef(F.x, F.heave, F.z);
    glRotatef(-F.a * DEG, 0, 1, 0);
    glRotatef(F.pitch * DEG, 0, 0, 1);
    glRotatef(F.roll * DEG, 1, 0, 0);
    if (useObj && haveObj)
    {
        glPushMatrix();
        glRotatef(objRot * 90.0f, 0, 1, 0);
        glCallList(dlObj);
        glPopMatrix();
    }
    else
    {
        glCallList(dlFerry);
        glPushMatrix();
        glTranslatef(-HL + 0.7f, -1.3f, 0);
        glRotatef(-F.rudder * DEG, 0, 1, 0);
        box(-0.8f, 0, 0, 1.6f, 2.0f, 0.18f, 0.50f, 0.12f, 0.10f);
        glPopMatrix();
        glPushMatrix();
        glTranslatef(3.8f, 11.85f, 0);
        glRotatef(simT * 144.0f, 0, 1, 0);                      // 24 rpm X-band scanner
        box(0, 0, 0, 0.28f, 0.2f, 2.8f, 0.95f, 0.95f, 0.96f);
        glPopMatrix();
        // collision scrapes: rusty dents on the hull plating
        float sa = clampf(hullDamage / 15.0f, 0.0f, 1.0f);
        if (sa > 0.0f && !scrapes.empty())
        {
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(-1.0f, -3.0f);
            for (size_t i = 0; i < scrapes.size(); i++)
            {
                const Scrape& sc = scrapes[i];
                const int NU = 5, NS = 4;
                for (int iu = 0; iu < NU; iu++)
                {
                    glBegin(GL_QUAD_STRIP);
                    for (int is = 0; is <= NS; is++)
                        for (int q = 0; q < 2; q++)
                        {
                            float u = clampf(sc.u + sc.size * (-1.0f + 2.0f * (iu + q) / NU), -0.99f, 0.99f);
                            float ss = clampf(sc.s + 0.13f * (-1.0f + 2.0f * is / NS), 0.05f, 0.95f);
                            V3 pnt = hullPt(ferryHull, u, ss, sc.side), n = hullNrm(ferryHull, u, ss, sc.side);
                            float dent = 0.10f * sinf(PI * is / NS) * sinf(PI * (iu + q) / NU);
                            pnt = add(pnt, scl(n, 0.025f - dent));
                            float rr = hash2((int)(i * 31 + iu + q), is);
                            glNormal3f(n.x, n.y + 0.3f * (rr - 0.5f), n.z);
                            glColor3f(mixf(0.75f, 0.42f + 0.15f * rr, sa), mixf(0.75f, 0.22f + 0.08f * rr, sa), mixf(0.75f, 0.12f, sa));
                            glVertex3f(pnt.x, pnt.y, pnt.z);
                        }
                    glEnd();
                }
            }
            glDisable(GL_POLYGON_OFFSET_FILL);
        }
        drawRampAndWalkers();
        float nl = nightLights();
        if (nl > 0.02f)
        {
            glDisable(GL_LIGHTING);
            glColor3f(0.08f + 0.92f * nl, 0.14f + 0.70f * nl, 0.21f + 0.26f * nl);
            ferryWindows(0.03f);
            glEnable(GL_LIGHTING);
        }
        // Bangladesh flag on the stern staff, streaming with the apparent wind
        {
            float ca = cosf(F.a), sa2 = sinf(F.a);
            float wx = cosf(W.windDir) * W.wind * gust - (ca * F.u - sa2 * F.v);
            float wz = sinf(W.windDir) * W.wind * gust - (sa2 * F.u + ca * F.v);
            float awL = wx * ca + wz * sa2, awT = -wx * sa2 + wz * ca;
            drawBangladeshFlag(-20.2f, ferryDeckY(-20.2f) + 4.9f, 0, 2.0f, awL, awT, sqrtf(wx * wx + wz * wz));
        }
        // passengers: aft promenade, sun deck, then the main-deck galleries
        int shown = std::min(onBoard, 55);
        int nSick = (phase == 0 && comfort < 40.0f) ? std::min(shown, 2 + (int)((40.0f - comfort) / 40.0f * 8.0f)) : 0;
        for (int k = 0; k < shown; k++)
        {
            float x, y, z;
            if (k < 16)
            {
                x = -15.3f + (k / 4) * 0.62f;
                z = -1.6f + (k % 4) * 1.05f;
                y = 6.1f;
            }
            else if (k < 31)
            {
                int j = k - 16;
                x = -12.6f + (j / 5) * 0.55f;
                z = -3.3f + (j % 5) * 1.65f;
                y = 8.65f;
            }
            else
            {
                int j = k - 31;
                if (j % 3 == 0 && j / 3 < nSick) continue;     // that spot at the rail is taken by a seasick passenger
                x = -14.6f + (j / 2) * 1.9f;
                z = (j % 2) ? 3.85f : -3.85f;
                y = 3.27f;
            }
            float yaw = (z > 0 ? -90.0f : 90.0f) + (hash2(k, 12) - 0.5f) * 120.0f;
            personAt(x, y, z, yaw, k, 1.62f + hash2(k, 4) * 0.25f);
        }
        for (int i = 0; i < nSick; i++)                        // spread along both rails
        {
            int j = i * 3, side = (j % 2) ? 1 : -1;
            sickPersonAt(-14.6f + (j / 2) * 1.9f, 3.27f, side * 3.95f, side, i + 70, 1.62f + hash2(i, 9) * 0.2f,
                         0.5f + 0.5f * sinf(simT * 1.7f + i));
        }
        // the goat (tied up, or loose and pursued) and a crate of chickens
        if (goatOn)
        {
            float gx, gz, gyaw;
            if (goatLoose)
            {
                goatPathPos(goatT, gx, gz, gyaw);
                for (int c = 1; c <= 2; c++)
                {
                    float cx, cz, cyaw;
                    goatPathPos(goatT - 0.55f * c, cx, cz, cyaw);
                    walkerAt(cx, ferryDeckY(cx), cz * 0.9f, -cyaw * DEG, 20 + c, 1.70f, simT * 11.0f + c);
                }
            }
            else
            {
                gx = 11.6f;
                gz = 2.2f;
                gyaw = PI + sinf(goatT * 2.0f) * 0.6f;
            }
            glPushMatrix();
            glTranslatef(gx, ferryDeckY(gx), gz);
            glRotatef(-gyaw * DEG, 0, 1, 0);
            glScalef(1.3f, 1.3f, 1.3f);
            goatGeom(goatLoose ? simT * 14.0f : goatT * 3.0f, goatLoose ? 1.0f : 0.15f);
            glPopMatrix();
            if (!goatLoose)                                    // tether to the bitt
            {
                glDisable(GL_LIGHTING);
                glColor3f(0.55f * lamb, 0.45f * lamb, 0.30f * lamb);
                glBegin(GL_LINES);
                glVertex3f(gx + 0.7f * cosf(gyaw), ferryDeckY(gx) + 1.0f, gz + 0.7f * sinf(gyaw));
                glVertex3f(9.0f, ferryDeckY(9.0f) + 0.3f, 3.6f);
                glEnd();
                glEnable(GL_LIGHTING);
            }
        }
        if (chickensOn)
        {
            glPushMatrix();
            glTranslatef(10.6f, ferryDeckY(10.6f), -2.0f);
            chickenCrate();
            glPopMatrix();
        }
        if (phase == 1 && F.ramp > 0.5f && !refl)                // mooring lines to the quay bollards
        {
            glDisable(GL_LIGHTING);
            glColor3f(0.85f * lamb, 0.80f * lamb, 0.65f * lamb);
            glLineWidth(2.0f);
            for (int sg = -1; sg <= 1; sg += 2)
            {
                V3 a = mk(16.5f, ferryDeckY(16.5f) + 0.6f, sg * 2.0f), b = mk(HL + 1.5f + 1.7f, 3.2f - F.heave, sg * 12.0f);
                glBegin(GL_LINE_STRIP);
                for (int k = 0; k <= 8; k++)
                {
                    float t = k / 8.0f;
                    V3 p = add(a, scl(sub(b, a), t));
                    p.y -= sinf(t * PI) * 0.8f;
                    glVertex3f(p.x, p.y, p.z);
                }
                glEnd();
            }
            glLineWidth(1.0f);
            glEnable(GL_LIGHTING);
        }
    }
    glPopMatrix();
}

// ------------------------------------------------------------------ wake decals, particles, rain, lightning
static void drawFoam()
{
    if (foam.empty()) return;
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texFoam);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-2.0f, -4.0f);
    float fc = clampf(0.92f * lamb + 0.04f, 0, 1);
    static const float cs[4][2] = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } };
    glBegin(GL_QUADS);
    for (size_t i = 0; i < foam.size(); i++)
    {
        const Foam& f = foam[i];
        float lf = f.age / f.life;
        float a = f.alpha * powf(1.0f - lf, 1.3f) * smooth(0.0f, 0.4f, f.age);
        if (a < 0.01f || distEye2(f.x, f.z) > 1800.0f * 1800.0f) continue;
        float c = cosf(f.rot * 0.01745f), s = sinf(f.rot * 0.01745f), hs = f.size * 0.5f;
        glColor4f(fc, fc, fc * 1.02f, a);
        for (int k = 0; k < 4; k++)
        {
            float ux = cs[k][0] * hs, uz = cs[k][1] * hs;
            float wx = f.x + ux * c - uz * s, wz = f.z + ux * s + uz * c;
            glTexCoord2f(cs[k][0] * 0.5f + 0.5f, cs[k][1] * 0.5f + 0.5f);
            glVertex3f(wx, waveH(wx, wz) + 0.12f, wz);
        }
    }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_TEXTURE_2D);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}
static void billboardAxes(V3& R, V3& U)
{
    float m[16];
    glGetFloatv(GL_MODELVIEW_MATRIX, m);
    R = mk(m[0], m[4], m[8]);
    U = mk(m[1], m[5], m[9]);
}
static void drawParticles()
{
    if (parts.empty()) return;
    static std::vector<std::pair<float, int> > ord;
    ord.clear();
    for (size_t i = 0; i < parts.size(); i++) ord.push_back(std::make_pair(-(sq(parts[i].x - eyeX) + sq(parts[i].y - eyeY) + sq(parts[i].z - eyeZ)), (int)i));
    std::sort(ord.begin(), ord.end());
    V3 R, U;
    billboardAxes(R, U);
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texSoft);
    glBegin(GL_QUADS);
    for (size_t n = 0; n < ord.size(); n++)
    {
        const Particle& p = parts[ord[n].second];
        float lf = p.age / p.life, a;
        if (p.type == 0)
        {
            a = 0.16f * powf(1.0f - lf, 1.6f) * smooth(0.0f, 0.4f, p.age);
            glColor4f(0.52f * lamb + 0.03f, 0.53f * lamb + 0.03f, 0.55f * lamb + 0.03f, a);
        }
        else if (p.type == 1)
        {
            a = 0.65f * (1.0f - lf);
            glColor4f(0.95f * lamb, 0.96f * lamb, 0.98f * lamb, a);
        }
        else
        {
            a = 0.55f * (1.0f - lf);
            glColor4f(0.92f * lamb, 0.95f * lamb, 0.98f * lamb, a);
        }
        float s = p.size;
        V3 c = mk(p.x, p.y, p.z);
        V3 q0 = sub(sub(c, scl(R, s)), scl(U, s)), q1 = sub(add(c, scl(R, s)), scl(U, s));
        V3 q2 = add(add(c, scl(R, s)), scl(U, s)), q3 = add(sub(c, scl(R, s)), scl(U, s));
        glTexCoord2f(0, 0);
        glVertex3f(q0.x, q0.y, q0.z);
        glTexCoord2f(1, 0);
        glVertex3f(q1.x, q1.y, q1.z);
        glTexCoord2f(1, 1);
        glVertex3f(q2.x, q2.y, q2.z);
        glTexCoord2f(0, 1);
        glVertex3f(q3.x, q3.y, q3.z);
    }
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}
static inline float wrapf(float v, float m)
{
    return v - floorf(v / m) * m;
}
static void drawRain()
{
    if (W.rain < 0.03f) return;
    int N = (int)(W.rain * 2600.0f);
    float wx = cosf(W.windDir) * W.wind * gust * 0.9f, wz = sinf(W.windDir) * W.wind * gust * 0.9f, vy = -9.0f;
    const float B = 60.0f, H = 40.0f, l = 0.035f;
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    float c = 0.55f * lamb + 0.12f + lightningFlash * 0.4f;
    glColor4f(c, c * 1.04f, c * 1.12f, 0.30f);
    glBegin(GL_LINES);
    for (int k = 0; k < N; k++)
    {
        float t = simT + hash2(k, 5) * 10.0f;
        float px = eyeX - B + wrapf(hash2(k, 13) * 2 * B + wx * t - eyeX + B, 2 * B);
        float pz = eyeZ - B + wrapf(hash2(k, 29) * 2 * B + wz * t - eyeZ + B, 2 * B);
        float py = eyeY - H * 0.5f + wrapf(hash2(k, 47) * H + vy * t - eyeY + H * 0.5f, H);
        glVertex3f(px, py, pz);
        glVertex3f(px - wx * l, py - vy * l, pz - wz * l);
    }
    glEnd();
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}
static void drawBolt()
{
    if (boltT <= 0.0f || bolt.empty()) return;
    if (fmodf(boltT, 0.12f) < 0.04f) return;              // flicker (return strokes)
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    for (int pass = 0; pass < 2; pass++)
    {
        glLineWidth(pass == 0 ? 9.0f : 2.5f);
        glColor4f(0.75f, 0.70f, 1.0f, pass == 0 ? 0.25f : 1.0f);
        glBegin(GL_LINE_STRIP);
        for (size_t k = 0; k < bolt.size(); k++) glVertex3f(bolt[k].x, bolt[k].y, bolt[k].z);
        glEnd();
        glBegin(GL_LINE_STRIP);
        for (size_t k = 0; k < bolt2.size(); k++) glVertex3f(bolt2[k].x, bolt2[k].y, bolt2[k].z);
        glEnd();
    }
    glLineWidth(1.0f);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}

// ------------------------------------------------------------------ navigation lights & lamps (additive glow sprites)
static void addGlow(V3 p, float r, float g, float b, float size)
{
    Glow G = { p.x, p.y, p.z, r, g, b, size };
    glows.push_back(G);
}
// sectors per COLREG Annex I: masthead 225 deg ahead, sidelights 112.5 deg each side, sternlight 135 deg astern
static void navLight(V3 wp, V3 fwd, V3 stbd, int kind, float inten)
{
    if (inten < 0.01f) return;
    V3 d = sub(mk(eyeX, eyeY, eyeZ), wp);
    float rb = atan2f(dot(d, stbd), dot(d, fwd)) * DEG;
    bool vis = false;
    float r = 1.0f, g = 0.96f, b = 0.88f;
    switch (kind)
    {
    case 0:
        vis = fabsf(rb) <= 112.5f;
        break;
    case 1:
        vis = rb >= -1.0f && rb <= 112.5f;
        r = 0.2f;
        g = 1.0f;
        b = 0.45f;
        break;
    case 2:
        vis = rb <= 1.0f && rb >= -112.5f;
        r = 1.0f;
        g = 0.15f;
        b = 0.10f;
        break;
    case 3:
        vis = fabsf(rb) >= 112.5f;
        break;
    case 5:
        vis = true;                                 // all-round white
        r = 1.0f;
        g = 0.85f;
        b = 0.55f;
        break;
    default:
        vis = true;
        r = 1.0f;
        g = 0.2f;
        b = 0.15f;
        break;
    }
    if (vis) addGlow(wp, r * inten, g * inten, b * inten, 1.3f);
}
static void collectGlows()
{
    glows.clear();
    float nl = nightLights();
    float navI = fmaxf(nl, smooth(4000.0f, 1500.0f, W.vis)) * 1.1f;
    // ferry
    {
        V3 fw = ferryDir(mk(1, 0, 0)), sb = ferryDir(mk(0, 0, 1));
        navLight(ferryXf(mk(1.5f, 17.8f, 0)), fw, sb, 0, navI);
        navLight(ferryXf(mk(3.4f, 9.4f, 5.45f)), fw, sb, 1, navI);
        navLight(ferryXf(mk(3.4f, 9.4f, -5.45f)), fw, sb, 2, navI);
        navLight(ferryXf(mk(-HL + 0.3f, 4.6f, 0)), fw, sb, 3, navI);
        // festival lights along both deck edges, chasing in red, green, yellow, blue and white
        if (nl > 0.1f && distEye2(F.x, F.z) < 2500.0f * 2500.0f)
        {
            static const float lc[5][3] = { {1.0f, 0.15f, 0.1f}, {0.2f, 1.0f, 0.3f}, {1.0f, 0.85f, 0.1f}, {0.25f, 0.45f, 1.0f}, {1.0f, 1.0f, 0.95f} };
            int chase = (int)(simT * 4.0f);
            for (int row = 0; row < 2; row++)
                for (int k = 0; k < 12; k++)
                    for (int sg = -1; sg <= 1; sg += 2)
                    {
                        float x = row == 0 ? -16.0f + k * 2.1f : -12.8f + k * 1.5f;
                        V3 p = ferryXf(mk(x, row == 0 ? 5.78f : 8.40f, sg * (row == 0 ? 4.50f : 4.35f)));
                        const float* c = lc[(k + chase + row) % 5];
                        float in = nl * 0.65f;
                        addGlow(p, c[0] * in, c[1] * in, c[2] * in, 0.45f);
                    }
        }
        if (searchOn) addGlow(ferryXf(mk(4.75f, 12.45f, 0)), 1.6f, 1.5f, 1.25f, 1.6f);
    }
    // ghat signboard flood lamps and the net-boats' lanterns
    if (nl > 0.1f)
    {
        for (int i = 0; i < 2; i++)
            for (int sg = -1; sg <= 1; sg += 2)
            {
                V3 p = mk(portWX(i, 10.4f), 18.0f, ports[i].bz + 56.0f + sg * 7.0f);
                addGlow(p, 1.0f * nl, 0.95f * nl, 0.80f * nl, 1.3f);
            }
        for (int n = 0; n < NUM_NETS; n++)
        {
            float dx = nets[n].bx - nets[n].ax, dz = nets[n].bz - nets[n].az, L = sqrtf(dx * dx + dz * dz);
            float bx = nets[n].ax - dz / L * 25.0f, bz = nets[n].az + dx / L * 25.0f;
            addGlow(mk(bx, waveH(bx, bz) + 2.2f, bz), 1.0f * nl, 0.75f * nl, 0.35f * nl, 0.9f);
        }
    }
    for (int i = 0; i < NUM_SHIPS; i++)
    {
        const Ship& s = ships[i];
        if (distEye2(s.x, s.z) > 6000.0f * 6000.0f) continue;
        V3 fw = poseXform(0, 0, 0, s.a, s.pitch, s.roll, mk(1, 0, 0)), sb = poseXform(0, 0, 0, s.a, s.pitch, s.roll, mk(0, 0, 1));
        float L = s.len, B = s.beam;
        if (s.type == 5)                               // a country boat shows a single hurricane lantern
        {
            navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(-1.0f, 2.6f, 0)), fw, sb, 5, navI * 0.8f);
            continue;
        }
        if (s.type == 7)                               // the rival launch carries the same lights as our ferry
        {
            navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(1.5f, 17.8f, 0)), fw, sb, 0, navI);
            navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(3.4f, 9.4f, 5.45f)), fw, sb, 1, navI);
            navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(3.4f, 9.4f, -5.45f)), fw, sb, 2, navI);
            navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(-HL + 0.3f, 4.6f, 0)), fw, sb, 3, navI);
            continue;
        }
        static const float mhT[7] = { 34.0f, 40.0f, 16.0f, 9.5f, 8.0f, 0.0f, 2.6f };
        static const float syT[7] = { 25.0f, 25.0f, 1.6f, 5.2f, 3.5f, 0.0f, 1.4f };
        float mh = mhT[s.type], sy = syT[s.type];
        float sx = s.type == 0 ? -54.0f : (s.type == 1 ? 58.0f : 0.0f);
        navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(L * 0.3f, mh * (s.type < 2 ? 0.75f : 1.0f), 0)), fw, sb, 0, navI);
        if (s.type < 2) navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(-L * 0.3f, mh, 0)), fw, sb, 0, navI);
        navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(sx, sy, B * 0.5f + 0.3f)), fw, sb, 1, navI);
        navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(sx, sy, -B * 0.5f - 0.3f)), fw, sb, 2, navI);
        navLight(poseXform(s.x, s.heave, s.z, s.a, s.pitch, s.roll, mk(-L * 0.5f, sy * 0.5f, 0)), fw, sb, 3, navI);
    }
    // buoys: Fl R 4s, Fl G 4s, Fl Y 5s
    for (size_t i = 0; i < buoys.size(); i++)
    {
        const Buoy& b = buoys[i];
        float per = b.type == 2 ? 5.0f : 4.0f;
        if (fmodf(simT + i * 0.7f, per) > 0.6f) continue;
        float in = 0.25f + navI;
        V3 p = mk(b.x, waveH(b.x, b.z) + 3.4f, b.z);
        if (b.type == 0) addGlow(p, in, 0.12f * in, 0.08f * in, 1.0f);
        else if (b.type == 1) addGlow(p, 0.15f * in, in, 0.35f * in, 1.0f);
        else addGlow(p, in, 0.85f * in, 0.2f * in, 1.0f);
    }
    for (int i = 0; i < 2; i++)
    {
        int s = ports[i].side;
        for (int sg = -1; sg <= 1; sg += 2)                        // breakwater heads: Fl R 3s / Fl G 3s
        {
            if (fmodf(simT + sg * 0.8f + i, 3.0f) > 0.7f) continue;
            bool red = (sg == -s);
            float in = 0.3f + navI;
            V3 p = mk(portWX(i, -BW_LEN + 4.0f), BW_TOP + 8.0f, ports[i].bz + sg * BW_Z);
            addGlow(p, red ? in : 0.15f * in, red ? 0.12f * in : in, red ? 0.08f * in : 0.35f * in, 1.6f);
        }
        if (s > 0) addGlow(mk(portWX(i, 60.0f), 35.0f, ports[i].bz - 105.0f), 0.8f * navI, 0.1f * navI, 0.1f * navI, 1.2f);
    }
    // lighthouse: Fl(2) - the lantern blazes when one of its two beams sweeps past you
    {
        float ang = simT * TWO_PI / 10.0f;
        float dx = eyeX - lhPos.x, dz = eyeZ - lhPos.z, a2 = atan2f(dz, dx);
        float best = 0.0f;
        for (int b = 0; b < 2; b++) best = fmaxf(best, cosf(angDiff(a2, ang + b * PI)));
        float in = 0.25f + powf(fmaxf(0.0f, best), 60.0f) * 3.0f * (0.3f + nl);
        addGlow(lhPos, in, 0.94f * in, 0.7f * in, 3.0f);
    }
    if (nl > 0.1f)
        for (size_t i = 0; i < lamps.size(); i++)
        {
            const Lamp& L = lamps[i];
            if (distEye2(L.x, L.z) > 4000.0f * 4000.0f) continue;
            if (L.kind == 0) addGlow(mk(L.x, L.y, L.z), 1.0f * nl, 0.68f * nl, 0.30f * nl, 1.6f);
            else addGlow(mk(L.x, L.y, L.z), 0.95f * nl, 0.93f * nl, 0.85f * nl, 3.0f);
        }
}
static void drawGlows()
{
    if (glows.empty()) return;
    V3 R, U;
    billboardAxes(R, U);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texSoft);
    glBegin(GL_QUADS);
    V3 eye = mk(eyeX, eyeY, eyeZ);
    for (size_t i = 0; i < glows.size(); i++)
    {
        const Glow& g = glows[i];
        V3 p = mk(g.x, g.y, g.z), d = sub(eye, p);
        float dist = len3(d);
        p = add(p, scl(d, 1.2f / fmaxf(dist, 1.0f)));          // pull toward camera so the housing does not hide it
        float sz = g.size * (1.0f + dist / 350.0f);
        float att = expf(-dist * 2.0f / W.vis);
        glColor4f(g.r * att, g.g * att, g.b * att, 1.0f);
        V3 q0 = sub(sub(p, scl(R, sz)), scl(U, sz)), q1 = sub(add(p, scl(R, sz)), scl(U, sz));
        V3 q2 = add(add(p, scl(R, sz)), scl(U, sz)), q3 = add(sub(p, scl(R, sz)), scl(U, sz));
        glTexCoord2f(0, 0);
        glVertex3f(q0.x, q0.y, q0.z);
        glTexCoord2f(1, 0);
        glVertex3f(q1.x, q1.y, q1.z);
        glTexCoord2f(1, 1);
        glVertex3f(q2.x, q2.y, q2.z);
        glTexCoord2f(0, 1);
        glVertex3f(q3.x, q3.y, q3.z);
    }
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}
static void drawLighthouseBeams()
{
    float nl = nightLights();
    if (nl < 0.05f) return;
    float haze = (0.08f + 0.22f * W.rain) * nl;
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    float ang = simT * TWO_PI / 10.0f;
    glBegin(GL_TRIANGLES);
    for (int b = 0; b < 2; b++)
    {
        float a = ang + b * PI, ca = cosf(a), sa = sinf(a);
        V3 far0 = mk(lhPos.x + ca * 650.0f - sa * 45.0f, lhPos.y - 6.0f, lhPos.z + sa * 650.0f + ca * 45.0f);
        V3 far1 = mk(lhPos.x + ca * 650.0f + sa * 45.0f, lhPos.y - 6.0f, lhPos.z + sa * 650.0f - ca * 45.0f);
        V3 far2 = mk(lhPos.x + ca * 650.0f, lhPos.y + 30.0f, lhPos.z + sa * 650.0f);
        V3 far3 = mk(lhPos.x + ca * 650.0f, lhPos.y - 30.0f, lhPos.z + sa * 650.0f);
        glColor4f(1.0f, 0.95f, 0.72f, haze);
        glVertex3f(lhPos.x, lhPos.y, lhPos.z);
        glColor4f(1.0f, 0.95f, 0.72f, 0.0f);
        glVertex3f(far0.x, far0.y, far0.z);
        glVertex3f(far1.x, far1.y, far1.z);
        glColor4f(1.0f, 0.95f, 0.72f, haze);
        glVertex3f(lhPos.x, lhPos.y, lhPos.z);
        glColor4f(1.0f, 0.95f, 0.72f, 0.0f);
        glVertex3f(far2.x, far2.y, far2.z);
        glVertex3f(far3.x, far3.y, far3.z);
    }
    glEnd();
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}
static void drawLabels()
{
    if (!showHud) return;
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_DEPTH_TEST);
    for (int i = 0; i < 2; i++)
    {
        if (distEye2(portWX(i, 0), ports[i].bz) < 450.0f * 450.0f) continue;
        glColor3f(0.85f, 0.95f, 1.0f);
        glRasterPos3f(portWX(i, 40.0f), 55.0f, ports[i].bz);
        for (const char* s = ports[i].name; *s; s++) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, *s);
    }
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_FOG);
}

// =============================================================================
//  BRIDGE INSTRUMENTS (HUD)
// =============================================================================
#define FONT10 GLUT_BITMAP_HELVETICA_10
#define FONT12 GLUT_BITMAP_HELVETICA_12
#define FONT18 GLUT_BITMAP_HELVETICA_18
static const float CYAN[3] = { 0.55f, 0.88f, 1.0f }, AMBER[3] = { 1.0f, 0.72f, 0.20f }, RED[3] = { 1.0f, 0.32f, 0.25f }, GREEN[3] = { 0.35f, 1.0f, 0.55f };
static void col3(const float* c)
{
    glColor3f(c[0], c[1], c[2]);
}
static void hudRect(float x0, float y0, float x1, float y1)
{
    glBegin(GL_QUADS);
    glVertex2f(x0, y0);
    glVertex2f(x1, y0);
    glVertex2f(x1, y1);
    glVertex2f(x0, y1);
    glEnd();
}
static void hudFrame(float x0, float y0, float x1, float y1)
{
    glBegin(GL_LINE_LOOP);
    glVertex2f(x0, y0);
    glVertex2f(x1, y0);
    glVertex2f(x1, y1);
    glVertex2f(x0, y1);
    glEnd();
}
static void txt(float x, float y, const char* s, void* font)
{
    glRasterPos2f(x, y);
    for (; *s; s++) glutBitmapCharacter(font, *s);
}
static int txtW(const char* s, void* font)
{
    int w = 0;
    for (; *s; s++) w += glutBitmapWidth(font, *s);
    return w;
}
static void txtC(float cx, float y, const char* s, void* font)
{
    txt(cx - txtW(s, font) * 0.5f, y, s, font);
}
static void txtR(float rx, float y, const char* s, void* font)
{
    txt(rx - txtW(s, font), y, s, font);
}
static void stroke(float x, float y, float h, const char* s, bool center)
{
    float sc = h / 119.05f, w = (float)strlen(s) * 104.76f * sc;
    glPushMatrix();
    glTranslatef(center ? x - w * 0.5f : x, y, 0);
    glScalef(sc, sc, 1);
    for (; *s; s++) glutStrokeCharacter(GLUT_STROKE_MONO_ROMAN, *s);
    glPopMatrix();
}
static void arc(float cx, float cy, float r, float a0, float a1, int seg)
{
    glBegin(GL_LINE_STRIP);
    for (int k = 0; k <= seg; k++)
    {
        float a = mixf(a0, a1, (float)k / seg);
        glVertex2f(cx + cosf(a) * r, cy + sinf(a) * r);
    }
    glEnd();
}
static void disc(float cx, float cy, float r, int seg)
{
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);
    for (int k = 0; k <= seg; k++)
    {
        float a = k * TWO_PI / seg;
        glVertex2f(cx + cosf(a) * r, cy + sinf(a) * r);
    }
    glEnd();
}
static void panel(float x, float y, float w, float h, const char* title)
{
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.02f, 0.06f, 0.10f, 0.80f);
    hudRect(x, y, x + w, y + h);
    if (title)
    {
        glColor4f(0.30f, 0.70f, 0.85f, 0.20f);
        hudRect(x, y + h - 17, x + w, y + h);
    }
    glColor4f(0.35f, 0.75f, 0.90f, 0.55f);
    hudFrame(x, y, x + w, y + h);
    if (title)
    {
        col3(CYAN);
        txt(x + 8, y + h - 12.5f, title, FONT10);
    }
}
static void bar(float x, float y, float w, float h, float f, const float* c)
{
    glColor4f(0.2f, 0.3f, 0.36f, 0.8f);
    hudRect(x, y, x + w, y + h);
    col3(c);
    hudRect(x, y, x + w * clampf(f, 0, 1), y + h);
}
static const char* compass16(float b)
{
    static const char* n[16] = { "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW" };
    return n[((int)floorf(b / 22.5f + 0.5f)) & 15];
}
static float engToTele(float e)
{
    if (e <= teleThr[0]) return -3.0f;
    for (int i = 0; i < 6; i++)
        if (e <= teleThr[i + 1]) return (i - 3) + (e - teleThr[i]) / (teleThr[i + 1] - teleThr[i]);
    return 3.0f;
}

static void gaugeSpeed(float cx, float cy, float R)
{
    panel(cx - R - 16, cy - R - 32, 2 * R + 32, 2 * R + 54, "SPEED LOG");
    float stw = F.u * MS2KN, sog = F.sog * MS2KN;
    glColor4f(0.04f, 0.10f, 0.14f, 0.9f);
    disc(cx, cy, R, 40);
    glColor3f(0.45f, 0.70f, 0.80f);
    glLineWidth(1.5f);
    arc(cx, cy, R, 225.0f / DEG, -45.0f / DEG, 48);
    glColor3f(0.9f, 0.3f, 0.25f);
    arc(cx, cy, R - 3, (225.0f - 16 * 13.5f) / DEG, -45.0f / DEG, 12);
    glBegin(GL_LINES);
    for (int kn = 0; kn <= 20; kn++)
    {
        float a = (225.0f - kn * 13.5f) / DEG, l = kn % 5 == 0 ? 10.0f : 5.0f;
        glColor3f(0.85f, 0.92f, 0.95f);
        glVertex2f(cx + cosf(a) * R, cy + sinf(a) * R);
        glVertex2f(cx + cosf(a) * (R - l), cy + sinf(a) * (R - l));
    }
    glEnd();
    char b[64];
    for (int kn = 0; kn <= 20; kn += 5)
    {
        float a = (225.0f - kn * 13.5f) / DEG;
        snprintf(b, sizeof(b), "%d", kn);
        glColor3f(0.85f, 0.92f, 0.95f);
        txtC(cx + cosf(a) * (R - 20), cy + sinf(a) * (R - 20) - 4, b, FONT10);
    }
    float as = (225.0f - clampf(sog, 0, 20) * 13.5f) / DEG;           // SOG bug
    col3(CYAN);
    glBegin(GL_TRIANGLES);
    glVertex2f(cx + cosf(as) * (R + 1), cy + sinf(as) * (R + 1));
    glVertex2f(cx + cosf(as + 0.06f) * (R + 9), cy + sinf(as + 0.06f) * (R + 9));
    glVertex2f(cx + cosf(as - 0.06f) * (R + 9), cy + sinf(as - 0.06f) * (R + 9));
    glEnd();
    float an = (225.0f - clampf(fabsf(stw), 0, 20) * 13.5f) / DEG;
    glColor3f(1.0f, 0.95f, 0.85f);
    glBegin(GL_TRIANGLES);
    glVertex2f(cx + cosf(an) * (R - 6), cy + sinf(an) * (R - 6));
    glVertex2f(cx + cosf(an + 1.57f) * 3.5f, cy + sinf(an + 1.57f) * 3.5f);
    glVertex2f(cx + cosf(an - 1.57f) * 3.5f, cy + sinf(an - 1.57f) * 3.5f);
    glEnd();
    glColor3f(0.3f, 0.35f, 0.4f);
    disc(cx, cy, 5, 16);
    snprintf(b, sizeof(b), "%.1f", fabsf(stw));
    glColor3f(1, 1, 1);
    glLineWidth(2.0f);
    stroke(cx, cy - R + 9, 13, b, true);
    glLineWidth(1.0f);
    col3(CYAN);
    txtC(cx, cy - R - 6, stw < -0.1f ? "STW kn  ASTERN" : "STW kn", FONT10);
    snprintf(b, sizeof(b), "SOG %.1f kn", sog);
    col3(CYAN);
    txtC(cx, cy - R - 22, b, FONT10);
}
static void telegraphDial(float cx, float cy, float R)
{
    panel(cx - R - 16, cy - 40, 2 * R + 32, R + 78, "ENGINE ORDER TELEGRAPH");
    glColor4f(0.04f, 0.10f, 0.14f, 0.9f);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);
    for (int k = 0; k <= 30; k++)
    {
        float a = k * PI / 30;
        glVertex2f(cx + cosf(a) * R, cy + sinf(a) * R);
    }
    glEnd();
    glLineWidth(4.0f);
    glColor3f(0.75f, 0.25f, 0.20f);
    arc(cx, cy, R - 2, 90.0f / DEG, 165.0f / DEG, 16);
    glColor3f(0.20f, 0.70f, 0.35f);
    arc(cx, cy, R - 2, 15.0f / DEG, 90.0f / DEG, 16);
    glLineWidth(1.0f);
    static const char* lab[7] = { "F", "H", "S", "STOP", "S", "H", "F" };
    for (int t = -3; t <= 3; t++)
    {
        float a = (90.0f - t * 25.0f) / DEG;
        glColor3f(0.85f, 0.92f, 0.95f);
        glBegin(GL_LINES);
        glVertex2f(cx + cosf(a) * R, cy + sinf(a) * R);
        glVertex2f(cx + cosf(a) * (R - 9), cy + sinf(a) * (R - 9));
        glEnd();
        if (t == F.tele) col3(AMBER);
        if (t == 0) txtC(cx, cy + R + 5, lab[3], FONT10);
        else txtC(cx + cosf(a) * (R - 19), cy + sinf(a) * (R - 19) - 4, lab[t + 3], FONT10);
    }
    float ao = (90.0f - F.tele * 25.0f) / DEG;
    col3(AMBER);
    glLineWidth(5.0f);
    glBegin(GL_LINES);
    glVertex2f(cx, cy);
    glVertex2f(cx + cosf(ao) * (R - 28), cy + sinf(ao) * (R - 28));
    glEnd();
    float ae = (90.0f - engToTele(F.eng) * 25.0f) / DEG;
    glColor3f(1, 1, 1);
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    glVertex2f(cx, cy);
    glVertex2f(cx + cosf(ae) * (R - 6), cy + sinf(ae) * (R - 6));
    glEnd();
    glLineWidth(1.0f);
    glColor3f(0.3f, 0.35f, 0.4f);
    disc(cx, cy, 6, 16);
    col3(RED);
    txt(cx - R - 8, cy + 3, "AST", FONT10);
    col3(GREEN);
    txtR(cx + R + 8, cy + 3, "AHD", FONT10);
    char b[64];
    glColor3f(1, 1, 1);
    txtC(cx, cy - 16, phase == 1 ? "STAND BY (moored)" : teleNames[F.tele + 3], FONT12);
    if (propFoulT > 0.0f && phase == 0)
    {
        col3(RED);
        txtC(cx, cy + R + 20, "PROPELLER FOULED", FONT10);
    }
    snprintf(b, sizeof(b), "Shaft %+4.0f rpm   Pitch %+3.0f%%", F.eng * 165.0f, F.eng * 100.0f);
    col3(CYAN);
    txtC(cx, cy - 31, b, FONT10);
}
static void headingPanel(float cx, float y0, float w)
{
    float h = 132;
    panel(cx - w * 0.5f, y0, w, h, "HEADING  /  RUDDER");
    float hdg = bearingOf(F.a), cog = bearingOf(F.cog);
    float tw = w - 40, ppd = tw / 90.0f, ty = y0 + 78, th = 26;
    glColor4f(0.04f, 0.10f, 0.14f, 0.9f);
    hudRect(cx - tw * 0.5f, ty, cx + tw * 0.5f, ty + th);
    char b[64];
    for (int d = (int)floorf(hdg - 45.0f); d <= (int)ceilf(hdg + 45.0f); d++)
    {
        if (d % 5 != 0) continue;
        float x = cx + (d - hdg) * ppd;
        if (x < cx - tw * 0.5f || x > cx + tw * 0.5f) continue;
        float l = d % 10 == 0 ? 10.0f : 5.0f;
        glColor3f(0.85f, 0.92f, 0.95f);
        glBegin(GL_LINES);
        glVertex2f(x, ty + th);
        glVertex2f(x, ty + th - l);
        glEnd();
        if (d % 30 == 0)
        {
            int dd = ((d % 360) + 360) % 360;
            if (dd % 90 == 0)
            {
                static const char* c4[4] = { "N", "E", "S", "W" };
                snprintf(b, sizeof(b), "%s", c4[dd / 90]);
                col3(AMBER);
            }
            else snprintf(b, sizeof(b), "%03d", dd);
            txtC(x, ty + 4, b, FONT10);
        }
    }
    float xc = cx + angDiff(cog / DEG, hdg / DEG) * DEG * ppd;   // course-over-ground marker
    if (fabsf(xc - cx) < tw * 0.5f && F.sog > 0.3f)
    {
        col3(CYAN);
        glBegin(GL_TRIANGLES);
        glVertex2f(xc, ty + 2);
        glVertex2f(xc - 5, ty - 6);
        glVertex2f(xc + 5, ty - 6);
        glEnd();
    }
    col3(AMBER);
    glBegin(GL_TRIANGLES);
    glVertex2f(cx, ty + th - 2);
    glVertex2f(cx - 6, ty + th + 7);
    glVertex2f(cx + 6, ty + th + 7);
    glEnd();
    glBegin(GL_LINES);
    glVertex2f(cx, ty);
    glVertex2f(cx, ty + th);
    glEnd();
    snprintf(b, sizeof(b), "%03.0f", hdg >= 359.5f ? 0.0f : hdg);
    glColor3f(1, 1, 1);
    glLineWidth(2.0f);
    stroke(cx, y0 + 52, 16, b, true);
    glLineWidth(1.0f);
    col3(CYAN);
    txtC(cx, y0 + 40, "HDG (deg T)", FONT10);
    snprintf(b, sizeof(b), "COG %03.0f", cog >= 359.5f ? 0.0f : cog);
    col3(CYAN);
    txt(cx - w * 0.5f + 12, y0 + 56, b, FONT12);
    float rot = F.r * DEG * 60.0f;
    if (fabsf(rot) < 0.5f) rot = 0.0f;
    snprintf(b, sizeof(b), "ROT %+4.0f deg/min", rot);
    txtR(cx + w * 0.5f - 12, y0 + 56, b, FONT12);
    // rudder angle indicator
    float ry = y0 + 22, rs = (w * 0.5f - 40) / 35.0f;
    glEnable(GL_BLEND);
    glColor4f(0.8f, 0.2f, 0.2f, 0.35f);
    hudRect(cx - 35 * rs, ry - 4, cx, ry + 4);
    glColor4f(0.2f, 0.8f, 0.3f, 0.35f);
    hudRect(cx, ry - 4, cx + 35 * rs, ry + 4);
    glColor3f(0.85f, 0.92f, 0.95f);
    glBegin(GL_LINES);
    for (int d = -35; d <= 35; d += 5)
    {
        float x = cx + d * rs, l = d % 10 == 0 ? 7.0f : 4.0f;
        glVertex2f(x, ry - 4);
        glVertex2f(x, ry - 4 - l);
    }
    glEnd();
    float rx = cx + F.rudder * DEG * rs;
    glColor3f(1, 1, 1);
    glBegin(GL_TRIANGLES);
    glVertex2f(rx, ry - 3);
    glVertex2f(rx - 6, ry + 9);
    glVertex2f(rx + 6, ry + 9);
    glEnd();
    float rd = F.rudder * DEG;
    snprintf(b, sizeof(b), "RUDDER %2.0f %s", fabsf(rd), fabsf(rd) < 0.5f ? "MIDSHIPS" : (rd > 0 ? "STBD" : "PORT"));
    col3(fabsf(rd) < 0.5f ? CYAN : (rd > 0 ? GREEN : RED));
    txtC(cx, y0 + 4, b, FONT10);
    col3(RED);
    txt(cx - 35 * rs - 2, y0 + 4, "P", FONT10);
    col3(GREEN);
    txtR(cx + 35 * rs + 2, y0 + 4, "S", FONT10);
    if (fabsf(F.thr) > 0.05f)
    {
        col3(AMBER);
        txtR(cx + w * 0.5f - 12, y0 + 40, F.thr > 0 ? "BOW THRUSTER >> STBD" : "PORT << BOW THRUSTER", FONT10);
    }
}
static void clipSeg(float cx, float cy, float R, float px, float py, float& ex, float& ey)
{
    float dx = ex - px, dy = ey - py, fx = px - cx, fy = py - cy;
    float a = dx * dx + dy * dy, b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - R * R;
    if (a < 1e-6f || sq(ex - cx) + sq(ey - cy) <= R * R) return;
    float disc = b * b - 4 * a * c;
    float t = disc > 0 ? (-b + sqrtf(disc)) / (2 * a) : 0.0f;
    t = clampf(t, 0, 1);
    ex = px + dx * t;
    ey = py + dy * t;
}
static void drawRadar(float cx, float cy, float R)
{
    static const float rangesNM[5] = { 0.25f, 0.5f, 1.0f, 2.0f, 4.0f };
    float range = rangesNM[radarRange] * 1852.0f, sc = R / range;
    panel(cx - R - 12, cy - R - 30, 2 * R + 24, 2 * R + 48, "RADAR  X-BAND  ARPA");
    glColor4f(0.01f, 0.07f, 0.05f, 0.95f);
    disc(cx, cy, R, 64);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // sweep afterglow
    float sw = radarSweep;
    glBegin(GL_TRIANGLE_FAN);
    glColor4f(0.2f, 1.0f, 0.4f, 0.22f);
    glVertex2f(cx, cy);
    for (int k = 0; k <= 16; k++)
    {
        float a = sw - k * 0.03f;
        glColor4f(0.2f, 1.0f, 0.4f, 0.20f * (1.0f - k / 16.0f));
        glVertex2f(cx + sinf(a) * R, cy + cosf(a) * R);
    }
    glEnd();
    const float persist = 2.5f;
    glPointSize(2.5f);
    glBegin(GL_POINTS);
    for (size_t i = 0; i + 1 < radarLand.size(); i += 2)
    {
        float dx = radarLand[i] - F.x, dz = radarLand[i + 1] - F.z;
        if (fabsf(dx) > range || fabsf(dz) > range || dx * dx + dz * dz > range * range) continue;
        float b = atan2f(dx, -dz);
        float age = wrapf(sw - b, TWO_PI) / TWO_PI * persist;
        float in = 0.28f + 0.72f * expf(-age / 1.0f);
        glColor4f(1.0f, 0.78f, 0.25f, in);
        glVertex2f(cx + dx * sc, cy - dz * sc);
    }
    // buoys
    for (size_t i = 0; i < buoys.size(); i++)
    {
        float dx = buoys[i].x - F.x, dz = buoys[i].z - F.z;
        if (dx * dx + dz * dz > range * range) continue;
        float age = wrapf(sw - atan2f(dx, -dz), TWO_PI) / TWO_PI * persist;
        glColor4f(1.0f, 0.9f, 0.4f, 0.35f + 0.65f * expf(-age));
        glVertex2f(cx + dx * sc, cy - dz * sc);
    }
    // sea clutter (grows with wave height) and rain clutter
    int seed = (int)(simT / persist);
    float cr = fminf(range, 220.0f + seaHs * 260.0f);
    int nc = (int)(seaHs * 70.0f + W.rain * 220.0f);
    for (int k = 0; k < nc; k++)
    {
        bool rain = k >= (int)(seaHs * 70.0f);
        float rr = (rain ? range : cr) * sqrtf(hash2(k + seed * 1000, 71)), aa = hash2(k + seed * 1000, 72) * TWO_PI;
        float age = wrapf(sw - aa, TWO_PI) / TWO_PI * persist;
        glColor4f(0.9f, 0.75f, 0.3f, (rain ? 0.18f : 0.45f) * expf(-age * 1.2f) * (rain ? 1.0f : 1.0f - rr / cr * 0.7f));
        glVertex2f(cx + sinf(aa) * rr * sc, cy + cosf(aa) * rr * sc);
    }
    glEnd();
    glPointSize(1.0f);
    // dry chars (tide dependent), net floats and the dinghy
    glPointSize(2.5f);
    glBegin(GL_POINTS);
    for (int c = 0; c < NUM_CHAR; c++)
    {
        float ddx = chars[c].x - F.x, ddz = chars[c].z - F.z;
        if (ddx * ddx + ddz * ddz > sq(range + 300.0f)) continue;
        for (float gx = -chars[c].rx; gx <= chars[c].rx; gx += 18.0f)
            for (float gz = -chars[c].rx; gz <= chars[c].rx; gz += 18.0f)
            {
                float wx = chars[c].x + gx, wz = chars[c].z + gz;
                if (charH(c, wx, wz) - tideLevel < 0.0f) continue;
                float dx = wx - F.x, dz = wz - F.z;
                if (dx * dx + dz * dz > range * range) continue;
                float age = wrapf(sw - atan2f(dx, -dz), TWO_PI) / TWO_PI * persist;
                glColor4f(1.0f, 0.78f, 0.25f, 0.28f + 0.72f * expf(-age));
                glVertex2f(cx + dx * sc, cy - dz * sc);
            }
    }
    for (int n = 0; n < NUM_NETS; n++)
        for (int e = 0; e < 2; e++)
        {
            float dx = (e ? nets[n].bx : nets[n].ax) - F.x, dz = (e ? nets[n].bz : nets[n].az) - F.z;
            if (dx * dx + dz * dz > range * range) continue;
            glColor4f(1.0f, 0.9f, 0.4f, 0.7f);
            glVertex2f(cx + dx * sc, cy - dz * sc);
        }
    if (lateState != 0)
    {
        float dx = lateX - F.x, dz = lateZ - F.z;
        if (dx * dx + dz * dz < range * range)
        {
            glColor4f(1.0f, 0.9f, 0.4f, 0.9f);
            glVertex2f(cx + dx * sc, cy - dz * sc);
        }
    }
    glEnd();
    glPointSize(1.0f);
    // vessels (ARPA targets with heading vectors)
    for (int i = 0; i < NUM_SHIPS; i++)
    {
        const Ship& s = ships[i];
        float dx = s.x - F.x, dz = s.z - F.z;
        if (dx * dx + dz * dz > range * range) continue;
        float age = wrapf(sw - atan2f(dx, -dz), TWO_PI) / TWO_PI * persist;
        float ca = cosf(s.a), sa = sinf(s.a), hl = fmaxf(s.len * 0.5f * sc, 2.0f);
        float px = cx + dx * sc, py = cy - dz * sc;
        glLineWidth(3.0f);
        glColor4f(1.0f, 0.85f, 0.3f, 0.4f + 0.6f * expf(-age));
        float ax = px - ca * hl, ay = py + sa * hl, bx = px + ca * hl, by = py - sa * hl;
        clipSeg(cx, cy, R, px, py, ax, ay);
        clipSeg(cx, cy, R, px, py, bx, by);
        glBegin(GL_LINES);
        glVertex2f(ax, ay);
        glVertex2f(bx, by);
        glEnd();
        glLineWidth(1.0f);
        float vl = s.spd * 360.0f * sc;   // 6-minute vector
        float vx = px + ca * vl, vy = py - sa * vl;
        clipSeg(cx, cy, R, px, py, vx, vy);
        glColor4f(0.4f, 1.0f, 0.6f, 0.9f);
        glBegin(GL_LINES);
        glVertex2f(px, py);
        glVertex2f(vx, vy);
        glEnd();
        glBegin(GL_LINE_LOOP);
        for (int k = 0; k < 12; k++)
        {
            float a = k * TWO_PI / 12;
            glVertex2f(px + cosf(a) * 6, py + sinf(a) * 6);
        }
        glEnd();
    }
    // range rings, heading line, sweep line
    glColor4f(0.25f, 0.75f, 0.45f, 0.35f);
    for (int k = 1; k <= 4; k++) arc(cx, cy, R * k / 4.0f, 0, TWO_PI, 64);
    float ha = bearingOf(F.a) / DEG;
    glColor4f(0.9f, 0.95f, 1.0f, 0.7f);
    glBegin(GL_LINES);
    glVertex2f(cx, cy);
    glVertex2f(cx + sinf(ha) * R, cy + cosf(ha) * R);
    glEnd();
    glColor4f(0.3f, 1.0f, 0.5f, 0.85f);
    glBegin(GL_LINES);
    glVertex2f(cx, cy);
    glVertex2f(cx + sinf(sw) * R, cy + cosf(sw) * R);
    glEnd();
    // own ship
    float ca = cosf(F.a), sa = sinf(F.a), ol = fmaxf(HL * sc, 4.0f), ob = fmaxf(BH * sc, 2.0f);
    glColor3f(1, 1, 1);
    glBegin(GL_LINE_LOOP);
    glVertex2f(cx + ca * ol, cy - sa * ol);
    glVertex2f(cx - ca * ol * 0.3f + sa * ob, cy + sa * ol * 0.3f + ca * ob);
    glVertex2f(cx - ca * ol + sa * ob, cy + sa * ol + ca * ob);
    glVertex2f(cx - ca * ol - sa * ob, cy + sa * ol - ca * ob);
    glVertex2f(cx - ca * ol * 0.3f - sa * ob, cy + sa * ol * 0.3f - ca * ob);
    glEnd();
    // destination berth (magenta waypoint)
    {
        int p = phase == 1 ? curPort : destPort;
        float dx = berthX(p) - F.x, dz = berthZ(p) - F.z, d = sqrtf(dx * dx + dz * dz);
        float k = d > range * 0.95f ? range * 0.95f / d : 1.0f;
        float px = cx + dx * k * sc, py = cy - dz * k * sc;
        glColor3f(1.0f, 0.3f, 0.9f);
        glBegin(GL_LINE_LOOP);
        glVertex2f(px, py + 6);
        glVertex2f(px + 6, py);
        glVertex2f(px, py - 6);
        glVertex2f(px - 6, py);
        glEnd();
        glEnable(GL_LINE_STIPPLE);
        glLineStipple(1, 0x0F0F);
        glBegin(GL_LINES);
        glVertex2f(cx, cy);
        glVertex2f(px, py);
        glEnd();
        glDisable(GL_LINE_STIPPLE);
    }
    glColor4f(0.25f, 0.75f, 0.45f, 0.9f);
    arc(cx, cy, R, 0, TWO_PI, 64);
    col3(AMBER);
    txtC(cx, cy + R - 13, "N", FONT10);
    char b[64];
    snprintf(b, sizeof(b), "RANGE %.2f NM  RINGS %.3g  N-UP", rangesNM[radarRange], rangesNM[radarRange] / 4.0f);
    col3(CYAN);
    txtC(cx, cy - R - 24, b, FONT10);
}
static void voyagePanel(float x, float yTop)
{
    float w = 300, h = 254, y = yTop - h;
    panel(x, y, w, h, "MV CR-ER DOA  -  VOYAGE / PASSENGERS");
    char b[160];
    float ly = yTop - 34;
    int p = phase == 1 ? curPort : destPort;
    float dx = berthX(p) - F.x, dz = berthZ(p) - F.z, dist = sqrtf(dx * dx + dz * dz);
    if (phase == 1)
    {
        static const char* st[4] = { "Disembarking", "Boarding", "Ready to sail", "Casting off" };
        snprintf(b, sizeof(b), "ALONGSIDE %s - %s", ports[curPort].name, F.ramp < 1.0f && stage < 3 ? "lowering ramp" : st[stage]);
    }
    else snprintf(b, sizeof(b), "UNDERWAY  >  %s", ports[destPort].name);
    glColor3f(1, 1, 1);
    txt(x + 10, ly, b, FONT12);
    ly -= 20;
    if (phase == 0)
    {
        float eta = F.sog > 0.3f ? dist / F.sog : -1.0f;
        if (eta > 0) snprintf(b, sizeof(b), "To berth %.2f NM (%.0f m)   ETA %d:%02d", dist / 1852.0f, dist, (int)eta / 60, (int)eta % 60);
        else snprintf(b, sizeof(b), "To berth %.2f NM (%.0f m)   ETA --:--", dist / 1852.0f, dist);
        col3(CYAN);
        txt(x + 10, ly, b, FONT10);
        ly -= 18;
        snprintf(b, sizeof(b), "Bearing %03.0f   Crossing time %d:%02d", bearingXZ(dx, dz), (int)tripT / 60, (int)tripT % 60);
        txt(x + 10, ly, b, FONT10);
        ly -= 20;
    }
    else
    {
        snprintf(b, sizeof(b), "Gangway %.1f m  (%.1f pax/s)   Arrivals %.0f/min", gwidth, gwidth * 0.8f, arrRate);
        col3(CYAN);
        txt(x + 10, ly, b, FONT10);
        ly -= 18;
        if (lastTrip > 0) snprintf(b, sizeof(b), "Last crossing %d:%02d   Crossings %d", (int)lastTrip / 60, (int)lastTrip % 60, trips);
        else snprintf(b, sizeof(b), "Crossings completed: %d", trips);
        txt(x + 10, ly, b, FONT10);
        ly -= 20;
    }
    col3(CYAN);
    txt(x + 10, ly, "ON BOARD", FONT10);
    snprintf(b, sizeof(b), "%d / %d", onBoard, CAP);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    bar(x + 80, ly - 1, w - 150, 9, (float)onBoard / CAP, CYAN);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "WAITING", FONT10);
    snprintf(b, sizeof(b), "Sandwip %d   Sitakunda %d", waitQ[0], waitQ[1]);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "DELIVERED", FONT10);
    snprintf(b, sizeof(b), "%d passengers", delivered);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "COMFORT", FONT10);
    const float* cc = comfort > 70 ? GREEN : (comfort > 40 ? AMBER : RED);
    bar(x + 80, ly - 1, w - 150, 9, comfort / 100.0f, cc);
    snprintf(b, sizeof(b), "%.0f%%", comfort);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "COLLISIONS", FONT10);
    snprintf(b, sizeof(b), "%d", collisions);
    col3(collisions ? RED : GREEN);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "HULL", FONT10);
    const float* hc = hullDamage < 30 ? GREEN : (hullDamage < 70 ? AMBER : RED);
    bar(x + 80, ly - 1, w - 150, 9, 1.0f - hullDamage / 100.0f, hc);
    snprintf(b, sizeof(b), "%.0f%%", 100.0f - hullDamage);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 20;
    float depth = waterDepth(F.x, F.z), ukc = depth - DRAFT;
    col3(CYAN);
    txt(x + 10, ly, "ECHO SOUNDER", FONT10);
    snprintf(b, sizeof(b), "%.1f m  (under keel %.1f m)%s", depth, ukc, ukc < 1.5f ? "  SHALLOW" : "");
    if (ukc < 1.5f) col3(RED);
    else if (ukc < 4.0f) col3(AMBER);
    else glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 22;
    col3(CYAN);
    txt(x + 10, ly, "F1 controls   C camera   T weather   G radar range", FONT10);
}
static void envPanel(float xR, float yTop)
{
    float w = 280, h = 234, x = xR - w, y = yTop - h;
    panel(x, y, w, h, "CONDITIONS");
    char b[160];
    float ly = yTop - 34;
    const char* wn = dayCycle ? wxNamesCycle[wxTarget] : wxNames[wxTarget];
    if (kalPhase == 1) snprintf(b, sizeof(b), "%s  - SQUALL APPROACHING", wn);
    else if (wxBlend < 1.0f) snprintf(b, sizeof(b), "%s  (changing...)", wn);
    else snprintf(b, sizeof(b), "%s", wn);
    if (wxTarget == 4 || kalPhase == 1) col3(AMBER);
    else glColor3f(1, 1, 1);
    txt(x + 10, ly, b, FONT12);
    ly -= 20;
    col3(CYAN);
    txt(x + 10, ly, "LOCAL TIME", FONT10);
    if (dayCycle)
    {
        float e = sunElev();
        snprintf(b, sizeof(b), "%02d:%02d  %s", (int)clockH, (int)((clockH - (int)clockH) * 60.0f),
                 e > 0.35f ? "day" : (e > -0.12f ? (clockH < 12.0f ? "dawn" : "dusk") : "night"));
    }
    else snprintf(b, sizeof(b), "fixed (Y: day/night cycle)");
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    col3(CYAN);
    txt(x + 10, ly, "TIDE", FONT10);
    {
        float rising = cosf(TWO_PI * simT / TIDE_PERIOD + 1.2f);
        snprintf(b, sizeof(b), "%+.1f m %s  chars %s", tideLevel, rising > 0 ? "rising" : "falling", tideLevel < -0.4f ? "DRY" : (tideLevel > 0.8f ? "covered" : "awash"));
    }
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    float wfrom = fmodf(bearingOf(W.windDir) + 180.0f, 360.0f);
    int bft = (int)floorf(powf(W.wind * gust / 0.836f, 2.0f / 3.0f) + 0.5f);
    col3(CYAN);
    txt(x + 10, ly, "WIND", FONT10);
    snprintf(b, sizeof(b), "%s %03.0f  %.0f kn  Bft %d", compass16(wfrom), wfrom, W.wind * gust * MS2KN, bft);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    int ss = seaHs < 0.1f ? 1 : seaHs < 0.5f ? 2 : seaHs < 1.25f ? 3 : seaHs < 2.5f ? 4 : seaHs < 4.0f ? 5 : 6;
    col3(CYAN);
    txt(x + 10, ly, "SEA", FONT10);
    snprintf(b, sizeof(b), "Hs %.1f m  Tp %.0f s  State %d", seaHs, seaTp, ss);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    col3(CYAN);
    txt(x + 10, ly, "VISIBILITY", FONT10);
    snprintf(b, sizeof(b), "%.1f NM%s", W.vis / 1852.0f, W.vis < 2000 ? "  RESTRICTED" : "");
    if (W.vis < 2000) col3(AMBER);
    else glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    col3(CYAN);
    txt(x + 10, ly, "TIDAL STREAM", FONT10);
    snprintf(b, sizeof(b), current ? "%.1f kn setting S (180)" : "slack", current * 0.3f * MS2KN);
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 19;
    col3(CYAN);
    txt(x + 10, ly, "CLOUD / RAIN", FONT10);
    snprintf(b, sizeof(b), "%d/8   %s", (int)(W.cloud * 8 + 0.5f), W.rain < 0.05f ? "none" : (W.rain < 0.3f ? "light" : (W.rain < 0.7f ? "moderate" : "heavy")));
    glColor3f(1, 1, 1);
    txtR(x + w - 10, ly, b, FONT12);
    ly -= 22;
    snprintf(b, sizeof(b), "x%d  Audio %s  Fog sig %s  Light %s  FX %s  %.0f fps", simSpeeds[simSpeedIdx], audioMuted ? "off" : "on",
             autoFog ? "ON" : "off", searchOn ? "ON" : "off", fxOn ? "on" : "off", fpsAvg);
    col3(CYAN);
    txt(x + 10, ly, b, FONT10);
}
static void dockingPanel(float cx, float yTop)
{
    if (phase != 0) return;
    int p = destPort;
    float bx = berthX(p), bz = berthZ(p), hh = berthHdg(p);
    float dx = F.x - bx, dz = F.z - bz, d = sqrtf(dx * dx + dz * dz);
    if (d > 450.0f) return;
    float along = dx * cosf(hh) + dz * sinf(hh);
    float cross = -dx * sinf(hh) + dz * cosf(hh);
    float closing = -(cosf(F.cog) * F.sog * cosf(hh) + sinf(F.cog) * F.sog * sinf(hh)) * (along < 0 ? -1.0f : 1.0f);
    float herr = angDiff(F.a, hh) * DEG;
    float w = 380, h = 96, x = cx - w * 0.5f, y = yTop - h;
    panel(x, y, w, h, "BERTHING ASSIST");
    char b[160];
    bool spdOk = fabsf(F.u) < 0.75f, hOk = fabsf(herr) < 11.5f, cOk = fabsf(cross) < 5.0f;
    snprintf(b, sizeof(b), "%s   %.0f m to berth", ports[p].name, d);
    glColor3f(1, 1, 1);
    txt(x + 10, y + h - 34, b, FONT12);
    snprintf(b, sizeof(b), "Speed %.1f kn (max 1.5)", fabsf(F.u) * MS2KN);
    col3(spdOk ? GREEN : (d < 120 ? RED : AMBER));
    txt(x + 10, y + h - 52, b, FONT10);
    snprintf(b, sizeof(b), "Heading error %+.0f deg", herr);
    col3(hOk ? GREEN : AMBER);
    txt(x + 200, y + h - 52, b, FONT10);
    snprintf(b, sizeof(b), "Off centre-line %+.1f m", cross);
    col3(cOk ? GREEN : AMBER);
    txt(x + 10, y + h - 68, b, FONT10);
    snprintf(b, sizeof(b), "Closing %.1f kn", closing * MS2KN);
    col3(CYAN);
    txt(x + 200, y + h - 68, b, FONT10);
    const char* hint;
    if (d > 260) hint = "Line up between the red & green breakwater lights. SLOW AHEAD.";
    else if (fabsf(F.u) > 2.5f) hint = "Too fast for the basin - STOP engines and carry your way in.";
    else if (!cOk && fabsf(F.u) < 1.5f) hint = "Use the bow thruster (Q / Z) to correct the offset.";
    else if (d < 40 && F.u > 0.75f) hint = "SLOW ASTERN to take the way off her!";
    else hint = "Bring her in gently - under 1.5 kn, bow on to the quay.";
    col3(AMBER);
    txt(x + 10, y + 8, hint, FONT10);
}
static void helpOverlay()
{
    float w = 580, h = 520, x = winW * 0.5f - w * 0.5f, y = winH * 0.5f - h * 0.5f;
    panel(x, y, w, h, "CONTROLS  (F1 to close)");
    static const char* L[] =
    {
        "W / S  or  Up / Down      Engine telegraph one notch ahead / astern",
        "1 / 2 / 3    0            Slow / Half / Full ahead      Stop",
        "SPACE (hold)              Crash stop (full astern until stopped)",
        "A / D  or  Left / Right   Rudder (returns midships when released)",
        "Q / Z                     Bow thruster to port / starboard (below ~3 kn)",
        "E                         Raise ramp, cast off and depart",
        "H    F    U               Horn    Auto fog signal (2 min)    Mute",
        "C    V                    Camera: Chase / Bridge / Chart / Harbour    Reset view",
        "Mouse drag / wheel        Orbit or look around / zoom",
        "T    G    I    X          Weather    Radar range    Instruments    Time x1/x2/x4",
        "+ / -    [ / ]    N / M   Gangway width    Arrival rate    Tidal current",
        "K    Y    L    B    J     Kalbaishakhi   Day/night   Searchlight   Shadow+refl.   Goat mode",
        "O / P    R    ESC         ferry.obj on/off / rotate    Restart    Quit",
        "",

    };
    float ly = y + h - 40;
    for (size_t i = 0; i < sizeof(L) / sizeof(L[0]); i++)
    {
        if (i >= 14) col3(AMBER);
        else glColor3f(1, 1, 1);
        txt(x + 16, ly, L[i], FONT12);
        ly -= 19;
    }
}
static void drawHud()
{
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_FOG);
    glDisable(GL_TEXTURE_2D);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, winW, 0, winH);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);
    if (showHud)
    {
        voyagePanel(12, winH - 12.0f);
        envPanel(winW - 12.0f, winH - 12.0f);
        gaugeSpeed(90, 104, 58);
        telegraphDial(254, 64, 62);
        float radarR = 112;
        drawRadar(winW - radarR - 24, radarR + 42, radarR);
        float left = 340, right = winW - 2 * radarR - 60;
        float hw = fminf(470.0f, right - left - 20);
        if (hw > 260) headingPanel((left + right) * 0.5f, 12, hw);
        dockingPanel(winW * 0.5f, winH - 76.0f);
    }
    if (msgT > 0.0f)
    {
        float a = clampf(msgT, 0, 1);
        int maxW = showHud ? std::max(260, winW - 640) : winW - 60;
        // greedy word wrap (max 3 lines)
        char lines[3][440];
        int nl = 0;
        lines[0][0] = 0;
        const char* p = msg;
        while (*p && nl < 3)
        {
            const char* q = p;
            while (*q && *q != ' ') q++;
            char word[220];
            int wl = (int)(q - p);
            if (wl > 200) wl = 200;
            memcpy(word, p, wl);
            word[wl] = 0;
            char trial[440];
            snprintf(trial, sizeof(trial), "%s%s%s", lines[nl], lines[nl][0] ? " " : "", word);
            if (txtW(trial, FONT12) > maxW - 24 && lines[nl][0])
            {
                if (++nl >= 3) break;
                snprintf(lines[nl], 440, "%s", word);
            }
            else snprintf(lines[nl], 440, "%s", trial);
            p = *q ? q + 1 : q;
        }
        int n = std::min(nl + 1, 3), w = 0;
        for (int k = 0; k < n; k++) w = std::max(w, txtW(lines[k], FONT12));
        w += 30;
        float top = winH - 14.0f, bot = top - 12 - 16 * n;
        glColor4f(0.02f, 0.06f, 0.10f, 0.85f * a);
        hudRect(winW * 0.5f - w * 0.5f, bot, winW * 0.5f + w * 0.5f, top);
        glColor4f(1.0f, 0.75f, 0.25f, 0.8f * a);
        hudFrame(winW * 0.5f - w * 0.5f, bot, winW * 0.5f + w * 0.5f, top);
        glColor4f(1, 1, 1, a);
        for (int k = 0; k < n; k++) txtC(winW * 0.5f, top - 19 - 16 * k, lines[k], FONT12);
    }
    if (!showHud)
    {
        glColor3f(0.8f, 0.9f, 1.0f);
        txt(12, 12, "I: show instruments", FONT10);
    }
    if (showHelp) helpOverlay();
    glDisable(GL_LINE_SMOOTH);
    glDisable(GL_BLEND);
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopMatrix();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_FOG);
}

// ------ planar shadow, water reflection, searchlight

static void drawShipShadows()
{
    if (!fxOn) return;
    V3 L = mk(W.sdir[0], W.sdir[1], W.sdir[2]);
    if (L.y < 0.12f) return;
    float str = (1.0f - 0.85f * W.cloud) * (1.0f - W.night) * smooth(0.12f, 0.35f, L.y);
    if (str < 0.04f) return;
    const float y0 = 0.05f;
    float kx = L.x / L.y, kz = L.z / L.y;
    GLfloat m[16] = { 1, 0, 0, 0,   -kx, 0, -kz, 0,   0, 0, 1, 0,   kx * y0, y0, kz * y0, 1 };
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glEnable(GL_STENCIL_TEST);
    glStencilFunc(GL_ALWAYS, 1, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glPushMatrix();
    glMultMatrixf(m);
    if (distEye2(F.x, F.z) < 1500.0f * 1500.0f)
    {
        glPushMatrix();
        glTranslatef(F.x, F.heave, F.z);
        glRotatef(-F.a * DEG, 0, 1, 0);
        glRotatef(F.pitch * DEG, 0, 0, 1);
        glRotatef(F.roll * DEG, 1, 0, 0);
        if (useObj && haveObj) glCallList(dlObj);
        else glCallList(dlFerry);
        glPopMatrix();
    }
    static const GLuint* lists[8] = { &dlContainerShip, &dlCarCarrier, &dlYacht, &dlTrawler, &dlBdTrawler, &dlNouka, &dlSpeedboat, &dlRivalLaunch };
    for (int i = 0; i < NUM_SHIPS; i++)
    {
        const Ship& sh = ships[i];
        if (distEye2(sh.x, sh.z) > 1500.0f * 1500.0f) continue;
        glPushMatrix();
        glTranslatef(sh.x, sh.heave, sh.z);
        glRotatef(-sh.a * DEG, 0, 1, 0);
        glRotatef(sh.pitch * DEG, 0, 0, 1);
        glRotatef(sh.roll * DEG, 1, 0, 0);
        glCallList(*lists[sh.type]);
        glPopMatrix();
    }
    glPopMatrix();
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glStencilFunc(GL_EQUAL, 1, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_FOG);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, 1, 0, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.0f, 0.02f, 0.04f, 0.60f * str);
    glBegin(GL_QUADS);
    glVertex2f(0, 0);
    glVertex2f(1, 0);
    glVertex2f(1, 1);
    glVertex2f(0, 1);
    glEnd();
    glDisable(GL_BLEND);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glDisable(GL_STENCIL_TEST);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}

static void drawFerryReflection()
{

    const GLdouble eq[4] = { 0.0, -1.0, 0.0, 0.0 };
    glClipPlane(GL_CLIP_PLANE0, eq);
    glEnable(GL_CLIP_PLANE0);
    glPushMatrix();
    glScalef(1.0f, -1.0f, 1.0f);
    drawFerry(true);
    glPopMatrix();
    glDisable(GL_CLIP_PLANE0);
}

static void setupSearchlight()
{
    if (!searchOn)
    {
        glDisable(GL_LIGHT1);
        return;
    }
    V3 p = ferryXf(mk(4.75f, 12.45f, 0)), d = norm(ferryDir(mk(1.0f, -0.10f, 0)));
    GLfloat pos[4] = { p.x, p.y, p.z, 1.0f }, dir[3] = { d.x, d.y, d.z };
    GLfloat dif[4] = { 1.7f, 1.6f, 1.35f, 1.0f }, spc[4] = { 0.6f, 0.6f, 0.5f, 1.0f }, amb[4] = { 0, 0, 0, 1 };
    glLightfv(GL_LIGHT1, GL_POSITION, pos);
    glLightfv(GL_LIGHT1, GL_SPOT_DIRECTION, dir);
    glLightf(GL_LIGHT1, GL_SPOT_CUTOFF, 13.0f);
    glLightf(GL_LIGHT1, GL_SPOT_EXPONENT, 18.0f);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, dif);
    glLightfv(GL_LIGHT1, GL_SPECULAR, spc);
    glLightfv(GL_LIGHT1, GL_AMBIENT, amb);
    glLightf(GL_LIGHT1, GL_CONSTANT_ATTENUATION, 1.0f);
    glLightf(GL_LIGHT1, GL_LINEAR_ATTENUATION, 0.004f);
    glEnable(GL_LIGHT1);
}
static void drawSearchBeam()
{
    if (!searchOn) return;
    float haze = (0.05f + 0.20f * W.rain + 0.10f * smooth(3000.0f, 800.0f, W.vis)) * (0.3f + 0.7f * nightLights());
    if (haze < 0.01f) return;
    V3 p = ferryXf(mk(4.75f, 12.45f, 0)), d = norm(ferryDir(mk(1.0f, -0.10f, 0)));
    V3 r = norm(cross(d, mk(0, 1, 0))), u = cross(r, d);
    const float len = 320.0f, rad = len * 0.231f;               // tan 13 deg
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glBegin(GL_TRIANGLES);
    for (int k = 0; k < 16; k++)
    {
        float a0 = k * TWO_PI / 16, a1 = (k + 1) * TWO_PI / 16;
        V3 e0 = add(add(p, scl(d, len)), add(scl(r, cosf(a0) * rad), scl(u, sinf(a0) * rad)));
        V3 e1 = add(add(p, scl(d, len)), add(scl(r, cosf(a1) * rad), scl(u, sinf(a1) * rad)));
        glColor4f(1.0f, 0.96f, 0.85f, haze);
        glVertex3f(p.x, p.y, p.z);
        glColor4f(1.0f, 0.96f, 0.85f, 0.0f);
        glVertex3f(e0.x, e0.y, e0.z);
        glVertex3f(e1.x, e1.y, e1.z);
    }
    glEnd();
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_FOG);
    glEnable(GL_LIGHTING);
}

// =============================================================================
//  FRAME
// =============================================================================
static void display()
{
    computeCamera();
    float fl = lightningFlash * 0.55f;
    GLfloat fogc[4] = { clampf(W.hor[0] + fl, 0, 1), clampf(W.hor[1] + fl, 0, 1), clampf(W.hor[2] + fl, 0, 1), 1.0f };
    glClearColor(fogc[0], fogc[1], fogc[2], 1.0f);
    glClearStencil(0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(camMode == 1 ? 60.0 : 50.0, (double)winW / (double)winH, 1.0, 10000.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(eyeX, eyeY, eyeZ, lookX, lookY, lookZ, upX, upY, upZ);

    float sunVis = 1.0f - 0.55f * W.cloud;
    lamb = (W.amb[0] + W.amb[1] + W.amb[2]) / 3.0f + (W.dif[0] + W.dif[1] + W.dif[2]) / 3.0f * sunVis * fmaxf(0.15f, W.sdir[1]) * 0.8f + fl;
    GLfloat lp[4] = { W.sdir[0], W.sdir[1], W.sdir[2], 0.0f };
    GLfloat ld[4] = { W.dif[0] * sunVis + fl, W.dif[1] * sunVis + fl, W.dif[2] * sunVis + fl, 1.0f };
    GLfloat ls[4] = { W.sun[0] * sunVis * 0.6f, W.sun[1] * sunVis * 0.6f, W.sun[2] * sunVis * 0.6f, 1.0f };
    GLfloat la[4] = { W.amb[0] + fl * 0.5f, W.amb[1] + fl * 0.5f, W.amb[2] + fl * 0.5f, 1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, lp);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, ld);
    glLightfv(GL_LIGHT0, GL_SPECULAR, ls);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, la);
    glFogfv(GL_FOG_COLOR, fogc);
    glFogf(GL_FOG_DENSITY, 3.912f / W.vis);
    setupSearchlight();

    drawSky();
    drawSea();
    drawShipShadows();
    drawWorldStatic();
    drawChars();
    drawPortsDynamic();
    drawBuoys();
    drawNets();
    drawShips();
    drawFerry(false);
    drawGulls();
    drawFoam();
    collectGlows();
    drawLighthouseBeams();
    drawSearchBeam();
    drawBolt();
    drawParticles();
    drawGlows();
    drawRain();
    drawLabels();
    drawHud();
    glutSwapBuffers();
}

// =============================================================================
//  INPUT & MAIN LOOP
// =============================================================================
static void reshape(int w, int h)
{
    winW = w;
    winH = h > 0 ? h : 1;
    glViewport(0, 0, winW, winH);
}
static void mouseBtn(int btn, int state, int x, int y)
{
    if (btn == GLUT_LEFT_BUTTON)
    {
        dragging = (state == GLUT_DOWN);
        dragLastX = x;
        dragLastY = y;
    }
    else if (btn == 3 && state == GLUT_DOWN) camDist = fmaxf(30.0f, camDist * 0.9f);
    else if (btn == 4 && state == GLUT_DOWN) camDist = fminf(600.0f, camDist * 1.1f);
}
static void mouseMove(int x, int y)
{
    if (!dragging) return;
    float dx = (float)(x - dragLastX), dy = (float)(y - dragLastY);
    if (camMode == 1)
    {
        bridgeYaw += dx * 0.005f;
        bridgePitch = clampf(bridgePitch - dy * 0.004f, -0.6f, 0.6f);
    }
    else
    {
        orbitYaw += dx * 0.007f;
        orbitPitch = clampf(orbitPitch + dy * 0.006f, 0.03f, 1.4f);
    }
    dragLastX = x;
    dragLastY = y;
}
static void teleSet(int t)
{
    if (phase == 1)
    {
        setMsg("Moored - engines on stand-by. Press E to cast off first.");
        return;
    }
    t = std::max(-3, std::min(3, t));
    if (t != F.tele)
    {
        F.tele = t;
        triggerBell(0.35f);
    }
}
static void keyDown(unsigned char k, int, int)
{
    if (k >= 'A' && k <= 'Z') k = (unsigned char)(k + 32);
    keys[k] = true;
    switch (k)
    {
    case 27:
        audioRunning = false;
        exit(0);
        break;
    case 'w':
        teleSet(F.tele + 1);
        break;
    case 's':
        teleSet(F.tele - 1);
        break;
    case '1':
    case '2':
    case '3':
        teleSet(k - '0');
        break;
    case '0':
        teleSet(0);
        break;
    case 'h':
        triggerHorn(1.8f);
        scareGulls();
        break;
    case 'j':
        goatEnabled = !goatEnabled;
        if (!goatEnabled) goatOn = goatLoose = chickensOn = false;
        setMsg(goatEnabled ? "Goat mode ON: passengers may bring a goat (and chickens) on the next crossing." : "Goat mode off - no goat, no chickens, no bleating.");
        break;
    case 'k':
        if (kalPhase == 0 && wxTarget != 4) startKalbaishakhi(false);
        else setMsg("A Kalbaishakhi is already on its way (or blowing).");
        break;
    case 'y':
        dayCycle = !dayCycle;
        setMsg(dayCycle ? "Day/night cycle ON - the sun moves across the sky (1 hour = 40 s)." : "Day/night cycle off - the weather presets set the light again.");
        break;
    case 'l':
        searchOn = !searchOn;
        setMsg(searchOn ? "Searchlight ON." : "Searchlight off.");
        break;
    case 'b':
        fxOn = !fxOn;
        setMsg(fxOn ? "Ship shadow and water reflection ON." : "Ship shadow and water reflection off.");
        break;
    case 'u':
        audioMuted = !audioMuted;
        break;
    case 'e':
        depart();
        break;
    case 'r':
        resetGame();
        break;
    case 'c':
        camMode = (camMode + 1) % 4;
        camInit = false;
        break;
    case 'v':
        orbitYaw = 0.0f;
        orbitPitch = 0.20f;
        camDist = 105.0f;
        bridgeYaw = 0.0f;
        bridgePitch = -0.04f;
        break;
    case 't':
    {
        wxPrev = wxTarget;
        wxTarget = (wxTarget + 1) % NUM_WX;
        wxBlend = 0.0f;
        kalPhase = 0;
        char b[120];
        snprintf(b, sizeof(b), "Weather changing to: %s", dayCycle ? wxNamesCycle[wxTarget] : wxNames[wxTarget]);
        setMsg(b);
        if (wxTarget >= 3) nextLightning = 4.0f;
        break;
    }
    case 'g':
        radarRange = (radarRange + 1) % 5;
        break;
    case 'i':
        showHud = !showHud;
        break;
    case 'x':
        simSpeedIdx = (simSpeedIdx + 1) % 3;
        break;
    case 'f':
        autoFog = !autoFog;
        fogSignalT = 0.0f;
        setMsg(autoFog ? "Automatic fog signal ON: one prolonged blast every 2 minutes (COLREG Rule 35)." : "Fog signal off.");
        break;
    case 'o':
        if (haveObj) useObj = !useObj;
        else setMsg("No ferry.obj found. Place ferry.obj next to the executable and restart.");
        break;
    case 'p':
        objRot = (objRot + 1) % 4;
        break;
    case '+':
    case '=':
        gwidth = fminf(6.0f, gwidth + 0.5f);
        break;
    case '-':
        gwidth = fmaxf(1.0f, gwidth - 0.5f);
        break;
    case ']':
        arrRate = fminf(90.0f, arrRate + 5.0f);
        break;
    case '[':
        arrRate = fmaxf(5.0f, arrRate - 5.0f);
        break;
    case 'm':
        if (current < 3) current++;
        break;
    case 'n':
        if (current > 0) current--;
        break;
    default:
        break;
    }
}
static void keyUp(unsigned char k, int, int)
{
    if (k >= 'A' && k <= 'Z') k = (unsigned char)(k + 32);
    keys[k] = false;
}
static void specialDown(int k, int, int)
{
    if (k == GLUT_KEY_UP) teleSet(F.tele + 1);
    if (k == GLUT_KEY_DOWN) teleSet(F.tele - 1);
    if (k == GLUT_KEY_LEFT) keys['a'] = true;
    if (k == GLUT_KEY_RIGHT) keys['d'] = true;
    if (k == GLUT_KEY_F1) showHelp = !showHelp;
}
static void specialUp(int k, int, int)
{
    if (k == GLUT_KEY_LEFT) keys['a'] = false;
    if (k == GLUT_KEY_RIGHT) keys['d'] = false;
}
static void timer(int)
{
    int now = glutGet(GLUT_ELAPSED_TIME);
    float dt = (now - lastMs) / 1000.0f;
    lastMs = now;
    if (dt > 0.1f) dt = 0.1f;
    if (dt > 0.0f) fpsAvg += (1.0f / dt - fpsAvg) * 0.05f;
    update(dt);
    glutPostRedisplay();
    glutTimerFunc(16, timer, 0);
}
static void initGL()
{
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_NORMALIZE);
    glShadeModel(GL_SMOOTH);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_FALSE);      // lighting follows the normals, never the winding
    GLfloat spec[] = { 0.18f, 0.18f, 0.18f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spec);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 40.0f);
    glEnable(GL_FOG);
    glFogi(GL_FOG_MODE, GL_EXP);
    glFogf(GL_FOG_DENSITY, 0.0006f);
    glHint(GL_FOG_HINT, GL_NICEST);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    glEnable(GL_MULTISAMPLE);
    quad = gluNewQuadric();
    gluQuadricNormals(quad, GLU_SMOOTH);

    printf("FerryFlow Captain 3D - building the strait (terrain, harbours, ships)...\n");
    fflush(stdout);
    initShoreTab();
    initWeather();
    initWaves();
    updateWaveAmps(W.wind, W.hsCap);
    initSea();
    makeTextures();
    buildPeople();
    buildTrees();
    buildVehicles();
    buildIslands();
    buildPort(0);
    buildPort(1);
    buildLaunch(dlFerry, 0);
    buildLaunch(dlRivalLaunch, 1);
    buildContainerShip();
    buildCarCarrier();
    buildYacht();
    buildTrawler();
    buildPilot();
    buildBdTrawler();
    buildNouka();
    buildSpeedboat();
    buildDinghy();
    buildChars();
    buildSigns();
    buildBuoys();
    buildRadarMap();
    haveObj = loadObj("ferry.obj");
    useObj = haveObj;
    printf("Ready. Press F1 in the game window for controls.\n");
    fflush(stdout);
}

#ifndef FERRY_HEADLESS_TEST
int main(int argc, char** argv)
{
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH | GLUT_STENCIL | GLUT_MULTISAMPLE);    // 4x MSAA if the driver offers it
    if (!glutGet(GLUT_DISPLAY_MODE_POSSIBLE)) glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH | GLUT_STENCIL);
    glutInitWindowSize(winW, winH);
    glutCreateWindow("FerryFlow Captain 3D - MV CR-ER DOA - Sandwip to Sitakunda");
    initGL();
    srand((unsigned)time(0));
    resetGame();
    startAudio();
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyDown);
    glutKeyboardUpFunc(keyUp);
    glutSpecialFunc(specialDown);
    glutSpecialUpFunc(specialUp);
    glutMouseFunc(mouseBtn);
    glutMotionFunc(mouseMove);
    glutIgnoreKeyRepeat(1);
    lastMs = glutGet(GLUT_ELAPSED_TIME);
    glutTimerFunc(16, timer, 0);
    glutMainLoop();
    audioRunning = false;
    return 0;
}
#endif
