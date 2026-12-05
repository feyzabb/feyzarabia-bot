// Race Against Machine bot: precomputed racing line + speed profile, pure-pursuit steering,
// online grip estimation by inverting the (deterministic, known) physics step.
#include <algorithm>
#include <chrono>
#include <ctime>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <unistd.h>

// ---- json.hpp (tek dosya olsun diye buraya eklendi) ----
// A small JSON parser, enough for the game's messages.
//   json::Value v = json::parse(line);
//   v["cars"].arr[0]["x"].num
// Missing keys give an empty Value (num 0, str "", arr and obj empty) instead of throwing.

#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace json {

struct Value {
    enum Kind { Null, Bool, Number, String, Array, Object } kind = Null;
    double num = 0;
    bool boolean = false;
    std::string str;
    std::vector<Value> arr;
    std::map<std::string, Value> obj;

    const Value& operator[](const std::string& key) const {
        static const Value empty;
        auto it = obj.find(key);
        return it == obj.end() ? empty : it->second;
    }
};

class Parser {
  public:
    explicit Parser(const std::string& s) : s(s) {}

    Value value() {
        ws();
        Value v;
        if (i >= s.size()) return v;
        char c = s[i];
        if (c == '{') {
            v.kind = Value::Object;
            i++;
            ws();
            if (peek('}')) return v;
            do {
                ws();
                std::string key = string();
                ws();
                i++;  // ':'
                v.obj[key] = value();
                ws();
            } while (s[i++] == ',');
        } else if (c == '[') {
            v.kind = Value::Array;
            i++;
            ws();
            if (peek(']')) return v;
            do v.arr.push_back(value());
            while (ws(), s[i++] == ',');
        } else if (c == '"') {
            v.kind = Value::String;
            v.str = string();
        } else if (c == 't' || c == 'f') {
            v.kind = Value::Bool;
            v.boolean = c == 't';
            i += v.boolean ? 4 : 5;
        } else if (c == 'n') {
            i += 4;
        } else {
            v.kind = Value::Number;
            char* end;
            v.num = std::strtod(s.c_str() + i, &end);
            i = end - s.c_str();
        }
        return v;
    }

  private:
    const std::string& s;
    size_t i = 0;

    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) i++;
    }
    bool peek(char c) {
        if (s[i] != c) return false;
        i++;
        return true;
    }
    std::string string() {
        std::string out;
        i++;  // opening quote
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\') {
                i++;
                char e = s[i];
                out += e == 'n' ? '\n' : e == 't' ? '\t' : e == 'u' ? (i += 4, '?') : e;
            } else {
                out += s[i];
            }
            i++;
        }
        i++;  // closing quote
        return out;
    }
};

inline Value parse(const std::string& s) { return Parser(s).value(); }

}  // namespace json

// ---- json.hpp sonu ----


using std::vector;
static const double PI = 3.14159265358979323846;
static inline double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline double wrapA(double a) {
    while (a > PI) a -= 2 * PI;
    while (a <= -PI) a += 2 * PI;
    return a;
}
static inline double sq(double v) { return v * v; }

struct Consts {
    double DT = 0.05, G = 9.81, ENGINE_ACCEL = 9, ENGINE_POWER = 225, BRAKE_ACCEL = 14, REVERSE_ACCEL = 3;
    double YAW_MAX = 2, YAW_FULL_SPEED = 8, YAW_GRIP = 1.1, DRAG = 0.0008, SLIDE_FACTOR = 0.8, VERGE = 6;
    double KERB_WIDTH = 2, KERB_GRIP = 0.85, BOOST_ACCEL = 6, BOOST_POWER = 250, BOOST_DRAIN = 0.25;
    double BOOST_REGEN = 0.005, DAMAGE_POWER_LOSS = 0.5, DOWNFORCE = 0, REV_LIMIT_SPEED = 75, BOOST_SYSTEM = 0;
    double OVERBOOST_SHARE = 0, OVERBOOST_TICKS = 0, OVERBOOST_RECHARGE_TICKS = 0, TYRE_GRIP = 1, TYRE_LIFE = 8000;
    double TYRE_WEAR = 0.03, TYRE_CLIFF = 0.2, TYRE_CLIFF_LENGTH = 800, CAR_RADIUS = 1.5, STALL_TICKS = 600;
} K;
static const double ROLL[4] = {0.01, 0.05, 0.6, 0.03};

static double num(const json::Value& o, const char* key, double def) {
    const json::Value& v = o[key];
    return v.kind == json::Value::Number && std::isfinite(v.num) ? v.num : def;
}

static double tyreGrip(double d) {
    double used = std::min(d, K.TYRE_LIFE) / K.TYRE_LIFE;
    double g = K.TYRE_GRIP * (1 - K.TYRE_WEAR * used);
    if (d > K.TYRE_LIFE) g *= 1 - K.TYRE_CLIFF * std::min(1.0, (d - K.TYRE_LIFE) / K.TYRE_CLIFF_LENGTH);
    return g;
}

// ---------------- Track ----------------
int N = 0;
vector<double> cx, cy, cw, segDx, segDy, segLen2, tnx, tny;  // tnx/tny: left normal at points
vector<int> csurf, ckerb;
vector<int> checkpoints;
double verge = 6;

// Racing line
vector<double> off, lx, ly, lk, ls;  // offset, point, curvature, cumulative arc
double lineLen = 0;
vector<double> vprof;  // target speed at each line point

struct Proj { int seg; double t, px, py, dist, width; int side; };

static Proj projectSeg(int i, double x, double y) {
    Proj p;
    double ax = cx[i], ay = cy[i], dx = segDx[i], dy = segDy[i];
    double t = ((x - ax) * dx + (y - ay) * dy) / segLen2[i];
    t = clampd(t, 0, 1);
    p.seg = i; p.t = t;
    p.px = ax + dx * t; p.py = ay + dy * t;
    p.dist = std::hypot(x - p.px, y - p.py);
    int j = (i + 1) % N;
    p.width = cw[i] + (cw[j] - cw[i]) * t;
    p.side = (dx * (y - p.py) - dy * (x - p.px)) >= 0 ? 1 : -1;
    return p;
}

static Proj projectAll(double x, double y) {
    Proj best = projectSeg(0, x, y);
    for (int i = 1; i < N; i++) {
        Proj p = projectSeg(i, x, y);
        if (p.dist < best.dist) best = p;
    }
    return best;
}

static Proj projectLocal(double x, double y, int hint) {
    Proj best = projectSeg(((hint - 6) % N + N) % N, x, y);
    for (int k = -5; k <= 20; k++) {
        Proj p = projectSeg(((hint + k) % N + N) % N, x, y);
        if (p.dist < best.dist) best = p;
    }
    if (best.dist > best.width / 2 + verge + 3) return projectAll(x, y);
    return best;
}


// ---------------- Racing line ----------------
double LINE_MARGIN = 1.6;
static FILE* tdbg = nullptr;
static double dbgDmg = 0;
double T_ROOM = 1.3, T_PASS = 4.2, T_SEP = 4.0, T_GAP = 7.0, T_MU = 0.6, T_CLOSE = 8.0, T_DEV = 0.025, T_BZ = 2.0, T_BZW = 0.0;

static void buildLine() {
    off.assign(N, 0);
    lx.assign(N, 0); ly.assign(N, 0); lk.assign(N, 0); ls.assign(N + 1, 0);
    tnx.assign(N, 0); tny.assign(N, 0);
    vector<double> lim(N);
    for (int i = 0; i < N; i++) {
        int a = (i - 1 + N) % N, b = (i + 1) % N;
        double dx = cx[b] - cx[a], dy = cy[b] - cy[a], l = std::hypot(dx, dy);
        tnx[i] = -dy / l; tny[i] = dx / l;
        lim[i] = std::max(0.0, cw[i] / 2 - LINE_MARGIN);
    }
    for (int i = 0; i < N; i++) { lx[i] = cx[i]; ly[i] = cy[i]; }
    // Minimum curvature: Gauss-Seidel on the second difference, offsets clamped to the track.
    for (int it = 0; it < 3000; it++) {
        for (int i = 0; i < N; i++) {
            int a2 = (i - 2 + N) % N, a1 = (i - 1 + N) % N, b1 = (i + 1) % N, b2 = (i + 2) % N;
            double qx = (-lx[a2] + 4 * lx[a1] + 4 * lx[b1] - lx[b2]) / 6;
            double qy = (-ly[a2] + 4 * ly[a1] + 4 * ly[b1] - ly[b2]) / 6;
            double o = (qx - cx[i]) * tnx[i] + (qy - cy[i]) * tny[i];
            o = clampd(o, -lim[i], lim[i]);
            off[i] = o;
            lx[i] = cx[i] + o * tnx[i];
            ly[i] = cy[i] + o * tny[i];
        }
    }
    for (int i = 0; i < N; i++) {
        int a = (i - 1 + N) % N, b = (i + 1) % N;
        double ax = lx[i] - lx[a], ay = ly[i] - ly[a], bx = lx[b] - lx[i], by = ly[b] - ly[i];
        double cxx = lx[b] - lx[a], cyy = ly[b] - ly[a];
        double cr = ax * by - ay * bx;
        lk[i] = 2 * cr / (std::hypot(ax, ay) * std::hypot(bx, by) * std::hypot(cxx, cyy));
    }
    vector<double> tmp(N);
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < N; i++) tmp[i] = (lk[(i - 1 + N) % N] + 2 * lk[i] + lk[(i + 1) % N]) / 4;
        lk = tmp;
    }
    ls[0] = 0;
    for (int i = 0; i < N; i++) {
        int b = (i + 1) % N;
        ls[i + 1] = ls[i] + std::hypot(lx[b] - lx[i], ly[b] - ly[i]);
    }
    lineLen = ls[N];
}

static void linePointAt(double s, double& x, double& y) {
    s = std::fmod(s, lineLen);
    if (s < 0) s += lineLen;
    int i = (int)(std::upper_bound(ls.begin(), ls.end(), s) - ls.begin()) - 1;
    i = std::max(0, std::min(N - 1, i));
    double segL = ls[i + 1] - ls[i];
    double f = segL > 1e-9 ? clampd((s - ls[i]) / segL, 0, 1) : 0;
    int j = (i + 1) % N;
    x = lx[i] + (lx[j] - lx[i]) * f;
    y = ly[i] + (ly[j] - ly[i]) * f;
}

// ---------------- Grip estimate ----------------
// mu per surface: asphalt, gravel, grass. Kerb = asphalt * KERB_GRIP.
double muEst[3] = {0.95, 0.55, 0.35};
bool muKnown[3] = {false, false, false};
bool muOracle = false;
double SAFETY = 0.99;
double BRAKE_FACTOR = 1.05;
int PROBE = 1;
double LA_K = 0.6, LA_C = 12, BOOST_GAIN = 8, LA_MAX = 30;

static double surfMu(int s) { return s == 3 ? muEst[0] * K.KERB_GRIP : muEst[s]; }

// ---------------- Yagmur modeli (RULES.md bolum 8) ----------------
// grip = mu * (1 - rain * wetLoss * WET_F). wetLoss gizli: iki farkli yagmur seviyesindeki
// olcumden hesaplanir; bilinmedigi surece her zaman guvenli (kotu) taraf varsayilir.
double rainNow = 0, rainRate = 0, rainPrevObs = 0, RAIN_LOOK_TICKS = 60;
double WET_F = 1.0;  // wet lastikte 0.3
const double WL_LO[3] = {0.25, 0.10, 0.20}, WL_HI[3] = {0.40, 0.20, 0.30};
double wlEst[3] = {0, 0, 0};
bool wlKnown[3] = {false, false, false};
bool haveRef[3] = {false, false, false}, refExact[3] = {false, false, false};
double refMu[3] = {0.95, 0.55, 0.35}, refR[3] = {0, 0, 0};
int lastProbeTick = -1000;

static double predMu(int s, double r) {
    if (!haveRef[s]) return refMu[s] * (1 - r * WL_HI[s] * WET_F);  // refMu = kuru alt sinir
    if (wlKnown[s]) {
        double w = wlEst[s] * WET_F;
        return refMu[s] / (1 - refR[s] * w) * (1 - r * w);
    }
    double w = (r > refR[s] ? WL_HI[s] : WL_LO[s]) * WET_F;  // her iki yonde de guvenli taraf
    return refMu[s] * (1 - r * w) / (1 - refR[s] * w);
}
static void onMeasure(int s, double mu, double r) {
    if (haveRef[s] && refExact[s] && !wlKnown[s] && std::fabs(r - refR[s]) > 0.15) {
        double m1 = refMu[s], r1 = refR[s];
        double den = WET_F * (m1 * r - mu * r1);
        if (std::fabs(den) > 1e-6) {
            double w = (m1 - mu) / den;
            if (w > WL_LO[s] - 0.03 && w < WL_HI[s] + 0.03) {
                wlEst[s] = clampd(w, WL_LO[s], WL_HI[s]);
                wlKnown[s] = true;
                std::fprintf(stderr, "WLKNOWN s=%d wl=%.4f\n", s, wlEst[s]);
            }
        }
    }
    haveRef[s] = true; refExact[s] = true; refMu[s] = mu; refR[s] = r; muKnown[s] = true;
}
static void onLowerBound(int s, double lb, double r) {
    if (lb >= 1.5) return;
    if (!haveRef[s]) { refMu[s] = std::max(refMu[s], lb / (1 - r * WL_LO[s] * WET_F)); return; }
    if (lb > predMu(s, r)) { refMu[s] = lb; refR[s] = r; refExact[s] = false; }
}
static void updateMuFromRain() {
    double rEff = std::min(1.0, rainNow + std::max(0.0, rainRate) * RAIN_LOOK_TICKS);
    for (int s = 0; s < 3; s++) muEst[s] = predMu(s, rEff);
}

static double engineAcc(double v) { return std::min(K.ENGINE_ACCEL, K.ENGINE_POWER / std::max(v, 1.0)) * (v < K.REV_LIMIT_SPEED ? 1 : 0); }

static void computeProfile(double distAhead) {
    double tg = tyreGrip(distAhead);
    vprof.assign(N, 0);
    vector<double> mu(N);
    for (int i = 0; i < N; i++) mu[i] = surfMu(csurf[i]) * tg * SAFETY;
    for (int i = 0; i < N; i++) {
        double m = std::min(mu[i], mu[(i - 1 + N) % N]);
        double k = std::fabs(lk[i]);
        double den = k - m * K.G * K.DOWNFORCE;
        double v = den <= 1e-9 ? 95 : std::sqrt(m * K.G / den);
        vprof[i] = std::min(v, 95.0);
    }
    // Backward pass (braking), two laps to wrap.
    for (int it = 2 * N - 1; it >= 0; it--) {
        int i = it % N, j = (i + 1) % N;
        double vj = vprof[j];
        double ds = ls[i + 1] - ls[i];
        double vg = vj;
        double v = vj;
        for (int rep = 0; rep < 2; rep++) {
            double m = mu[i] * std::max(0.5, 1 + K.DOWNFORCE * vj * vj);
            double kk = std::max(std::fabs(lk[i]), std::fabs(lk[j]));
            double lat = vg * vg * kk;
            double avail = std::sqrt(std::max(0.0, sq(m * K.G) - sq(lat))) * BRAKE_FACTOR;
            double a = std::min(avail, K.BRAKE_ACCEL) + K.DRAG * vj * vj + ROLL[csurf[i]] * vj;
            v = std::sqrt(vj * vj + 2 * a * ds);
            vg = std::min(v, vprof[i]);
        }
        if (v < vprof[i]) vprof[i] = v;
    }
}

static double profAt(double u) {  // u = fractional line index
    u = std::fmod(u, (double)N);
    if (u < 0) u += N;
    int i = (int)u;
    double f = u - i;
    return vprof[i % N] * (1 - f) + vprof[(i + 1) % N] * f;
}

// ---------------- State ----------------
struct Obs { double x, y, h, vx, vy, energy, damage, distance; int surface; bool boostActive; bool valid = false; };
struct Cmd { double thr, steer, boost; };

Obs prevObs;
Cmd prevCmd{0, 0, 0};
int hint = 0;
bool haveHint = false;
int stuckTicks = 0, reverseTicks = 0;
double reverseSteer = 0;
bool nearOthersPrev = false;

static double requestedLong(const Obs& o, const Cmd& c, double vLong, bool& braking, bool& pushingOut) {
    double thr = clampd(c.thr, -1, 1);
    double boost = clampd(c.boost, 0, 1);
    if (thr <= 0 || o.energy <= 0) boost = 0;
    bool overboost = K.BOOST_SYSTEM == 1;
    bool pushing = false;
    if (overboost) {
        pushing = o.boostActive || (boost > 0 && o.energy >= 1 - 1e-9);
        boost = 0;
    }
    braking = thr < 0 && vLong > 0.5;
    double power = 1 - K.DAMAGE_POWER_LOSS * o.damage;
    double v = std::max(std::fabs(vLong), 1.0);
    double revs = vLong < K.REV_LIMIT_SPEED ? 1 : 0;
    double engine = std::min(K.ENGINE_ACCEL, K.ENGINE_POWER / v) * revs;
    double extra = std::min(K.BOOST_ACCEL, K.BOOST_POWER / v) * revs;
    if (pushing) { extra = std::min(K.ENGINE_ACCEL, K.ENGINE_POWER / v) * K.OVERBOOST_SHARE * revs; boost = thr > 0 ? 1 : 0; }
    pushingOut = pushing;
    if (thr >= 0) return (thr * engine + boost * extra) * power;
    if (braking) return thr * K.BRAKE_ACCEL;
    return thr * K.REVERSE_ACCEL;
}

// Inverts one physics step to learn the grip of the surface the car was on.
static void estimateGrip(const Obs& a, const Cmd& c, const Obs& b) {
    if (muOracle) return;
    int s = a.surface;
    if (s < 0 || s > 3) return;
    int ms = s == 3 ? 0 : s;
    double kerbF = s == 3 ? K.KERB_GRIP : 1.0;
    double f0x = std::cos(a.h), f0y = std::sin(a.h);
    double vLong0 = a.vx * f0x + a.vy * f0y;
    double fac = tyreGrip(a.distance) * std::max(0.5, 1 + K.DOWNFORCE * vLong0 * vLong0) * kerbF;
    // Yaw clamp.
    double turnScale = std::min(1.0, std::fabs(vLong0) / K.YAW_FULL_SPEED);
    double cmdYaw = std::fabs(clampd(c.steer, -1, 1) * K.YAW_MAX * turnScale);
    double obsYaw = std::fabs(wrapA(b.h - a.h)) / K.DT;
    if (std::fabs(vLong0) > 3 && cmdYaw > obsYaw + 1e-4 && obsYaw > 1e-3) {
        double mu = obsYaw * std::max(std::fabs(vLong0), 1.0) / (K.YAW_GRIP * K.G) / fac;
        if (mu > 0.2 && mu < 1.5) onMeasure(ms, mu, rainPrevObs);
        return;  // friction-circle analysis below still valid, but one estimate per tick is enough
    }
    double f1x = std::cos(b.h), f1y = std::sin(b.h), n1x = -f1y, n1y = f1x;
    double vL = a.vx * f1x + a.vy * f1y, vS = a.vx * n1x + a.vy * n1y;
    double sp1 = std::hypot(b.vx, b.vy);
    double roll = ROLL[s];
    double A = K.DRAG * K.DT, B = 1 - roll * K.DT;
    double disc = B * B - 4 * A * sp1;
    if (disc < 0) return;
    double s0 = (B - std::sqrt(disc)) / (2 * A);
    if (s0 < 1e-6) return;
    double keep = sp1 / s0;
    double pvx = b.vx / keep, pvy = b.vy / keep;
    double aLo = (pvx * f1x + pvy * f1y - vL) / K.DT;
    double aSo = (pvx * n1x + pvy * n1y - vS) / K.DT;
    bool braking, pushing;
    double aLr = requestedLong(a, c, vL, braking, pushing);
    double aSr = -vS / K.DT;
    if (braking && vL + aLo * K.DT <= 1e-6) return;
    double totR = std::hypot(aLr, aSr), totO = std::hypot(aLo, aSo);
    if (totR < 0.5) return;
    if (totO < totR * 0.995) {
        double mu = totO / (K.SLIDE_FACTOR * K.G) / fac;
        if (mu > 0.2 && mu < 1.5) onMeasure(ms, mu, rainPrevObs);
    } else {
        double lb = totR / K.G / fac;
        onLowerBound(ms, lb, rainPrevObs);
    }
}

// ---------------- Main ----------------
int main() {
    std::ios::sync_with_stdio(false);
    const char* dbgPath = std::getenv("RAMDEBUG");
    FILE* dbg = dbgPath ? std::fopen(dbgPath, "w") : nullptr;
    bool debug = dbg != nullptr;
    std::string line;
    if (!std::getline(std::cin, line)) return 0;
    json::Value init = json::parse(line);
    int me = (int)init["you"].num;
    const json::Value& c = init["constants"];
#define LOADK(name) K.name = num(c, #name, K.name)
    LOADK(DT); LOADK(G); LOADK(ENGINE_ACCEL); LOADK(ENGINE_POWER); LOADK(BRAKE_ACCEL); LOADK(REVERSE_ACCEL);
    LOADK(YAW_MAX); LOADK(YAW_FULL_SPEED); LOADK(YAW_GRIP); LOADK(DRAG); LOADK(SLIDE_FACTOR); LOADK(VERGE);
    LOADK(KERB_WIDTH); LOADK(KERB_GRIP); LOADK(BOOST_ACCEL); LOADK(BOOST_POWER); LOADK(BOOST_DRAIN);
    LOADK(BOOST_REGEN); LOADK(DAMAGE_POWER_LOSS); LOADK(DOWNFORCE); LOADK(REV_LIMIT_SPEED); LOADK(BOOST_SYSTEM);
    LOADK(OVERBOOST_SHARE); LOADK(OVERBOOST_TICKS); LOADK(OVERBOOST_RECHARGE_TICKS); LOADK(TYRE_GRIP);
    LOADK(TYRE_LIFE); LOADK(TYRE_WEAR); LOADK(TYRE_CLIFF); LOADK(TYRE_CLIFF_LENGTH); LOADK(CAR_RADIUS);
    LOADK(STALL_TICKS);
    if (init["setup"]["tyres"].str == "wet") WET_F = 0.3;
    const json::Value& tr = init["track"];
    verge = num(tr, "verge", K.VERGE);
    for (auto& p : tr["points"].arr) {
        if (p.arr.size() < 3) continue;
        cx.push_back(p.arr[0].num); cy.push_back(p.arr[1].num); cw.push_back(p.arr[2].num);
        csurf.push_back(p.arr.size() > 3 ? (int)p.arr[3].num : 0);
        ckerb.push_back(p.arr.size() > 4 ? (int)p.arr[4].num : 0);
    }
    for (auto& v : tr["checkpoints"].arr) checkpoints.push_back((int)v.num);
    N = (int)cx.size();
    for (int i = 0; i < N; i++) if (csurf[i] < 0 || csurf[i] > 1) csurf[i] = 0;
    segDx.resize(N); segDy.resize(N); segLen2.resize(N);
    for (int i = 0; i < N; i++) {
        int j = (i + 1) % N;
        segDx[i] = cx[j] - cx[i]; segDy[i] = cy[j] - cy[i];
        segLen2[i] = std::max(1e-9, segDx[i] * segDx[i] + segDy[i] * segDy[i]);
    }
    auto envd = [](const char* k, double& v) { const char* e = std::getenv(k); if (e) v = std::atof(e); };
    envd("P_SAFETY", SAFETY); envd("P_BRAKE", BRAKE_FACTOR); envd("P_MARGIN", LINE_MARGIN);
    envd("P_LA_K", LA_K); { double pr = PROBE; envd("P_PROBE", pr); PROBE = (int)pr; } envd("P_LA_C", LA_C); envd("P_BOOSTGAIN", BOOST_GAIN); envd("P_LA_MAX", LA_MAX);
    if (const char* e = std::getenv("T_DBG")) tdbg = std::fopen((std::string(e) + std::to_string(me) + "_" + std::to_string(getpid())).c_str(), "w");
    envd("T_ROOM", T_ROOM); envd("T_PASS", T_PASS); envd("T_SEP", T_SEP); envd("T_GAP", T_GAP); envd("T_MU", T_MU); envd("T_CLOSE", T_CLOSE); envd("T_DEV", T_DEV); envd("T_BZ", T_BZ); envd("T_BZW", T_BZW);
    if (const char* e = std::getenv("P_MUTRUE")) {
        double a = 0, b = 0, g = 0;
        if (std::sscanf(e, "%lf,%lf,%lf", &a, &b, &g) == 3) {
            muEst[0] = a; muEst[1] = b; muEst[2] = g;
            muKnown[0] = muKnown[1] = muKnown[2] = true;
            for (int s = 0; s < 3; s++) { refMu[s] = muEst[s]; haveRef[s] = refExact[s] = true; }
            muOracle = true;
        }
    }
    FILE* dump = nullptr;
    if (const char* e = std::getenv("P_DUMP")) dump = std::fopen(e, "w");
    bool knownPrev[3] = {muKnown[0], muKnown[1], muKnown[2]};
    int nRecompute = 0;
    buildLine();
    computeProfile(0);
    double lastProfileMu[3] = {muEst[0], muEst[1], muEst[2]};
    double lastProfileDist = 0;
    double maxUs = 0;

    while (std::getline(std::cin, line)) {
        auto t0 = std::chrono::steady_clock::now();
        timespec c0{}; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0);
        json::Value msg = json::parse(line);
        if (msg["type"].str != "tick") continue;
        Cmd cmd{1, 0, 0};
        const json::Value* car = nullptr;
        for (auto& cv : msg["cars"].arr)
            if ((int)cv["id"].num == me) car = &cv;
        if (car && N >= 3) {
            const json::Value& cr = *car;
            Obs o;
            o.x = cr["x"].num; o.y = cr["y"].num; o.h = cr["heading"].num;
            o.vx = cr["vx"].num; o.vy = cr["vy"].num;
            o.energy = cr["energy"].num; o.damage = cr["damage"].num; o.distance = cr["distance"].num;
            o.surface = (int)cr["surface"].num; o.boostActive = cr["boostActive"].boolean; o.valid = true;
            int tick = (int)msg["tick"].num;
            {
                double r = clampd(msg["rain"].num, 0, 1);
                double d = r - rainNow;
                rainRate = tick > 0 ? 0.8 * rainRate + 0.2 * d : 0;
                rainNow = r;
            }

            // Other cars nearby (collisions spoil the grip estimate).
            bool nearOthers = false;
            for (auto& cv : msg["cars"].arr) {
                if ((int)cv["id"].num == me || cv["finished"].boolean || cv["dnf"].boolean) continue;
                if (std::hypot(cv["x"].num - o.x, cv["y"].num - o.y) < 6) nearOthers = true;
            }

            Proj p = haveHint ? projectLocal(o.x, o.y, hint) : projectAll(o.x, o.y);
            hint = p.seg; haveHint = true;
            bool nearWall = p.dist > p.width / 2 + verge - 0.3;
            if (prevObs.valid && !nearWall && !nearOthers && !nearOthersPrev) estimateGrip(prevObs, prevCmd, o);
            nearOthersPrev = nearOthers;
            if (!muOracle) updateMuFromRain();

            bool recompute = false;
            for (int s = 0; s < 3; s++) if (std::fabs(muEst[s] - lastProfileMu[s]) > 0.002) recompute = true;
            if (o.distance - lastProfileDist > 200) recompute = true;
            for (int s = 0; s < 3; s++)
                if (muKnown[s] && !knownPrev[s]) {
                    knownPrev[s] = true;
                    std::fprintf(stderr, "MUKNOWN s=%d t=%d mu=%.4f\n", s, tick, muEst[s]);
                }
            if (recompute) {
                nRecompute++;
                computeProfile(o.distance + 400);
                for (int s = 0; s < 3; s++) lastProfileMu[s] = muEst[s];
                lastProfileDist = o.distance;
            }

            double fx = std::cos(o.h), fy = std::sin(o.h);
            double vLong = o.vx * fx + o.vy * fy;
            double speed = std::hypot(o.vx, o.vy);
            double v = std::max(vLong, 0.0);

            // Position along the racing line.
            double u = p.seg + p.t;
            double sNow = ls[p.seg] + (ls[p.seg + 1] - ls[p.seg]) * p.t;
            double L = clampd(LA_K * v + LA_C, 6, LA_MAX);
            double tx, ty;
            linePointAt(sNow + L, tx, ty);

            // Trafik: yavas araci yan cizgiden gec; yer yoksa mesafeli takip et. Arkadakiler icin fren yok.
            double vFollow = 1e9;
            bool passing = false;
            {
                int jt = (int)(std::upper_bound(ls.begin(), ls.end(), std::fmod(sNow + L, lineLen)) - ls.begin()) - 1;
                jt = std::max(0, std::min(N - 1, jt));
                double room = cw[jt] / 2 - T_ROOM;
                double myOff = p.dist * p.side;
                double lineOff = off[jt];
                double want = 0, bestKey = 1e9;
                bool haveWant = false;
                for (auto& cv : msg["cars"].arr) {
                    if ((int)cv["id"].num == me || cv["finished"].boolean || cv["dnf"].boolean) continue;
                    double ox = cv["x"].num, oy = cv["y"].num;
                    double dx = ox - o.x, dy = oy - o.y;
                    double ahead = dx * fx + dy * fy;
                    if (ahead < -8 || ahead > 80 || dx * dx + dy * dy > 85 * 85) continue;
                    Proj q = projectLocal(ox, oy, p.seg);
                    double ovx = cv["vx"].num, ovy = cv["vy"].num;
                    double otherOff = q.dist * q.side;
                    double oRate = (-ovx * segDy[q.seg] + ovy * segDx[q.seg]) / std::sqrt(segLen2[q.seg]);
                    double otherPred = clampd(otherOff + clampd(oRate, -4, 4) * 0.6, -room - 1, room + 1);
                    double sep = std::fabs(myOff - otherOff);
                    double sepLine = std::fabs(lineOff - otherPred);
                    bool dbg = tdbg && dx * dx + dy * dy < 30 * 30;
                    double oAlong = ovx * fx + ovy * fy;
                    double closing = v - oAlong;
                    double latThr = T_PASS + 1.0 + (closing > 6 ? 3.0 : 0.0);
                    if (sep > latThr && sepLine > latThr) {
                        if (dbg) std::fprintf(tdbg, "t%d me%d o%d ah=%.1f sep=%.1f sepL=%.1f skip\n", tick, me, (int)cv["id"].num, ahead, sep, sepLine);
                        continue;
                    }
                    double ttc = closing > 0.3 ? (ahead - 3.5) / closing : 1e9;
                    bool relevant = ahead > 0 ? (ttc < 5.0 || ahead < 30) : sep < T_PASS + 1.0;
                    if (!relevant) {
                        if (dbg) std::fprintf(tdbg, "t%d me%d o%d ah=%.1f irrelevant ttc=%.1f\n", tick, me, (int)cv["id"].num, ahead, ttc);
                        continue;
                    }
                    double roomL = room - otherPred, roomR = otherPred + room;
                    double curSide = myOff >= otherOff ? 1 : -1;
                    double rCur = curSide > 0 ? roomL : roomR;
                    double side;
                    if (ahead < 25 || rCur >= T_PASS) side = curSide;
                    else side = roomL >= roomR ? 1 : -1;
                    double r = side > 0 ? roomL : roomR;
                    double key = ahead > 0 ? ahead : -1;
                    if (key < bestKey) {
                        bestKey = key;
                        double w = otherPred + side * T_PASS;
                        if (ahead < 12) w = side > 0 ? std::max(w, myOff) : std::min(w, myOff);
                        want = clampd(w, -room, room);
                        haveWant = true;
                    }
                    double vf = 1e9;
                    if (ahead > 0 && (sep < T_SEP || std::fabs(want - otherPred) < T_SEP || curSide != side)) {
                        double gap = std::max(0.0, ahead - T_GAP);
                        vf = std::sqrt(sq(std::max(oAlong, 0.0)) + 2 * T_MU * muEst[0] * K.G * gap);
                    } else if (ahead > 0 && sep < T_PASS + 3.0) {
                        double gap = std::max(0.0, ahead - 8);
                        vf = std::sqrt(sq(std::max(oAlong, 0.0) + T_CLOSE) + 2 * T_MU * muEst[0] * K.G * gap);
                    }
                    if (ahead > -4 && ahead < 8 && r < T_PASS - 0.2) vf = std::min(vf, std::max(0.0, oAlong - 3));
                    vFollow = std::min(vFollow, vf);
                    if (dbg)
                        std::fprintf(tdbg, "t%d me%d o%d ah=%.1f sep=%.1f sepL=%.1f my=%.1f oth=%.1f pred=%.1f line=%.1f want=%.1f v=%.1f oA=%.1f r=%.1f vf=%.1f\n",
                                     tick, me, (int)cv["id"].num, ahead, sep, sepLine, myOff, otherOff, otherPred, lineOff, want, v, oAlong, r, vf);
                }
                if (haveWant) {
                    double vMinAhead = profAt(u);
                    for (double tt = 0.5; tt <= 2.01; tt += 0.5) vMinAhead = std::min(vMinAhead, profAt(u + tt * v / 5.0));
                    if (vMinAhead < v - T_BZ) want = clampd(want, myOff - T_BZW, myOff + T_BZW);
                    double shift = want - lineOff;
                    tx += shift * tnx[jt];
                    ty += shift * tny[jt];
                    passing = std::fabs(shift) > 0.5;
                }
            }

            int curSurf = o.surface;
            bool offTrack = p.dist > p.width / 2 + 0.5 && curSurf == 2;
            if (offTrack) {
                // head back towards the centre line, a bit ahead
                int j = (p.seg + 3) % N;
                tx = cx[j]; ty = cy[j];
            }

            double dxT = tx - o.x, dyT = ty - o.y;
            double dT = std::max(1.0, std::hypot(dxT, dyT));
            double alpha = wrapA(std::atan2(dyT, dxT) - o.h);
            double kappa = 2 * std::sin(alpha) / dT;
            double turnScale = std::min(1.0, std::fabs(vLong) / K.YAW_FULL_SPEED);
            double wantYaw = kappa * std::max(v, 1.0);
            double steer = turnScale > 1e-3 ? clampd(wantYaw / (K.YAW_MAX * turnScale), -1, 1) : (alpha > 0 ? 1 : -1);

            // Grip available now.
            double muNow = (curSurf <= 3 ? surfMu(curSurf) : muEst[0]) * tyreGrip(o.distance) *
                           std::max(0.5, 1 + K.DOWNFORCE * vLong * vLong);
            double gripYaw = K.YAW_GRIP * muNow * K.G / std::max(std::fabs(vLong), 1.0);
            double yaw = clampd(steer * K.YAW_MAX * turnScale, -gripYaw, gripYaw);
            double aLat = std::fabs(yaw) * std::fabs(vLong);
            double avail = std::sqrt(std::max(0.0, sq(muNow * K.G) - sq(aLat))) * 0.97;
            double availBrake = std::sqrt(std::max(0.0, sq(muNow * K.G) - sq(std::min(aLat, 0.8 * muNow * K.G)))) * 0.97;

            // Speed target.
            double ds = std::max(1e-3, ls[p.seg + 1] - ls[p.seg]);
            double vt = std::min(profAt(u), profAt(u + v * K.DT / ds));
            if (offTrack) vt = std::min(vt, 12.0);
            if (tdbg) {
                std::fprintf(tdbg, "STAT t%d me%d dmg=%.3f v=%.1f vt=%.1f prof=%.1f vF=%.1f mu=%.3f/%.3f off=%.1f line=%.1f w=%.1f pass=%d surf=%d\n",
                             tick, me, o.damage, v, vt, profAt(u), vFollow, muEst[0], muEst[1], p.dist * p.side, off[p.seg], p.width, (int)passing, curSurf);
                dbgDmg = o.damage;
            }
            if (passing) vt *= 0.97;
            {
                double dev = std::fabs(p.dist * p.side - off[p.seg]);
                if (dev > 1.5) vt *= std::max(0.85, 1 - T_DEV * (dev - 1.5));
            }
            vt = std::min(vt, vFollow);
            double thr, boost = 0;
            bool probeNow = PROBE && curSurf == 1 && !muKnown[1] && v > 3 && aLat < 0.35 * muNow * K.G &&
                            !nearOthers && p.dist < p.width / 2 + verge - 3;
            // Yagmur sondasi: kuru referans var ama wetLoss bilinmiyor ve yagmur yeterince degisti.
            bool rainProbe = PROBE && !muOracle && curSurf <= 1 && haveRef[curSurf] && refExact[curSurf] &&
                             !wlKnown[curSurf] && std::fabs(rainNow - refR[curSurf]) > 0.2 && v > 8 &&
                             tick - lastProbeTick > 20 && aLat < 0.35 * muNow * K.G && !nearOthers &&
                             p.dist < p.width / 2 + verge - 3;
            if (v < vt) {
                double need = (vt - v) / K.DT + K.DRAG * v * v + ROLL[curSurf & 3] * v;
                double eng = engineAcc(v) * (1 - K.DAMAGE_POWER_LOSS * o.damage);
                double a = std::min(need, avail);
                thr = eng > 1e-6 ? clampd(a / eng, 0, 1) : 1;
                if (tick == 0) { thr = 1; boost = 1; }  // grip probe: saturates the friction circle
                else if (probeNow) thr = 1;  // cakil tutunma sondasi: tek tik tam gaz
                else if (thr >= 0.999 && v > 18 && o.energy > 0) {
                    double extra = K.BOOST_SYSTEM == 1 ? 0 : std::min(K.BOOST_ACCEL, K.BOOST_POWER / std::max(v, 1.0));
                    double vAhead = std::min(profAt(u + 2.0 * v / 5.0), profAt(u + 4.0 * v / 5.0));
                    if (K.BOOST_SYSTEM == 1) { if (vAhead > v + 15) boost = 1; }
                    else if (eng + extra <= avail && vAhead > v + BOOST_GAIN) boost = 1;
                }
            } else {
                double need = (v - vt) / K.DT - K.DRAG * v * v - ROLL[curSurf & 3] * v;
                double a = std::min(need, v > vt + 0.7 ? availBrake : avail);
                thr = a > 0 ? -clampd(a / K.BRAKE_ACCEL, 0, 1) : 0;
                if (probeNow && v > 5) thr = -1;  // cakil sondasi: tek tik tam fren
            }
            if (rainProbe) { thr = -1; boost = 0; lastProbeTick = tick; }  // yagmur sondasi: tek tik tam fren

            // Recovery: wrong way, stuck.
            double tdx = segDx[p.seg], tdy = segDy[p.seg], tl = std::sqrt(segLen2[p.seg]);
            double along = (fx * tdx + fy * tdy) / tl;
            if (reverseTicks > 0) {
                reverseTicks--;
                thr = -1; steer = reverseSteer; boost = 0;
            } else {
                if (speed < 1.0 && tick > 20) stuckTicks++; else stuckTicks = 0;
                if (stuckTicks > 30) {
                    reverseTicks = 25; stuckTicks = 0;
                    reverseSteer = alpha > 0 ? -1 : 1;
                }
                if (along < 0 && speed < 8) {
                    // turn around: full lock towards the track direction, gentle throttle
                    double want = std::atan2(tdy, tdx);
                    double d = wrapA(want - o.h);
                    steer = d > 0 ? 1 : -1;
                    thr = 0.5; boost = 0;
                }
            }

            cmd = {thr, steer, boost};
            if (dump)
                std::fprintf(dump, "%d %.2f %.3f %.3f %.3f %.3f %.0f %d %.4f %.1f %.3f\n", tick, sNow, v, vt, profAt(u), thr, boost, curSurf,
                             o.energy, o.distance, muEst[0]);
            if (debug)
                std::fprintf(dbg, "T%d v=%.2f vt=%.2f thr=%.2f st=%.3f b=%.0f off=%.2f lineOff=%.2f hw=%.2f seg=%d alpha=%.3f yaw=%.3f gy=%.3f muN=%.3f s=%d k=%.4f\n",
                             tick, v, vt, thr, steer, boost, p.dist * p.side, off[p.seg], p.width / 2, p.seg, alpha, yaw, gripYaw, muNow, curSurf, lk[p.seg]);
            prevObs = o;
            rainPrevObs = rainNow;
            prevCmd = cmd;
            if (tick % 200 == 0)
                std::fprintf(stderr, "t%d v=%.1f vt=%.1f mu=%.3f/%.3f/%.3f known=%d%d%d dmg=%.3f prof=%d\n", tick, v, vt,
                             muEst[0], muEst[1], muEst[2], muKnown[0], muKnown[1], muKnown[2], o.damage, nRecompute);
        }
        std::printf("%.5f %.5f %d\n", cmd.thr, cmd.steer, cmd.boost > 0 ? 1 : 0);
        std::fflush(stdout);
        double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (us > maxUs) {
            timespec c1{}; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1);
            double cpu = (c1.tv_sec - c0.tv_sec) * 1e6 + (c1.tv_nsec - c0.tv_nsec) / 1e3;
            maxUs = us;
            std::fprintf(stderr, "new max tick time %.0f us (cpu %.0f us) at tick %d\n", us, cpu, (int)msg["tick"].num);
        }
    }
}
