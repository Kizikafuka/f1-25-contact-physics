// SPDX-License-Identifier: MIT
// Contact Sim (TEST ONLY), shared by two variants (KIZI_SIM_HEAVY 0 = light, 1 = heavy). See research/CONTACT_HANDLER_RE.md.
//
// The game's car-to-car contact handler (0x142f04040 on the Steam build we read) is a contact MODIFIER: it edits one contact
// record (rsi) before the engine's solver reads it. We hook the handler's common epilogue, which every path reaches after all
// of the game's own edits, with a stub that calls on_contact(contact) on the physics thread.
//   contact+0x32 flag byte (bit 0 = the game's own "ignore this contact"), +0x38/+0x40 the two collision objects,
//   +0x48/+0x50 type tags ('CARW' wheel, 'CARB' body), +0x64 mass ratio, +0x70 contact point, +0x80 normal.
//   car body (see ai_tweaks.cpp): +0x1c0 position, +0x210 angular velocity, +0x220 velocity, +0x378 -> centre of mass,
//   +0xd0/+0xe0/+0xf0 world inverse inertia rows, +0x438 inverse mass, +0x46c flags (1 linear, 2 angular).
//   wheels: [[vehicle+0x580]+0x70+8i], +0x2f0 world position.
// LIGHT: only rewrites the contact normal of a tyre-on-tyre contact from the two wheel centres (keeps the vertical part the
//   game's assists remove), and leaves the engine's response alone.
// HEAVY: also computes its own rigid-body response (restitution, Coulomb friction, both inertias) for car-car contacts, applies
//   it with the game's own apply-impulse function (0x1440c12e0) and, optionally, tells the engine to ignore the contact.
#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "kizi_mem.hpp"

#ifndef KIZI_SIM_HEAVY
#define KIZI_SIM_HEAVY 0
#endif
#ifndef SIM_TAG
#if KIZI_SIM_HEAVY
#define SIM_TAG "[contact-sim-heavy]"
#else
#define SIM_TAG "[contact-sim-light]"
#endif
#endif

// Settings are read through sim::cfg. A test addon declares its own options here; with KIZI_SIM_EMBED (Contact Physics,
// "Physics mode: Realistic") the host addon defines sim::cfg itself and calls sim::start() from its own load.
#ifndef KIZI_SIM_EMBED
SWOFTY_SETTING(std::string_view, normal_mode, "full");
SWOFTY_SETTING(std::string_view, apply_to, "all");
SWOFTY_SETTING(bool, contact_log, true);
#if KIZI_SIM_HEAVY
SWOFTY_SETTING(std::string_view, restitution, "medium");
SWOFTY_SETTING(std::string_view, friction, "medium");
SWOFTY_SETTING(std::string_view, separation, "low");
SWOFTY_SETTING(std::string_view, engine_response, "add");
SWOFTY_SETTING(std::string_view, exaggerate, "off");
SWOFTY_SETTING(bool, tyre_spin, true);
SWOFTY_SETTING(bool, ai_impulse, true);
#endif
namespace sim::cfg {
inline bool active() { return true; }
inline std::string_view normal_mode() { return ::normal_mode.get(); }
inline std::string_view apply_to() { return ::apply_to.get(); }
inline bool contact_log() { return ::contact_log.get(); }
#if KIZI_SIM_HEAVY
inline std::string_view restitution() { return ::restitution.get(); }
inline std::string_view friction() { return ::friction.get(); }
inline std::string_view separation() { return ::separation.get(); }
inline std::string_view engine_response() { return ::engine_response.get(); }
inline std::string_view exaggerate() { return ::exaggerate.get(); }
inline bool tyre_spin() { return ::tyre_spin.get(); }
inline bool ai_impulse() { return ::ai_impulse.get(); }
inline bool walls() { return true; }
inline float damage_boost() { return 0.0f; }
inline std::string_view safety_limits() { return "all"; }
inline bool knight() { return false; }
inline int car_id(uint64_t) { return -1; }
inline bool replay() { return false; }
inline float big_bounce() { return 1.0f; }
inline float launch_boost() { return 1.0f; }
inline float launch_cap() { return 3.0f; }
inline void lifted(uint64_t, float) {}
#endif
}  // namespace sim::cfg
#endif

namespace sim {

struct V3 {
    float x = 0, y = 0, z = 0;
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float len(V3 a) { return std::sqrt(dot(a, a)); }
inline bool finite(V3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
inline V3 norm(V3 a)
{
    float l = len(a);
    return l > 1e-6f ? a * (1.0f / l) : V3{};
}
// Direct reads and writes for the physics thread: ReadProcessMemory is a system call, and with ~100 reads per contact record
// it cost frames. These only check for a null / absurd address; every pointer used is one the game itself dereferences here.
inline bool mread(uint64_t a, void *out, size_t n)
{
    if (a < 0x10000 || a > 0x00007FFFFFFF0000ull)
        return false;
    memcpy(out, reinterpret_cast<const void *>(a), n);
    return true;
}
template <class T> inline bool mread(uint64_t a, T &out) { return mread(a, &out, sizeof out); }
inline bool mwrite(uint64_t a, const void *data, size_t n)
{
    if (a < 0x10000 || a > 0x00007FFFFFFF0000ull)
        return false;
    memcpy(reinterpret_cast<void *>(a), data, n);
    return true;
}

inline bool rd3(uint64_t a, V3 &v)
{
    float f[3];
    if (!mread(a, f, 12))
        return false;
    v = {f[0], f[1], f[2]};
    return finite(v);
}

uint64_t g_last_slot;                              // the handler's "last contact" global (rip-relative in its first compare)
using ApplyImpulseFn = void (*)(void *body, const float *impulse, const float *point);
ApplyImpulseFn g_apply;

struct Car {
    uint64_t veh = 0, body = 0, wheel[4] = {};
    float invm = 0;
    V3 pos, com, lin, ang, row[3], up, fwd, left;
    bool human = false;
    uint8_t vflag = 0;
};

uint64_t vehicle_of(uint64_t obj)
{
    uint64_t p = obj;
    for (uint32_t off : {0x150u, 0x18u, 0x108u, 0x458u})
        if (!p || !mread(p + off, p))
            return 0;
    uint64_t veh = 0;
    return p && mread(p + 8, veh) ? veh : 0;
}

std::atomic<float> g_dbg_invm{0};                  // last values seen while loading a car (for the log)
std::atomic<uint32_t> g_dbg_flags{0}, g_dbg_vflag{0};

// 0 = loaded, else the step that failed (counted in the 30 s summary): 1 physics chain, 2 inverse mass, 3 body flags,
// 4 velocity / position / centre of mass, 5 inertia rows, 6 wheels.
int load_car(uint64_t veh, Car &c)
{
    uint64_t phys = 0, rb = 0, comp = 0, set = 0;
    uint32_t flags = 0;
    float mass_factor = 0;
    c.veh = veh;
    if (!mread(veh + 0x558, phys) || !phys || !mread(phys + 0x340, rb) || !rb ||
        !mread(rb + 0x18, c.body) || !c.body)
        return 1;
    if (!mread(c.body + 0x438, c.invm) || !(c.invm > 1e-9f) || !(c.invm < 100.0f))
        return g_dbg_invm = c.invm, 2;
    g_dbg_invm = c.invm;
    if (!mread(c.body + 0x46c, flags) || (flags & 3) == 0 || !mread(veh + 0x130, c.vflag))
        return g_dbg_flags = flags, 3;
    g_dbg_flags = flags, g_dbg_vflag = c.vflag;
    if (!rd3(c.body + 0x220, c.lin) || !rd3(c.body + 0x210, c.ang) || !rd3(c.body + 0x1c0, c.pos) || !rd3(c.body + 0x1a0, c.up) || !rd3(c.body + 0x1b0, c.fwd) || !rd3(c.body + 0x190, c.left) ||
        !mread(c.body + 0x378, comp) || !comp || !rd3(comp, c.com))
        return 4;
    for (int i = 0; i < 3; i++)
        if (!rd3(c.body + 0xd0 + 0x10 * i, c.row[i]))
            return 5;
    if (mread(phys + 0x3e4, mass_factor))
        c.human = mass_factor > 47.5f;
    if (!mread(veh + 0x580, set) || !set)
        return 6;
    for (int i = 0; i < 4; i++)
        if (!mread(set + 0x70 + 8 * i, c.wheel[i]) || !c.wheel[i])
            return 6;
    return 0;
}

V3 inv_inertia(const Car &c, V3 v) { return c.row[0] * v.x + c.row[1] * v.y + c.row[2] * v.z; }
V3 point_velocity(const Car &c, V3 r) { return c.lin + cross(c.ang, r); }
// 1/m_eff of the body along direction d at lever r: invm + d . ((I^-1 (r x d)) x r)
float k_along(const Car &c, V3 r, V3 d) { return c.invm + dot(d, cross(inv_inertia(c, cross(r, d)), r)); }

bool nearest_wheel(const Car &c, V3 p, V3 &centre, float &dist)
{
    dist = 1e9f;
    bool ok = false;
    for (uint64_t w : c.wheel) {
        V3 pos;
        if (!rd3(w + 0x2f0, pos))
            continue;
        float d = len(pos - p);
        if (d < dist)
            dist = d, centre = pos, ok = true;
    }
    return ok;
}

// Surface speed of a ROLLING tyre at point p, relative to its hub (wheel centre c): the tyre spins at w = (up x v_hub) / R,
// so its bottom point is still on the road, its top moves at 2x the car's speed and its back moves UP, its front DOWN.
// In a tyre-on-tyre touch from behind, the front of the chasing car's front tyre moves down while the back of the other car's
// rear tyre moves up: rubber on rubber, the friction between those surfaces lifts the chasing car (the real wheel-over-wheel
// launch). Without the spin both surfaces look still and nothing lifts. R = 0.36 m (an F1 tyre); no wheel slip assumed.
V3 tyre_surface_velocity(const Car &car, V3 c, V3 p)
{
    V3 up = norm(car.up);
    V3 hub = point_velocity(car, c - car.com);
    V3 v = hub - up * dot(hub, up);                // hub speed along the road
    V3 w = cross(up, v) * (1.0f / 0.36f);
    return cross(w, p - c);
}

// --- log ring (filled on the physics thread, printed by the worker) ------------------------------------------------------
struct Sample {
    uint32_t tag_a, tag_b;
    uint8_t flag32;
    bool tyre, human_a, human_b;
    float ratio, ny_old, ny_new, vn, delta_v, vt, mu_used, lift;
    uint64_t body_a, body_b;                       // for the per-touch log (the worker reads their height afterwards)
    float dvy_a, dvy_b;                            // vertical speed we gave each car in this record (m/s)
    float tread;                                   // tyre touch: 1 = tread on tread, 0 = sidewall on sidewall (0.9.0)
};
constexpr uint32_t RING = 4096;                    // ~800 records/s, the worker reads every 50 ms
Sample g_ring[RING];
std::atomic<uint32_t> g_ring_next{0};
std::atomic<uint32_t> g_seen{0}, g_carcar{0}, g_tyre{0}, g_rewritten{0}, g_applied{0}, g_ignored{0};
std::atomic<float> g_max_dv{0}, g_max_ny{0}, g_max_lift{0};
std::atomic<uint32_t> g_spin_touches{0}, g_step_capped{0};
// 0.9.0 (the iRacing guide pass): tread / sidewall tyre touches, bounces spread over several steps, lifts capped, friction
// pushes trimmed by the energy guard (logged every 30 s)
std::atomic<uint32_t> g_tread_touches{0}, g_side_touches{0}, g_spread{0}, g_lift_capped{0}, g_guard_trims{0};
std::atomic<uint32_t> g_wow{0};                    // 1.1.0: wheel-over-wheel records at speed (tread on tread above 120 km/h)
std::atomic<float> g_lift_asked{0};
// why a record was not handled: 0 no object, 1 no vehicle (wall / ground), 2 same vehicle, 3 car A load, 4 car B load, 5 apply-to,
// 6 contact point / normal, 7 neither car flagged (veh+0x130 bit 3)
std::atomic<uint32_t> g_rej[8];

float normal_strength()
{
    std::string_view v = cfg::normal_mode();
    return v == "half" ? 0.5f : v == "full" ? 1.0f : 0.0f;
}

#if KIZI_SIM_HEAVY
float restitution_value()
{
    std::string_view v = cfg::restitution();
    return v == "low" ? 0.1f : v == "medium" ? 0.25f : v == "high" ? 0.4f : 0.0f;   // cars crumple: low bounce (0.0.8 values, tuned in tests)
}
float friction_scale()
{
    std::string_view v = cfg::friction();
    return v == "low" ? 0.5f : v == "medium" ? 1.0f : v == "high" ? 1.5f : 0.0f;
}
// Testing: makes the own response bigger than real so it can be felt. Scales the bounce (capped at 0.8 of the closing speed)
// and the friction between the touching parts (capped at 2.0), so hits shove and turn cars harder.
float exaggerate_factor()
{
    std::string_view v = cfg::exaggerate();
    return v == "1.5" ? 1.5f : v == "2" ? 2.0f : v == "3" ? 3.0f : v == "5" ? 5.0f : v == "10" ? 10.0f : v == "20" ? 20.0f : 1.0f;
}
// 0.9.9: above x3 the caps grow with the strength (bounce 0.8 x strength / 3, friction = strength), so x5 / x10 / x20 really
// push harder: cars leave a hit faster than they came in (arcade). Up to x3 the 0.8 / 3.0 caps are unchanged.
float bounce_cap(float x) { return std::max(0.8f, 0.8f * x / 3.0f); }
float friction_cap(float x) { return std::max(3.0f, x); }
float separation_speed()
{
    std::string_view v = cfg::separation();
    return v == "low" ? 0.15f : v == "medium" ? 0.3f : v == "high" ? 0.6f : 0.0f;
}
#endif

#if KIZI_SIM_HEAVY
// --- 1.6.0 prototype: impact values by angle (Knight & Bernard 2003) and checks against them -----------------------------
// M. Knight, J. Bernard, "Simulation of Vehicle Collisions in Real Time" (2003), after Macmillan (1983): a vehicle crash keeps
// little of its normal speed (restitution e 0.0 - 0.3), and the right e depends on the angle of attack: a cosine-shaped
// curve from 0.3 for a glancing hit (the car is redirected and keeps most of its energy) to 0.05 at 90 degrees (head-on:
// almost all of it is gone). Friction likewise, 0.3 glancing -> 0 head-on, so a head-on hit gives no unreal yaw rate.
// Adaptation (not in the paper): alpha is the angle between the velocity at the contact point (the relative velocity for two
// cars) and the contact surface, not the car's heading vs the wall: a car sliding sideways into a wall is head-on for its
// energy. Knight only covers one car and a wall; car on car uses the same values (adaptation), tyre on tyre keeps its own
// rubber values (no paper covers rolling tyres). Knight's numbers are his "pragmatic" tuning; every hard hit is checked in
// the log against his closed form (eq. 15-17).
// The game's own solver is already a sequential-impulse solver (Catto, GDC 2006: accumulated, clamped impulses, warm
// started); it stops the closing speed. What it lacks: the bounce (Catto: "easy to add back in", from the normal speed
// BEFORE the solve), and a cap on what its penetration push leaks into the velocity (Catto's own TODO: "bias impulses
// shouldn't affect the velocity state"), which can throw cars apart faster than they hit. Both are done here, per hit.
struct KnightV {
    float alpha_deg, e, mu;
};
inline KnightV knight_values(float vn, float vt)
{
    float a = std::atan2(std::max(vn, 0.0f), std::max(vt, 1e-4f));   // 0 = glancing, pi/2 = head-on
    float w = 0.5f * (1.0f - std::cos(2.0f * a));                    // the cosine-shaped blend, 0 -> 1
    return {a * 57.2958f, 0.3f - 0.25f * w, 0.3f * (1.0f - w)};
}
inline V3 flat(V3 v) { return {v.x, 0.0f, v.z}; }   // the yaw plane (world horizontal)
inline float yaw_inv(const Car &c)               // 1 / Izz, about the car's own up axis
{
    V3 u = norm(c.up);
    return dot(u, inv_inertia(c, u));
}
inline float yaw_rate(V3 ang, V3 up) { return dot(ang, norm(up)) * 57.2958f; }   // deg/s
// Knight eq. 18's yaw-plane energy: 1/2 m V^2 + 1/2 Izz r^2 (J), r in rad/s
inline float yaw_energy(float invm, float iyaw, V3 lin, float r)
{
    V3 f = flat(lin);
    return 0.5f * dot(f, f) / invm + (iyaw > 1e-9f ? 0.5f * r * r / iyaw : 0.0f);
}
// Knight eq. 15-17 in 3D: the hit's impulse acts along d = n + mu t (t = the friction direction), sized so the normal speed
// at the point goes from p1 (closing) to e p1 (parting): Jn = (1 + e) p1 / K, K = the normal point-speed change per unit
// impulse along d (Knight's h - mu k; for two cars both bodies add up, adaptation). Gives the bodies' state after the hit.
struct Body1 {
    V3 lin, ang;
};
inline float k_dir(const Car &c, V3 r, V3 n, V3 d) { return dot(n, d * c.invm + cross(inv_inertia(c, cross(r, d)), r)); }
// one car (n from the wall into the car, t against the car's slide along it, p1 = speed into the wall)
inline Body1 knight_wall(const Car &C, V3 r, V3 n, V3 t, float p1, float e, float mu)
{
    V3 d = n + t * mu;
    float K = k_dir(C, r, n, d);
    if (!(K > 1e-6f))                              // friction too strong for this lever ("jamming"): normal only
        d = n, K = k_dir(C, r, n, n);
    V3 J = d * (K > 1e-6f ? (1.0f + e) * p1 / K : 0.0f);
    return {C.lin + J * C.invm, C.ang + inv_inertia(C, cross(r, J))};
}
// two cars (n from A to B, vn = closing speed, t along A's slide over B: the friction drags B with it)
inline void knight_cars(const Car &A, V3 rA, const Car &B, V3 rB, V3 n, V3 t, float vn, float e, float mu, Body1 &pa, Body1 &pb)
{
    V3 d = n + t * mu;
    float K = k_dir(A, rA, n, d) + k_dir(B, rB, n, d);
    if (!(K > 1e-6f))
        d = n, K = k_dir(A, rA, n, n) + k_dir(B, rB, n, n);
    V3 J = d * (K > 1e-6f ? (1.0f + e) * vn / K : 0.0f);   // on B; A gets -J
    pb = {B.lin + J * B.invm, B.ang + inv_inertia(B, cross(rB, J))};
    pa = {A.lin - J * A.invm, A.ang - inv_inertia(A, cross(rA, J))};
}

// A hard hit (2 m/s or more into the wall / closing) is checked 0.12 s later by the worker: the yaw-plane energy, speed and
// yaw rate it really left, next to Knight's prediction. Queued on the physics thread (once per hit), read on the worker.
struct Check {
    DWORD t;
    int kind;                                      // 0 wall, 1 car body on body, 2 car tyre on tyre
    int n;                                         // bodies: 1 (wall) or 2
    uint64_t body[2];
    int id[2];
    bool you[2];
    float invm[2], iyaw[2];
    V3 up[2];
    float e0, ep;                                  // yaw-plane energy before / Knight's after (J)
    float r0[2], rp[2], v0[2], vp[2];              // yaw rate (deg/s) and speed (km/h): before / Knight's after
    float alpha, e_used, mu_used, e_k, mu_k, vn;
    uint32_t tag;
    bool knight;                                   // the model that was on
};
std::mutex g_check_mx;
std::vector<Check> g_checks;
std::atomic<uint32_t> g_wall_topups{0}, g_cc_cut{0}, g_rest_records{0};
std::atomic<float> g_cc_cut_max{0}, g_rest_vmax{0};
void queue_check(Check &c, const Car *cars[2], const Body1 *after[2])
{
    c.t = GetTickCount();
    c.e0 = c.ep = 0;
    for (int i = 0; i < c.n; i++) {
        const Car &X = *cars[i];
        c.body[i] = X.body, c.you[i] = X.human, c.id[i] = cfg::car_id(X.veh);
        c.invm[i] = X.invm, c.iyaw[i] = yaw_inv(X), c.up[i] = X.up;
        c.r0[i] = yaw_rate(X.ang, X.up), c.rp[i] = yaw_rate(after[i]->ang, X.up);
        c.v0[i] = len(flat(X.lin)) * 3.6f, c.vp[i] = len(flat(after[i]->lin)) * 3.6f;
        c.e0 += yaw_energy(X.invm, c.iyaw[i], X.lin, c.r0[i] / 57.2958f);
        c.ep += yaw_energy(X.invm, c.iyaw[i], after[i]->lin, c.rp[i] / 57.2958f);
    }
    std::lock_guard<std::mutex> lock(g_check_mx);
    if (g_checks.size() < 64)
        g_checks.push_back(c);
}

// --- walls and energy damage (0.7.0, fixed 0.7.2) -----------------------------------------------------------------------
std::atomic<uint32_t> g_walls{0}, g_wall_absorbed{0}, g_wing_hits{0}, g_wall_skipped{0};
std::atomic<float> g_wall_vmax{0}, g_wall_sep{0}, g_wing_max{0};
std::atomic<uint32_t> g_wall_tag{0};               // type tag of the object of the hardest impact (for the log)

// A car against a wall (one side of the contact is not a car). The game's solver still stops the car (so the game's damage
// works as before); we add what makes a wall feel like a wall instead of a pinball cushion: friction along it, so a car
// scrapes and loses speed and turns, and energy absorption, so after a hit the car leaves the wall at most at
// (bounce x 0.5) of its impact speed.
// 0.7.2, after "a car suddenly stopped": in 0.7.0 non-wall objects counted too (loose car parts, cones, signs: tags 'CAR_',
// 'PLAS', 'POLY', which the game's own handler treats apart) and the rebound absorption could remove up to 46 m/s at once
// when the contact normal of a later record pointed another way than the impact's. Now those tags are skipped, the
// absorption only acts along the impact's own direction (within ~35 degrees), never takes more than 8 m/s or half the
// impact speed, and the friction never changes the car's speed by more than 2 m/s per record.
void wall_contact(uint64_t contact, uint64_t veh, uint32_t other_tag)
{
    Car C;
    if (!cfg::walls() || load_car(veh, C) || (cfg::apply_to() == "you" && !C.human))
        return;
    if (other_tag == 0x5f524143u || other_tag == 0x53414c50u || other_tag == 0x594c4f50u ||   // CAR_ PLAS POLY
        other_tag == 0x4c424d52u) {                                                          // RMBL: kerbs (0.7.3)
        g_wall_skipped++;
        return;
    }
    V3 P, N;
    if (!rd3(contact + 0x70, P) || !rd3(contact + 0x80, N) || len(N) < 0.5f || len(P - C.pos) > 4.0f)
        return;
    N = norm(N);
    if (std::fabs(N.y) > 0.5f)
        return;                                    // ground, plank, kerb tops: not a wall
    V3 n = dot(N, C.com - P) < 0 ? N * -1.0f : N;  // from the wall into the car
    V3 r = P - C.com;
    V3 v = point_velocity(C, r);
    float vn = -dot(v, n);                         // > 0: moving into the wall
    float k = k_along(C, r, n);
    if (!(k > 1e-6f) || !std::isfinite(vn))
        return;
    g_walls++;
    struct WallSlot {
        uint64_t body;
        float vimp;
        V3 n;
        DWORD t;
        float e, mu;                               // 1.6.0: this hit's Knight values (from its hardest record)
        int topups;
        bool checked;
        DWORD seen, since;                         // 1.6.0: contact without a 0.1 s gap since `since` (resting against it)
    };
    static WallSlot slots[32];
    WallSlot &ws = slots[(C.body >> 5) & 31];
    DWORD now = GetTickCount();
    bool kn = cfg::knight();
    if (ws.body != C.body || now - ws.t > 400)
        ws = {C.body, 0.0f, n, now, 0.3f, 0.3f, 0, false, ws.body == C.body ? ws.seen : now, ws.body == C.body ? ws.since : now};
    if (now - ws.seen > 100)
        ws.since = now;
    ws.seen = now;
    if (now - ws.since > 1000 && std::fabs(vn) < 0.5f) {   // 1.6.0 log: a car leaning on a wall should not buzz
        g_rest_records++;
        if (std::fabs(vn) > g_rest_vmax)
            g_rest_vmax = std::fabs(vn);
    }
    float x = exaggerate_factor();
    V3 J{};
    if (vn > 0.05f) {
        V3 vt = v + n * vn;                        // the part of the speed along the wall
        float vtl = len(vt);
        KnightV kv = knight_values(vn, vtl);
        if (vn > ws.vimp) {
            ws.vimp = vn, ws.n = n;
            if (kn)
                ws.e = kv.e, ws.mu = kv.mu;
        }
        ws.t = now;
        if (vn > g_wall_vmax)
            g_wall_vmax = vn, g_wall_tag = other_tag;
        float mu = kn ? ws.mu : std::min(0.5f * friction_scale() * x, 1.5f) * std::max(0.5f, 1.0f - vtl / 80.0f);   // carbon on a barrier
        if (!ws.checked && vn >= 2.0f) {           // 1.6.0: the hit's first hard record = the state before it
            ws.checked = true;
            Check c{};
            c.kind = 0, c.n = 1, c.tag = other_tag, c.knight = kn, c.vn = vn, c.alpha = kv.alpha_deg;
            c.e_used = kn ? kv.e : std::min(restitution_value() * 0.5f * x, 0.6f), c.mu_used = mu, c.e_k = kv.e, c.mu_k = kv.mu;
            Body1 after = knight_wall(C, r, n, vtl > 1e-3f ? vt * (-1.0f / vtl) : V3{}, vn, kv.e, kv.mu);
            const Car *cars[2] = {&C, nullptr};
            const Body1 *aft[2] = {&after, nullptr};
            queue_check(c, cars, aft);
        }
        if (vtl > 1e-3f && mu > 0) {
            V3 t = vt * (1.0f / vtl);
            float kt = k_along(C, r, t);
            if (kt > 1e-6f)
                J = t * -std::min({vtl / kt, mu * vn / k, 2.0f / kt});
        }
    } else if (ws.vimp > 0) {
        // 1.6.0 (Knight): the car leaves at e x its impact speed, e by the hit's angle (0.3 glancing -> 0.05 head-on). Above
        // that (+0.3 m/s slop) the extra is the solver's penetration push leaking into the velocity: taken away. Below it
        // (the game's solver keeps almost no bounce) the rest is added, half per record, at most 4 m/s, from 1 m/s impacts.
        float sep = -vn, allowed = (kn ? ws.e : std::min(restitution_value() * 0.5f * x, 0.6f)) * ws.vimp;
        bool same = dot(n, ws.n) > 0.82f;
        if (sep > allowed + (kn ? 0.3f : 0.05f) && same) {
            float dv = std::min({sep - allowed, 8.0f, 0.5f * ws.vimp});
            J = n * (-dv / k);                     // towards the wall: takes the extra rebound away, never pushes into it
            g_wall_absorbed++;
            if (sep > g_wall_sep)
                g_wall_sep = sep;
            ws.vimp = 0;
        } else if (kn && same && ws.vimp >= 1.0f && ws.topups < 4 && sep < std::min(allowed, 4.0f) - 0.05f) {
            float want = std::min(allowed, 4.0f) - sep, dv = want > 0.3f ? 0.5f * want : want;
            J = n * (dv / k);                      // away from the wall, along the impact's own normal
            ws.topups++;
            g_wall_topups++;
            if (dv == want)
                ws.vimp = 0;
        } else {
            ws.vimp = 0;
        }
    }
    if (finite(J) && len(J) > 0) {
        alignas(16) float j[4] = {J.x, J.y, J.z, 0};
        alignas(16) float pt[4] = {P.x, P.y, P.z, 1};
        g_apply(reinterpret_cast<void *>(C.body), j, pt);
    }
}

// Energy-based wing damage for a car-to-car hit. The game's own wing damage is proportional to the solver impulse
// (research/DAMAGE_RE.md), which grows with the closing speed; real crash damage grows with the energy (speed squared).
// For a hit in front of a car's front axle we add front-wing damage on that side: impulse-equivalent m_eff x vn x (vn / 5 m/s)
// (the same as the game's at 5 m/s, four times it at 10 m/s) x DamageScale x the damage level x the strength option, capped
// at the wing's maximum. Read from / written to the wing component [veh+0x5c8]: +0x28 speed threshold, +0x2c DamageScale,
// +0x38 maximum per side, +0x40 level, +0x48 / +0x4c left / right damage.
void wing_energy_damage(const Car &X, V3 P, float vn, float k)
{
    float boost = cfg::damage_boost();
    uint64_t comp = 0;
    if (boost <= 0 || !mread(X.veh + 0x5c8, comp) || !comp)
        return;
    float thr = 0, scale = 0, maxd = 0, level = 0;
    if (!mread(comp + 0x28, thr) || !mread(comp + 0x2c, scale) || !mread(comp + 0x38, maxd) || !mread(comp + 0x40, level) ||
        !(vn > thr) || !(scale > 0) || !(maxd > 0) || !(level > 0))
        return;
    V3 fwd = norm(X.fwd);
    float front_axle = -1e9f;
    for (uint64_t w : X.wheel) {
        V3 wp;
        if (rd3(w + 0x2f0, wp))
            front_axle = std::max(front_axle, dot(wp - X.com, fwd));
    }
    if (dot(P - X.com, fwd) < front_axle - 0.1f)
        return;                                    // not in front of the front axle: not the front wing
    float d = (vn / k) * (vn / 5.0f) * scale * level * boost;
    uintptr_t at = comp + (dot(P - X.com, X.left) >= 0 ? 0x48 : 0x4c);
    float now = 0;
    if (!std::isfinite(d) || d <= 0 || !mread(at, now))
        return;
    float to = std::min(maxd, now + d);
    if (to > now && mwrite(at, &to, 4)) {
        g_wing_hits++;
        if (to - now > g_wing_max)
            g_wing_max = to - now;
    }
}
#endif

// Cost of our code on the game's physics thread (both hooks: this one and Contact Physics' own on_record), logged every 30 s
// with the summary so a frame-rate cost would show up in numbers.
std::atomic<uint64_t> g_cost_ticks{0}, g_cost_calls{0}, g_cost_max{0};
inline uint64_t qpc()
{
    LARGE_INTEGER t;
    QueryPerformanceCounter(&t);
    return uint64_t(t.QuadPart);
}
struct CostTimer {
    uint64_t t0 = qpc();
    ~CostTimer()
    {
        uint64_t d = qpc() - t0, m = g_cost_max.load();
        g_cost_ticks += d, g_cost_calls++;
        while (d > m && !g_cost_max.compare_exchange_weak(m, d)) {
        }
    }
};

// Called on the game's physics thread from the stub, right before the handler returns.
void on_contact(uint64_t contact)
{
    CostTimer cost_timer;
    uint64_t last = 0;
    if (!contact || !mread(g_last_slot, last) || last != contact)
        return;                                    // not a live record (the handler's early exit for a repeated record)
    g_seen++;
    uint64_t oa = 0, ob = 0, ta = 0, tb = 0;
    if (!mread(contact + 0x38, oa) || !mread(contact + 0x40, ob) || !oa || !ob) {
        g_rej[0]++;
        return;
    }
    uint64_t va = vehicle_of(oa), vb = vehicle_of(ob);
#if KIZI_SIM_HEAVY
    if ((va != 0) != (vb != 0)) {                  // one side is not a car: a wall or barrier (or the ground, filtered inside)
        uint64_t tp = 0;
        uint32_t other_tag = 0;
        if (mread(contact + (va ? 0x50 : 0x48), tp) && tp)
            mread(tp, other_tag);                  // type tag of the object that is not the car
        wall_contact(contact, va ? va : vb, other_tag);
        return;
    }
#endif
    if (!cfg::active())
        return;                                    // embedded and the host's physics mode is Classic: walls only
    if (!va || !vb) {
        g_rej[1]++;
        return;
    }
    if (va == vb) {
        g_rej[2]++;
        return;
    }
    Car A, B;
    if (load_car(va, A)) {
        g_rej[3]++;
        return;
    }
    if (load_car(vb, B)) {
        g_rej[4]++;
        return;
    }
    if (cfg::apply_to() == "you" && !A.human && !B.human) {
        g_rej[5]++;
        return;
    }
    V3 P, N;
    if (!rd3(contact + 0x70, P) || !rd3(contact + 0x80, N) || len(N) < 0.5f || len(P - A.pos) > 8.0f || len(P - B.pos) > 8.0f) {
        g_rej[6]++;
        return;
    }
    // Vehicle flag bit 3 (veh+0x130) is set on your car only (0xfb vs 0x73 on AI cars): the game's own wheel push only pushes
    // flagged cars. Up to 0.0.6 we copied that, so AI cars never took our impulse and AI-AI touches were skipped. Now every car
    // counts; heavy can still go back to the old rule with "push AI cars" off.
#if KIZI_SIM_HEAVY
    bool flag_rule = !cfg::ai_impulse();
#else
    bool flag_rule = false;
#endif
    if (flag_rule && !(A.vflag & 8) && !(B.vflag & 8)) {
        g_rej[7]++;
        return;
    }
    g_carcar++;
    Sample s{};
    mread(contact + 0x48, ta), mread(contact + 0x50, tb);
    if (ta)
        mread(ta, s.tag_a);
    if (tb)
        mread(tb, s.tag_b);
    mread(contact + 0x32, s.flag32);
    mread(contact + 0x64, s.ratio);
    s.human_a = A.human, s.human_b = B.human;
    s.body_a = A.body, s.body_b = B.body;

    V3 cA, cB;
    float dA = 0, dB = 0;
    bool tyre = nearest_wheel(A, P, cA, dA) && nearest_wheel(B, P, cB, dB) && dA < 0.5f && dB < 0.5f && len(cB - cA) > 0.05f;
    s.tyre = tyre;
    if (tyre)
        g_tyre++;
    // Tread or sidewall (0.9.0, iRacing 2021 S3: "sidewall properties different from tread"). The line between the two wheel
    // centres along the cars' axles = wheels side by side = sidewall on sidewall: low grip, no rolling rub, mostly a sideways
    // push. Along the cars' length = a front tyre into a rear tyre = tread on tread: full grip with the tyres' spin (the
    // launch). In between it blends.
    float tread = 1.0f;
    if (tyre) {
        V3 wl = norm(cB - cA);
        float side = 0.5f * (std::fabs(dot(wl, norm(A.left))) + std::fabs(dot(wl, norm(B.left))));
        tread = std::clamp((0.85f - side) / 0.5f, 0.0f, 1.0f);   // side >= 0.85: sidewall, <= 0.35: tread
        (tread >= 0.5f ? g_tread_touches : g_side_touches)++;
    }
    s.tread = tread;
    V3 old_n = norm(N);
    s.ny_old = std::fabs(old_n.y);

    // Normal: tyre on tyre = the line between the two wheel centres (it points up when one wheel rides on the other).
    // Orientation follows the game's own normal so the engine's convention is kept.
    V3 n_game = old_n;
    float strength = normal_strength();
    V3 n_wheels = tyre ? norm(cB - cA) : V3{};
    if (tyre && dot(n_wheels, old_n) < 0)
        n_wheels = n_wheels * -1.0f;
    s.ny_new = s.ny_old;
    if (tyre && strength > 0) {
        V3 m = norm(old_n * (1.0f - strength) + n_wheels * strength);
        if (finite(m) && len(m) > 0.5f) {
            float f[3] = {m.x, m.y, m.z};
            if (mwrite(contact + 0x80, f, 12)) {
                g_rewritten++;
                n_game = m;
                s.ny_new = std::fabs(m.y);
                if (s.ny_new > g_max_ny)
                    g_max_ny = s.ny_new;
            }
        }
    }

#if KIZI_SIM_HEAVY
    {
        // Own rigid-body response along n (A -> B). The normal of a tyre contact is the wheel line; otherwise the game's.
        V3 n = tyre ? n_wheels : n_game;
        if (dot(n, B.pos - A.pos) < 0)
            n = n * -1.0f;
        V3 rA = P - A.com, rB = P - B.com;
        V3 vrel = point_velocity(A, rA) - point_velocity(B, rB);
        V3 vrel_body = vrel;                       // the bodies' own speed, without the rolling-tyre surfaces
        if (tyre && cfg::tyre_spin()) {             // the two tyre surfaces also move (rolling), see tyre_surface_velocity
            V3 sv = (tyre_surface_velocity(A, cA, P) - tyre_surface_velocity(B, cB, P)) * tread;   // sidewalls: no rub
            sv = sv - n * dot(sv, n);              // only the part along the surface matters (friction)
            if (finite(sv)) {
                vrel = vrel + sv;
                g_spin_touches++;
            }
        }
        float vn = dot(vrel, n);                   // > 0: approaching
        // 1.1.0 overhaul, bounce: real values for every touch. Rubber on rubber keeps about a third of the closing speed at a
        // tap and less in a harder hit (0.35 at 2 m/s or less, 0.15 from 10 m/s); carbon bodywork crumples (0.15 -> 0.05).
        // Until 1.0 a tap bounced off at up to 0.8 of its speed (bounce High x1.6 for taps, x the preset's strength): touches
        // felt springy and stiff. The "Crashes" level adds bounce to big hits only (from 4 m/s closing, full from 12 m/s).
        float vpos = std::max(vn, 0.0f), hard = std::clamp((vpos - 2.0f) / 8.0f, 0.0f, 1.0f);
        float x = 1.0f + (cfg::big_bounce() - 1.0f) * std::clamp((vpos - 4.0f) / 8.0f, 0.0f, 1.0f);
        // 1.6.0 (Knight, see knight_values): body on body by the hit's angle (0.3 glancing -> 0.05 head-on) instead of by its
        // speed; the Crashes level still adds bounce to big hits (x). Tyre on tyre keeps the rubber values.
        V3 vtb_k = vrel_body - n * dot(vrel_body, n);
        KnightV kv = knight_values(dot(vrel_body, n), len(vtb_k));
        bool kn = cfg::knight() && !tyre;
        float e = std::min((kn ? kv.e : tyre ? 0.35f - 0.20f * hard : 0.15f - 0.10f * hard) * x, bounce_cap(cfg::big_bounce())),
              vmin = separation_speed();
        // 0.9.5: the 0.9 limits are a setting ("safety limits": all / launch cap only / off; off = the 0.8 contact)
        bool limits_all = cfg::safety_limits() == "all", limit_launch = limits_all || cfg::safety_limits() == "launch";
        if (limits_all && vn < 0.5f)
            e = 0.0f;                              // 0.9.0: no bounce from a lean or a brush (no buzz when cars rest on each other)
        bool keep_engine = cfg::engine_response() != "ignore";
        float k = k_along(A, rA, n) + k_along(B, rB, n);
        s.vn = vn;
        bool step_full = false;
        {
            struct StepSlot {
                uint64_t a, b;
                float x, z;
                int n;
            };
            static StepSlot slots[64];
            StepSlot &st = slots[((A.body >> 4) ^ (B.body >> 6)) & 63];
            if (st.a == A.body && st.b == B.body && st.x == A.pos.x && st.z == A.pos.z)
                step_full = ++st.n > 4;
            else
                st = {A.body, B.body, A.pos.x, A.pos.z, 1};
            if (step_full)
                g_step_capped++;
        }
        // 0.6.3, "Add": the game's own solver does the normal push of a hit. Its impulse is what the damage system reads
        // (research/DAMAGE_RE.md: damage = solver impulse x DamageScale x level), so we no longer stop the cars ourselves
        // before it runs (0.6.0 - 0.6.2 did, the solver saw separating cars and car-to-car hits did almost no damage).
        // We add what the solver does not: the bounce (one step later, once the solver has stopped the closing speed) and
        // the friction / rolling-tyre rub, limited by the load the solver is about to apply. "Ignore" is unchanged: our own
        // full impulse and the solver told to skip the contact.
        struct BounceSlot {
            uint64_t a, b;
            float v;
            DWORD t;
            float up;                              // vertical speed given in this hit so far (lighter car, m/s)
            float vpre, tgt, mu;                   // 1.6.0: hardest closing speed, parting speed wanted (e x it), its friction
            bool cut, checked;
        };
        static BounceSlot bounces[64];
        BounceSlot &bs = bounces[((A.body >> 5) ^ (B.body >> 7)) & 63];
        if (bs.a != A.body || bs.b != B.body || GetTickCount() - bs.t > 250)
            bs = {A.body, B.body, 0.0f, GetTickCount(), 0.0f, 0.0f, 0.0f, kv.mu, false, false};
        if (vn > 0.02f && vn > bs.vpre) {
            bs.vpre = vn, bs.mu = kv.mu;
            bs.tgt = std::max(bs.tgt, (vn < 0.5f && limits_all) ? 0.0f : e * vn);
        }
        if (!bs.checked && vn >= 2.0f && k > 1e-6f) {   // 1.6.0 log: the hit's first hard record = the state before it
            bs.checked = true;
            Check c{};
            c.kind = tyre ? 2 : 1, c.n = 2, c.knight = kn, c.vn = vn, c.alpha = kv.alpha_deg;
            c.e_used = e, c.mu_used = kn ? kv.mu : (tyre ? 0.8f + 0.7f * tread : 0.35f) * friction_scale(), c.e_k = kv.e, c.mu_k = kv.mu;
            float vtl_k = len(vtb_k);
            Body1 pa, pb;
            knight_cars(A, rA, B, rB, n, vtl_k > 1e-3f ? vtb_k * (1.0f / vtl_k) : V3{}, dot(vrel_body, n), kv.e, kv.mu, pa, pb);
            const Car *cars[2] = {&A, &B};
            const Body1 *aft[2] = {&pa, &pb};
            queue_check(c, cars, aft);
        }
        float dv = 0, jn = 0, load = 0;            // our speed change along n, our normal impulse, the load friction may use
        float jcut = 0;                            // 1.6.0: impulse that takes back parting speed beyond the bounce
        if (!step_full && k > 1e-6f && std::isfinite(vn)) {
            if (keep_engine) {
                if (vn > 0.02f) {
                    if (bs.v <= 0) {               // first closing record of this hit: energy-based wing damage, once
                        wing_energy_damage(A, P, vn, k);
                        wing_energy_damage(B, P, vn, k);
                    }
                    load = vn / k;                 // about the impulse the solver applies in this step
                    bs.v = std::max(bs.v, std::min(e * vn, 40.0f)), bs.t = GetTickCount();
                } else if (kn && bs.vpre >= 0.5f && !bs.cut && -vn > bs.tgt + 0.3f && GetTickCount() - bs.t < 150) {
                    // 1.6.0: the pair parts faster than e x its impact speed (+0.3 m/s slop): the solver's penetration push
                    // leaked into the velocity (Catto). Taken back once per hit, at most 4 m/s or half the impact speed.
                    float cut = std::min({-vn - bs.tgt, 4.0f, 0.5f * bs.vpre});
                    jcut = cut / k;
                    bs.cut = true, bs.v = 0;
                    g_cc_cut++;
                    if (cut > g_cc_cut_max)
                        g_cc_cut_max = cut;
                } else if (bs.v > 0) {
                    // vn <= 0: the cars already separate at -vn; top up to the bounce. 0.9.0: spread over several records (half
                    // of what is missing each time, about 3 - 4 physics steps) instead of all at once, like the penalty method's
                    // impact that lasts tens of milliseconds: heavier, easier to catch. If the cars part first, the rest is lost.
                    float want = bs.v + vn;
                    dv = limits_all && want > 0.3f ? 0.5f * want : want;
                    if (dv == want)
                        bs.v = 0;
                    else
                        g_spread++;
                    if (dv > 0.01f)
                        jn = dv / k;
                    else
                        bs.v = 0;
                }
            } else {
                float vn_target = -std::max(vmin, vn > 0 ? e * vn : 0.0f);   // wanted normal speed afterwards
                if (vn > vn_target) {
                    dv = std::min(vn - vn_target, 40.0f);   // never more than 40 m/s per record
                    jn = load = dv / k;
                }
            }
        }
        if (jn > 0 || load > 0) {
            V3 vt = vrel - n * vn;
            // hot racing slicks on rubber 1.8, carbon bodies 0.6 (0.0.8: the textbook 1.0 / 0.3 felt like nothing in tests)
            // 0.9.0: sidewall on sidewall less grip than tread on tread (blended by the touch's direction); 0.9.2: sidewall 1.2
            // (0.8 made side-by-side wheel banging, most of the contact in a battle, feel like the game's own)
            // 1.1.0: tread on tread 1.5 (warm slicks, rolling), sidewall on sidewall 0.8, carbon on carbon 0.35; no multiplier
            // (1.0 multiplied by the preset's strength up to x10: rubbing cars grabbed each other, another source of "stiff").
            float vtl = len(vt), jt = 0, mu = (tyre ? 0.8f + 0.7f * tread : 0.35f) * friction_scale();
            mu *= std::max(0.5f, 1.0f - vtl / 80.0f);   // rubber grips less the faster it slides (0.6.7): half at 40 m/s
            if (kn)
                mu = bs.mu;                        // 1.6.0: Knight, by the hit's angle (0.3 glancing -> 0 head-on)
            V3 t{};
            if (vtl > 1e-3f && mu > 0 && load > 0) {
                t = vt * (1.0f / vtl);
                float kt = k_along(A, rA, t) + k_along(B, rB, t);
                if (kt > 1e-6f) {
                    jt = std::min(vtl / kt, mu * load);
                    // Energy guard (0.9.0): the rub may move the bodies along the surface by no more than they already slide
                    // or close in (x (1 + bounce)), so a touch never throws the cars faster than the hit was. 0.9.2: not for
                    // tread on tread, where the rolling rub IS the real wheel-over-wheel launch (the launch cap below limits it).
                    if (limits_all && (!tyre || tread < 0.5f)) {
                        V3 vtb = vrel_body - n * dot(vrel_body, n);
                        float guard = std::max(len(vtb), std::max(vn, 0.0f) * (1.0f + e)) / kt;
                        if (jt > guard)
                            jt = guard, g_guard_trims++;
                    }
                }
            }
            V3 J = n * jn + t * jt;                // impulse that acts on B; A gets the opposite
            // 1.1.0, wheel over wheel at speed: a front tyre into a rear tyre (tread on tread) above 120 km/h is how real
            // airborne crashes start. The "Crashes" level multiplies the vertical part of that rub (and the cap below).
            if (tyre && tread >= 0.5f && std::max(len(A.lin), len(B.lin)) > 33.0f) {
                J.y *= cfg::launch_boost();
                g_wow++;
            }
            // Launch cap (0.9.0): body on body keeps half of the upward part (cars climb over each other less); a tyre touch may
            // lift the lighter car by at most 3 m/s, so launches still happen but not absurd ones. 0.9.2: the lift given so far
            // fades (x0.85 per record) instead of adding up, so a long rub of tiny pushes no longer blocks all lift.
            {
                float inv = std::max(A.invm, B.invm), upv = std::fabs(J.y) * inv;
                if (!tyre) {
                    if (limits_all)
                        J.y *= 0.5f;
                } else if (limit_launch && upv > 0 && inv > 0) {
                    float room = std::max(0.0f, cfg::launch_cap() - bs.up);
                    if (upv > room) {
                        if (upv > g_lift_asked)
                            g_lift_asked = upv;
                        J.y *= room / upv, g_lift_capped++;
                    }
                    bs.up = bs.up * 0.85f + std::fabs(J.y) * inv;
                }
            }
            if (finite(J) && (jn > 0 || jt > 0)) {
                alignas(16) float ja[4] = {-J.x, -J.y, -J.z, 0}, jb[4] = {J.x, J.y, J.z, 0};
                alignas(16) float pt[4] = {P.x, P.y, P.z, 1};
                bool push_a = !flag_rule || (A.vflag & 8), push_b = !flag_rule || (B.vflag & 8);
                s.dvy_a = push_a ? -J.y * A.invm : 0.0f;
                s.dvy_b = push_b ? J.y * B.invm : 0.0f;
                if (push_a)
                    g_apply(reinterpret_cast<void *>(A.body), ja, pt);
                if (push_b)
                    g_apply(reinterpret_cast<void *>(B.body), jb, pt);
                g_applied++;
                if (s.dvy_a > 0.05f)               // 1.1.1: the host follows a car this throws up (flights)
                    cfg::lifted(A.body, s.dvy_a);
                if (s.dvy_b > 0.05f)
                    cfg::lifted(B.body, s.dvy_b);
                s.delta_v = std::max(dv, vn), s.vt = vtl, s.mu_used = mu;
                float lift = std::fabs(J.y) * std::max(A.invm, B.invm);   // vertical speed change of the lighter side (m/s)
                s.lift = lift;
                if (lift > g_max_lift)
                    g_max_lift = lift;
                if (s.delta_v > g_max_dv)
                    g_max_dv = s.delta_v;
            }
        }
        if (jcut > 0 && std::isfinite(jcut)) {     // 1.6.0: pulls the pair back together along n (B towards A)
            V3 J = n * -jcut;
            alignas(16) float ja[4] = {-J.x, -J.y, -J.z, 0}, jb[4] = {J.x, J.y, J.z, 0};
            alignas(16) float pt[4] = {P.x, P.y, P.z, 1};
            if (!flag_rule || (A.vflag & 8))
                g_apply(reinterpret_cast<void *>(A.body), ja, pt);
            if (!flag_rule || (B.vflag & 8))
                g_apply(reinterpret_cast<void *>(B.body), jb, pt);
        }
        if (!keep_engine && std::isfinite(vn) && k > 1e-6f) {
            uint8_t f = 0;                         // ours only: the engine must not push or pull this contact
            if (mread(contact + 0x32, f)) {
                f |= 1;
                mwrite(contact + 0x32, &f, 1);
                g_ignored++;
            }
        }
    }
#endif
    g_ring[g_ring_next++ & (RING - 1)] = s;
}

std::string tag_text(uint32_t t)
{
    char b[5] = {};
    for (int i = 0; i < 4; i++) {
        char c = char((t >> (8 * i)) & 0xFF);
        b[i] = (c >= 32 && c < 127) ? c : '.';
    }
    return b;
}

// Per-touch log: the records of one car pair are grouped into a touch (over when 0.3 s pass without one). For 1.5 s from its
// start the worker reads both cars' height and vertical speed (body +0x1c4 / +0x224) every 50 ms, so the line shows what
// really happened: how far each car rose, its peak vertical speed, and how much vertical speed we gave it.
struct Watch {
    uint64_t body = 0;
    bool you = false;
    float y0 = 0, rise = 0, vy_peak = 0, given = 0;
    bool ok = false;
};
struct Touch {
    Watch c[2];
    DWORD first = 0, last = 0;
    int steps = 0, tyre_steps = 0;
    float ny_max = 0, vn_max = 0, tread_sum = 0;
};

#if KIZI_SIM_HEAVY
// 1.6.0: the hard hits queued by the physics thread, 0.12 s on (one line per hit, at most 12 + 12 per 30 s; every hit counts
// in the 30 s summary). Energy = Knight's yaw-plane energy of the car(s); "kept" = after / before. Knight's prediction is his
// eq. 15-17 with his angle values, whichever model was on, so the two models can be compared on the same kind of hit.
struct BandStat {
    int n = 0;
    float kept = 0, pkept = 0, yaw = 0;
};
BandStat g_band[2][3];                             // [wall, car][glancing < 30 deg, angled, head-on > 60 deg] (worker only)
int g_gained = 0;
std::string id_text(int id, bool you)
{
    char b[32];
    if (id >= 0)
        snprintf(b, sizeof b, "car %d (%s)", id, you ? "YOU" : "AI");
    else
        snprintf(b, sizeof b, "%s", you ? "YOU" : "AI");
    return b;
}
std::string tag_text(uint32_t t);
void checks_tick(DWORD now, int &wall_left, int &car_left)
{
    std::vector<Check> due;
    {
        std::lock_guard<std::mutex> lock(g_check_mx);
        for (auto it = g_checks.begin(); it != g_checks.end();)
            if (now - it->t >= 120)
                due.push_back(*it), it = g_checks.erase(it);
            else
                ++it;
    }
    for (const Check &c : due) {
        if (cfg::replay())
            continue;                              // a replay moved the cars, not the hit
        float e1 = 0, r1[2] = {}, v1[2] = {};
        bool ok = true;
        for (int i = 0; i < c.n && ok; i++) {
            float l[3], a[3];
            if (!kizi::read(c.body[i] + 0x220, l, 12) || !kizi::read(c.body[i] + 0x210, a, 12)) {
                ok = false;
                break;
            }
            V3 lin{l[0], l[1], l[2]}, ang{a[0], a[1], a[2]};
            if (!finite(lin) || !finite(ang))
                ok = false;
            r1[i] = yaw_rate(ang, c.up[i]), v1[i] = len(flat(lin)) * 3.6f;
            e1 += yaw_energy(c.invm[i], c.iyaw[i], lin, r1[i] / 57.2958f);
        }
        if (!ok || !(c.e0 > 1.0f))
            continue;
        float kept = e1 / c.e0, pkept = c.ep / c.e0;
        int band = c.alpha < 30.0f ? 0 : c.alpha < 60.0f ? 1 : 2, w = c.kind == 0 ? 0 : 1;
        BandStat &bs = g_band[w][band];
        bs.n++, bs.kept += kept, bs.pkept += pkept;
        for (int i = 0; i < c.n; i++)
            bs.yaw = std::max(bs.yaw, std::fabs(r1[i] - c.r0[i]));
        if (kept > 1.02f)
            g_gained++;
        const char *bname = band == 0 ? "glancing" : band == 1 ? "angled" : "head-on";
        if (c.kind == 0 && wall_left > 0) {
            wall_left--;
            swofty::log(SIM_TAG " knight check, wall hit: %s at %.0f km/h, %.1f m/s into the wall (object %s) at %.0f deg (%s) | "
                        "used e %.2f mu %.2f (%s) | after 0.12 s: %.0f km/h, yaw %+.0f -> %+.0f deg/s, energy kept %.0f %% | Knight "
                        "eq.17 (e %.2f mu %.2f): %.0f km/h, yaw %+.0f deg/s, energy kept %.0f %%",
                        id_text(c.id[0], c.you[0]).c_str(), c.v0[0], c.vn, tag_text(c.tag).c_str(), c.alpha, bname, c.e_used,
                        c.mu_used, c.knight ? "angle model" : "1.5 model", v1[0], c.r0[0], r1[0], 100.0f * kept, c.e_k, c.mu_k,
                        c.vp[0], c.rp[0], 100.0f * pkept);
        } else if (c.kind != 0 && car_left > 0) {
            car_left--;
            swofty::log(SIM_TAG " knight check, car hit (%s): %s %.0f km/h and %s %.0f km/h, %.1f m/s closing at %.0f deg (%s) | "
                        "used e %.2f mu %.2f (%s) | after 0.12 s: %.0f / %.0f km/h, yaw %+.0f -> %+.0f / %+.0f -> %+.0f deg/s, energy "
                        "kept %.0f %% | Knight (e %.2f mu %.2f): %.0f / %.0f km/h, yaw %+.0f / %+.0f deg/s, energy kept %.0f %%",
                        c.kind == 2 ? "tyre on tyre" : "body", id_text(c.id[0], c.you[0]).c_str(), c.v0[0],
                        id_text(c.id[1], c.you[1]).c_str(), c.v0[1], c.vn, c.alpha, bname, c.e_used, c.mu_used,
                        c.kind == 2 ? "tyre values" : c.knight ? "angle model" : "1.5 model", v1[0], v1[1], c.r0[0], r1[0], c.r0[1],
                        r1[1], 100.0f * kept, c.e_k, c.mu_k, c.vp[0], c.vp[1], c.rp[0], c.rp[1], 100.0f * pkept);
        }
    }
}
void checks_summary()
{
    auto part = [](const BandStat &b) {
        char t[96];
        if (b.n)
            snprintf(t, sizeof t, "%d (energy kept %.0f %%, Knight %.0f %%, yaw change up to %.0f deg/s)", b.n, 100.0f * b.kept / b.n,
                     100.0f * b.pkept / b.n, b.yaw);
        else
            snprintf(t, sizeof t, "0");
        return std::string(t);
    };
    bool any = g_gained || g_wall_topups.load() || g_cc_cut.load() || g_rest_records.load();
    for (auto &w : g_band)
        for (auto &b : w)
            any = any || b.n;
    if (any)
        swofty::log(SIM_TAG " knight check, last 30 s (%s model): walls glancing %s, angled %s, head-on %s | car hits glancing %s, "
                    "angled %s, head-on %s | %d hit(s) GAINED energy (over 102 %% after 0.12 s) | %u wall bounce top-up(s), %u car "
                    "parting speed(s) cut (largest %.1f m/s) | resting on a wall: %u record(s), largest normal speed %.2f m/s",
                    cfg::knight() ? "angle" : "1.5", part(g_band[0][0]).c_str(), part(g_band[0][1]).c_str(),
                    part(g_band[0][2]).c_str(), part(g_band[1][0]).c_str(), part(g_band[1][1]).c_str(), part(g_band[1][2]).c_str(),
                    g_gained, g_wall_topups.exchange(0), g_cc_cut.exchange(0), double(g_cc_cut_max.exchange(0)),
                    g_rest_records.exchange(0), double(g_rest_vmax.exchange(0)));
    for (auto &w : g_band)
        for (auto &b : w)
            b = BandStat{};
    g_gained = 0;
}
#endif

void worker()
{
    uint32_t read_at = g_ring_next;
#if KIZI_SIM_HEAVY
    int check_wall_left = 12, check_car_left = 12;
#endif
    int body_left = 10, touch_left = 25;           // lines per 30 s
    std::map<std::pair<uint64_t, uint64_t>, Touch> touches;
    for (int tick = 0;; tick++) {
        Sleep(50);
        DWORD now = GetTickCount();
        if (cfg::contact_log()) {
            uint32_t end = g_ring_next;
            if (end - read_at > RING)
                read_at = end - RING;
            for (; read_at != end; read_at++) {
                const Sample s = g_ring[read_at & (RING - 1)];
                if (!s.body_a || !s.body_b)
                    continue;
                bool swap = s.body_a > s.body_b;
                auto key = swap ? std::make_pair(s.body_b, s.body_a) : std::make_pair(s.body_a, s.body_b);
                auto it = touches.find(key);
                if (it == touches.end()) {
                    Touch t;
                    t.first = now;
                    uint64_t bodies[2] = {key.first, key.second};
                    bool you[2] = {swap ? s.human_b : s.human_a, swap ? s.human_a : s.human_b};
                    for (int i = 0; i < 2; i++) {
                        t.c[i].body = bodies[i], t.c[i].you = you[i];
                        t.c[i].ok = kizi::read(bodies[i] + 0x1c4, t.c[i].y0);
                    }
                    it = touches.emplace(key, t).first;
                }
                Touch &t = it->second;
                t.last = now, t.steps++;
                if (s.tyre)
                    t.tyre_steps++, t.tread_sum += s.tread;
                t.ny_max = std::max(t.ny_max, s.ny_new), t.vn_max = std::max(t.vn_max, s.vn);
                t.c[swap ? 1 : 0].given += s.dvy_a, t.c[swap ? 0 : 1].given += s.dvy_b;
                if (body_left > 0 && !s.tyre && s.delta_v > 0) {
                    body_left--;
                    swofty::log(SIM_TAG " body %s/%s %s%s | flag32 %u ratio %.2f | normal.y %.2f | vn %.1f dv %.1f vt %.1f mu %.2f",
                                tag_text(s.tag_a).c_str(), tag_text(s.tag_b).c_str(), s.human_a ? "YOU" : "AI",
                                s.human_b ? "+YOU" : "+AI", s.flag32, s.ratio, s.ny_new, s.vn, s.delta_v, s.vt, s.mu_used);
                }
            }
            for (auto it = touches.begin(); it != touches.end();) {
                Touch &t = it->second;
                if (now - t.first <= 1500)
                    for (auto &w : t.c) {
                        float v[3], u[3];          // speed along the car's own up axis: a hill does not count, a lift does
                        if (w.ok && kizi::read(w.body + 0x220, v, 12) && kizi::read(w.body + 0x1a0, u, 12)) {
                            float ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
                            float up = ul > 0.5f ? (v[0] * u[0] + v[1] * u[1] + v[2] * u[2]) / ul : 0.0f;
                            w.vy_peak = std::max(w.vy_peak, up);
                            w.rise += std::max(0.0f, up) * 0.05f;
                        }
                    }
                if (now - t.first < 1500 || now - t.last < 300) {
                    ++it;
                    continue;
                }
                bool lifted = t.c[0].rise > 0.05f || t.c[1].rise > 0.05f;
                if (touch_left > 0 && (t.tyre_steps > 0 || lifted)) {
                    touch_left--;
                    auto car = [](const Watch &w) {
                        char b[160];
                        snprintf(b, sizeof b, "%s lifted %.2f m off its floor, peak up %.2f m/s, we gave %.2f m/s", w.you ? "YOU" : "AI", w.rise,
                                 w.vy_peak, w.given);
                        return std::string(b);
                    };
                    swofty::log(SIM_TAG " touch %s: %d record(s), %d tyre-on-tyre (tread %.0f %%), max closing %.1f m/s, steepest normal.y %.2f | %s | %s",
                                t.tyre_steps ? "TYRE" : "body", t.steps, t.tyre_steps,
                                t.tyre_steps ? 100.0 * t.tread_sum / t.tyre_steps : 0.0, t.vn_max, t.ny_max,
                                car(t.c[0]).c_str(), car(t.c[1]).c_str());
                }
                it = touches.erase(it);
            }
        } else {
            read_at = g_ring_next;
            touches.clear();
        }
#if KIZI_SIM_HEAVY
        checks_tick(now, check_wall_left, check_car_left);
#endif
        if (tick % 600 == 599) {
            body_left = 10, touch_left = 25;
#if KIZI_SIM_HEAVY
            check_wall_left = 12, check_car_left = 12;
            checks_summary();
#endif
            if (g_seen)
                swofty::log(SIM_TAG " rejected: no object %u, no vehicle %u, same %u, car A %u, car B %u, apply-to %u, geometry %u, "
                            "not flagged %u | last car values: inverse mass %g, body flags 0x%x, vehicle flag 0x%x",
                            g_rej[0].exchange(0), g_rej[1].exchange(0), g_rej[2].exchange(0), g_rej[3].exchange(0),
                            g_rej[4].exchange(0), g_rej[5].exchange(0), g_rej[6].exchange(0), g_rej[7].exchange(0),
                            double(g_dbg_invm.load()), g_dbg_flags.load(), g_dbg_vflag.load());
            if (g_seen)
                swofty::log(SIM_TAG " last 30 s: %u record(s), %u car-car, %u tyre-on-tyre, %u normal(s) rewritten, %u impulse(s) "
                            "applied, %u ignored, largest dv %.1f m/s, steepest normal.y %.2f, tyre touches with spin %u, largest vertical dv %.2f m/s, "
                            "capped (same step / paused) %u",
                            g_seen.exchange(0), g_carcar.exchange(0), g_tyre.exchange(0), g_rewritten.exchange(0),
                            g_applied.exchange(0), g_ignored.exchange(0), g_max_dv.exchange(0), g_max_ny.exchange(0),
                            g_spin_touches.exchange(0), double(g_max_lift.exchange(0)), g_step_capped.exchange(0));
#if KIZI_SIM_HEAVY
            if (g_tread_touches.load() || g_side_touches.load() || g_spread.load() || g_lift_capped.load() || g_guard_trims.load())
                swofty::log(SIM_TAG " tyres, last 30 s: %u tread / %u sidewall touch(es), %u wheel-over-wheel record(s) at speed "
                            "(lift x%.1f), %u bounce top-up(s) spread, %u lift(s) capped at %.0f m/s (largest asked %.1f m/s), %u rub "
                            "push(es) trimmed by the energy guard",
                            g_tread_touches.exchange(0), g_side_touches.exchange(0), g_wow.exchange(0), double(cfg::launch_boost()),
                            g_spread.exchange(0), g_lift_capped.exchange(0), double(cfg::launch_cap()), double(g_lift_asked.exchange(0)),
                            g_guard_trims.exchange(0));
            if (g_walls.load() || g_wing_hits.load())
                swofty::log(SIM_TAG " walls, last 30 s: %u record(s), hardest impact %.1f m/s (object %s), %u rebound(s) absorbed "
                            "(fastest %.1f m/s), %u loose part / cone / sign / kerb contact(s) skipped | energy wing damage: %u hit(s), largest %.3f",
                            g_walls.exchange(0), double(g_wall_vmax.exchange(0)), tag_text(g_wall_tag.exchange(0)).c_str(),
                            g_wall_absorbed.exchange(0), double(g_wall_sep.exchange(0)), g_wall_skipped.exchange(0),
                            g_wing_hits.exchange(0), double(g_wing_max.exchange(0)));
#endif
            if (g_cost_calls.load()) {
                LARGE_INTEGER f;
                QueryPerformanceFrequency(&f);
                double ms = double(g_cost_ticks.exchange(0)) * 1000.0 / double(f.QuadPart);
                swofty::log(SIM_TAG " cost on the physics thread, last 30 s: %.2f ms per second (%.3f %% of a core), %llu calls, "
                            "longest %.0f us", ms / 30.0, ms / 300.0, (unsigned long long)g_cost_calls.exchange(0),
                            double(g_cost_max.exchange(0)) * 1e6 / double(f.QuadPart));
            }
        }
    }
}

// --- install -------------------------------------------------------------------------------------------------------------
bool install()
{
    uintptr_t hit = kizi::scan_code("48 39 0D ?? ?? ?? ?? 0F 84 ?? ?? ?? ?? 48 89 CE 48 89 0D ?? ?? ?? ?? 48 8B 41 48 48 8B 49 50 31 D2",
                                    "contact-sim: contact handler start");
    if (!hit)
        return false;
    int32_t d1 = 0, rel = 0;
    if (!kizi::read(hit + 3, d1) || !kizi::read(hit + 9, rel))
        return false;
    g_last_slot = hit + 7 + d1;
    uintptr_t epi = hit + 13 + rel;                // the handler's common exit (its first early-out jumps there too)
    // vmovaps xmm6,[rsp+40h] / xmm7,[rsp+50h] / xmm8,[rsp+60h]: 18 bytes, rsp-relative, so they can run anywhere (1.3.4: the
    // site takes a 14-byte absolute jump, and the stub can be anywhere in memory; until then 6 bytes and a stub within 2 GB)
    const uint8_t want[18] = {0xC5, 0xF8, 0x28, 0x74, 0x24, 0x40, 0xC5, 0xF8, 0x28, 0x7C, 0x24, 0x50,
                              0xC5, 0x78, 0x28, 0x44, 0x24, 0x60};
    uint8_t orig[18] = {};
#if KIZI_SIM_LAUNCHER_SITE
    (void)want, (void)orig, (void)epi;                        // the launcher's site hook already sits at epi (site_Car_ContactModify_Exit)
#else
    if (!kizi::read(epi, orig, 18) || memcmp(orig, want, 18) != 0) {
        swofty::log(SIM_TAG " the handler's exit does not look as expected - not installed");
        return false;
    }
#endif
#if KIZI_SIM_HEAVY
    g_apply = reinterpret_cast<ApplyImpulseFn>(swofty::api->resolve("Ne_PhysBody_ApplyImpulse"));   // the launcher's binding
    if (!g_apply)
        g_apply = reinterpret_cast<ApplyImpulseFn>(
        kizi::scan_code("56 48 83 EC 70 C5 78 29 54 24 60 C5 78 29 4C 24 50 C5 78 29 44 24 40 C5 F8 29 7C 24 30 C5 F8 29 74 "
                        "24 20 48 89 CE 8B 81 6C 04 00 00",
                        "contact-sim: apply impulse"));
    if (!g_apply) {
        swofty::log(SIM_TAG " the game's apply-impulse function was not found - not installed");
        return false;
    }
#endif
#if KIZI_SIM_LAUNCHER_SITE
    return true;                                   // found the last-contact slot; the launcher runs on_contact at the exit
#else
    auto *m = static_cast<uint8_t *>(VirtualAlloc(nullptr, 4096, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE));
    if (!m)
        return false;
    uint8_t *p = m;
    auto put32 = [&](int32_t v) { memcpy(p, &v, 4), p += 4; };
    auto put64 = [&](uint64_t v) { memcpy(p, &v, 8), p += 8; };
    for (uint8_t b : {0x55, 0x48, 0x89, 0xE5, 0x48, 0x83, 0xE4, 0xF0, 0x48, 0x81, 0xEC, 0x00, 0x01, 0x00, 0x00})
        *p++ = b;                                  // push rbp; mov rbp,rsp; and rsp,-16; sub rsp,100h
    const uint8_t save[6][5] = {{0x48, 0x89, 0x44, 0x24, 0x20}, {0x48, 0x89, 0x54, 0x24, 0x28}, {0x4C, 0x89, 0x44, 0x24, 0x30},
                                {0x4C, 0x89, 0x4C, 0x24, 0x38}, {0x4C, 0x89, 0x54, 0x24, 0x40}, {0x4C, 0x89, 0x5C, 0x24, 0x48}};
    for (auto &i : save)
        for (uint8_t b : i)
            *p++ = b;                              // rax, rdx, r8, r9, r10, r11 -> [rsp+20h..48h]
    for (int i = 0; i < 6; i++) {                  // xmm0-5 -> [rsp+50h+16i]
        *p++ = 0xC5, *p++ = 0xF8, *p++ = 0x29, *p++ = uint8_t(0x84 | (i << 3)), *p++ = 0x24;
        put32(0x50 + 16 * i);
    }
    for (uint8_t b : {0x48, 0x89, 0xF1})
        *p++ = b;                                  // mov rcx,rsi (the contact record)
    *p++ = 0x48, *p++ = 0xB8, put64(reinterpret_cast<uint64_t>(&on_contact));   // mov rax,on_contact
    *p++ = 0xFF, *p++ = 0xD0;                      // call rax
    for (int i = 0; i < 6; i++) {
        *p++ = 0xC5, *p++ = 0xF8, *p++ = 0x28, *p++ = uint8_t(0x84 | (i << 3)), *p++ = 0x24;
        put32(0x50 + 16 * i);
    }
    const uint8_t load[6][5] = {{0x48, 0x8B, 0x44, 0x24, 0x20}, {0x48, 0x8B, 0x54, 0x24, 0x28}, {0x4C, 0x8B, 0x44, 0x24, 0x30},
                                {0x4C, 0x8B, 0x4C, 0x24, 0x38}, {0x4C, 0x8B, 0x54, 0x24, 0x40}, {0x4C, 0x8B, 0x5C, 0x24, 0x48}};
    for (auto &i : load)
        for (uint8_t b : i)
            *p++ = b;
    *p++ = 0x48, *p++ = 0x89, *p++ = 0xEC, *p++ = 0x5D;   // mov rsp,rbp; pop rbp
    memcpy(p, orig, 18), p += 18;                  // the three instructions we replaced
    *p++ = 0xFF, *p++ = 0x25, put32(0);            // jmp [rip+0] -> epi+18
    put64(epi + 18);
    FlushInstructionCache(GetCurrentProcess(), m, 4096);
    uint8_t jump[18] = {0xFF, 0x25, 0, 0, 0, 0};   // jmp [rip+0] -> stub; 4 nops
    uint64_t to = reinterpret_cast<uint64_t>(m);
    memcpy(jump + 6, &to, 8);
    memset(jump + 14, 0x90, 4);
    return kizi::patch_code(epi, jump, 18);
#endif
}

#if KIZI_SIM_LAUNCHER_SITE
// The handler's common exit through the launcher (Swofty binding from PR #1637). rsi is the contact record on every path but the
// first early out (same contact as the last call), where on_contact sees the caller's rsi, which never equals the last-contact
// slot, and returns.
SWOFTY_SITE_ID("site_Car_ContactModify_Exit", exit_site)
{
    on_contact(c.rsi);
}
#endif

}  // namespace sim

namespace sim {
// Install the hook and start the log worker. Standalone test addons call this from their own load; Contact Physics calls it
// from its load when embedded.
inline bool start()
{
    bool ok = install();
    swofty::log(SIM_TAG " contact hook %s | normal %.*s, apply to %.*s, log %s", ok ? "installed" : "NOT installed",
                (int)cfg::normal_mode().size(), cfg::normal_mode().data(), (int)cfg::apply_to().size(), cfg::apply_to().data(),
                cfg::contact_log() ? "on" : "off");
#if KIZI_SIM_HEAVY
    swofty::log(SIM_TAG " strength (exaggerate): %.*s", (int)cfg::exaggerate().size(), cfg::exaggerate().data());
    swofty::log(SIM_TAG " own response: restitution %.*s, friction %.*s, separation %.*s, engine response %.*s",
                (int)cfg::restitution().size(), cfg::restitution().data(), (int)cfg::friction().size(), cfg::friction().data(),
                (int)cfg::separation().size(), cfg::separation().data(), (int)cfg::engine_response().size(),
                cfg::engine_response().data());
#endif
    if (ok)
        std::thread(worker).detach();
    return ok;
}
}  // namespace sim

#ifndef KIZI_SIM_EMBED
SWOFTY_ON_LOAD
{
    sim::start();
}

SWOFTY_ADDON()
#endif
