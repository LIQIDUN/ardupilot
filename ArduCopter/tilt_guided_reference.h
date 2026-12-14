#pragma once

#include <AP_Math/AP_Math.h>

namespace TiltGuided {
enum class Phase : uint8_t { WAITING, TRACKING, PAUSED, EXPIRED };
// Wire quantities remain NED SI. Higher derivatives are cached, not fed to a
// second controller. The sender clock is used only to reject reordering.
struct Reference {
    uint64_t time_usec = 0;
    Vector3f pos, vel, acc, jerk, snap, head, head_rate, head_acc;

    template <typename Packet>
    static Reference decode(const Packet &p)
    {
        Reference r;
        r.time_usec = p.time_usec;
        const auto vector = [](const float v[3]) { return Vector3f{v[0], v[1], v[2]}; };
        r.pos = vector(p.pos); r.vel = vector(p.vel); r.acc = vector(p.acc);
        r.jerk = vector(p.jerk); r.snap = vector(p.snap);
        r.head = vector(p.head); r.head_rate = vector(p.head_rate); r.head_acc = vector(p.head_acc);
        return r;
    }

    bool finite() const
    {
        for (const Vector3f *v : {&pos, &vel, &acc, &jerk, &snap, &head, &head_rate, &head_acc}) {
            if (!std::isfinite(v->x) || !std::isfinite(v->y) || !std::isfinite(v->z)) {
                return false;
            }
        }
        return true;
    }

    // The ROS publisher already sends NED. Native position control uses NEU cm.
    // Refuse arithmetic overflow without imposing another trajectory envelope.
    bool neu_cm(Vector3f &p, Vector3f &v, Vector3f &a) const
    {
        const auto convert = [](const Vector3f &n) { return Vector3f{n.x*100.0f, n.y*100.0f, -n.z*100.0f}; };
        p = convert(pos); v = convert(vel); a = convert(acc);
        return !p.is_nan() && !p.is_inf() && !v.is_nan() && !v.is_inf() && !a.is_nan() && !a.is_inf();
    }
};

class Stream {
public:
    void reset() { _valid = false; _ordered = false; _last_stamp = 0; _received_ms = 0; }
    void invalidate() { _valid = false; } // resume requires a NEW packet; keep session ordering
    bool accept(const Reference &r, uint32_t now_ms)
    {
        if (!r.finite() || (_ordered && r.time_usec <= _last_stamp)) {
            return false;
        }
        _reference = r;
        _last_stamp = r.time_usec;
        _received_ms = now_ms;
        _ordered = _valid = true;
        return true;
    }
    bool valid() const { return _valid; }
    Phase phase(uint32_t now_ms, uint32_t timeout_ms, bool paused) const
    {
        if (paused) {
            return Phase::PAUSED;
        }
        return !_valid ? Phase::WAITING : fresh(now_ms, timeout_ms) ? Phase::TRACKING : Phase::EXPIRED;
    }
    bool fresh(uint32_t now_ms, uint32_t timeout_ms) const { return _valid && uint32_t(now_ms - _received_ms) <= timeout_ms; }
    uint32_t age_ms(uint32_t now_ms) const { return uint32_t(now_ms - _received_ms); }
    const Reference &reference() const { return _reference; }
private:
    Reference _reference{};
    uint64_t _last_stamp = 0;
    uint32_t _received_ms = 0;
    bool _valid = false;
    bool _ordered = false;
};
}
