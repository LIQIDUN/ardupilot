#pragma once
#include <AP_Math/AP_Math.h>

namespace TiltGuided {
// All directions are world NED. Body axes use native FRD.
struct Geometry {
    Quaternion body_target;
    Vector3f executable_head;
    float head_error_deg = -1; // undefined head has no angular error
    uint8_t flags = 0; // 1 head invalid, 2 head parallel to thrust axis
};

inline bool unit(Vector3f &v)
{
    if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
        return false;
    }
    const float scale = MAX(fabsf(v.x), MAX(fabsf(v.y), fabsf(v.z)));
    if (!std::isfinite(scale) || scale < 1.0e-12f) {
        return false;
    }
    v /= scale;
    v /= v.length();
    return true;
}

inline bool coordinate(const Vector3f &head, const Vector3f &thrust,
                       const Vector3f &previous_x, Geometry &out)
{
    out = {};
    Vector3f z = -thrust;
    if (!unit(z)) {
        return false;
    }
    Vector3f h = head;
    Vector3f previous = previous_x;
    const bool valid_previous = unit(previous);
    const bool valid_head = unit(h);
    if (!valid_head) {
        out.flags |= 1;
        h = valid_previous ? previous : Vector3f{1, 0, 0};
    }
    const float dot = constrain_float(h*z, -1.0f, 1.0f);
    Vector3f x = h-z*dot;
    // Close to parallel there is no uniquely defined heading. Project the
    // previous native target first; only then select a stable orthogonal axis.
    if (x.length_squared() < 1.0e-8f || !unit(x)) {
        out.flags |= 2;
        x = previous-z*(previous*z);
        if (!valid_previous || !unit(x)) {
            const Vector3f basis = fabsf(z.x) < 0.8f ? Vector3f{1,0,0} : Vector3f{0,1,0};
            x = basis-z*(basis*z);
            if (!unit(x)) {
                return false;
            }
        }
    }
    Vector3f y = z % x;
    if (!unit(y)) {
        return false;
    }
    x = y % z;
    const Matrix3f rotation{x.x,y.x,z.x, x.y,y.y,z.y, x.z,y.z,z.z};
    out.body_target.from_rotation_matrix(rotation);
    out.body_target.normalize();
    out.executable_head = x;
    if (valid_head) {
        // atan2 avoids the artificial ~0.02deg acos error at near-unit dot.
        out.head_error_deg = degrees(atan2f((h % out.executable_head).length(), h*out.executable_head));
    }
    return true;
}
}
