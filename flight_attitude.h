#pragma once

// The vehicle's attitude, between Hamster's integrator quaternion and what
// the PFD's orientation ball shows: tilt, lean direction and roll. No Qt.
// Kept with the fake recording, which writes attitudes through it; the
// decoding module reads them back through the same file, so the two can
// never disagree on the convention.
//
// The convention, ASSUMED until checked against Integrator.cpp: the
// quaternion (w, xi, yj, zk) rotates a body vector into ECEF,
//   v_ecef = q v_body q*,
// and the nose is body +x (KX_NOSE_AXIS in flight_telemetry.h agrees).
// The fake recording writes it this way, so the two always agree; a real
// flight's ball is only right once the firmware is confirmed to as well.
//
// What the PFD takes (pfd_types.h):
//   tilt      deg, 0..180: the nose's angle from straight up at the pad
//   lean_dir  deg, 0..<360: compass bearing the nose leans towards
//   roll      deg, 0..<360: body +y's angle about the nose from the
//             reference, clockwise seen from above the nose; the
//             reference is north, laid flat across the nose (east when the
//             nose points north or south along the ground)

#include <algorithm>
#include <cmath>

#include "flight_geodesy.h"   // fake_simulation_decoding/

namespace flight_decoding{

    struct Quat{
        double w = 1, x = 0, y = 0, z = 0;
    };

    inline Vec3 cross(Vec3 a, Vec3 b){
        return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
    }

    inline Vec3 normalised(Vec3 v){
        const double n = norm(v);
        return n > 0 ? v * (1 / n) : v;
    }

    inline double wrap360(double degrees){
        const double wrapped = std::fmod(degrees, 360.0);
        return wrapped < 0 ? wrapped + 360.0 : wrapped;
    }

    // q v q*, for a unit quaternion.
    inline Vec3 rotate(const Quat& q, Vec3 v){
        const Vec3 u{ q.x, q.y, q.z };
        const Vec3 t = cross(u, v) * 2;
        return v + t * q.w + cross(u, t);
    }

    // The quaternion whose rotation takes body x, y, z to these ECEF axes,
    // which must be orthonormal and right-handed.
    inline Quat fromAxes(Vec3 bx, Vec3 by, Vec3 bz){
        // Rotation matrix columns bx, by, bz; Shepperd's method.
        const double m00 = bx.x, m01 = by.x, m02 = bz.x;
        const double m10 = bx.y, m11 = by.y, m12 = bz.y;
        const double m20 = bx.z, m21 = by.z, m22 = bz.z;
        const double trace = m00 + m11 + m22;
        Quat q;
        if (trace > 0){
            const double s = std::sqrt(trace + 1) * 2;
            q = { s / 4, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s };
        }
        else if (m00 > m11 && m00 > m22){
            const double s = std::sqrt(1 + m00 - m11 - m22) * 2;
            q = { (m21 - m12) / s, s / 4, (m01 + m10) / s, (m02 + m20) / s };
        }
        else if (m11 > m22){
            const double s = std::sqrt(1 + m11 - m00 - m22) * 2;
            q = { (m02 - m20) / s, (m01 + m10) / s, s / 4, (m12 + m21) / s };
        }
        else {
            const double s = std::sqrt(1 + m22 - m00 - m11) * 2;
            q = { (m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, s / 4 };
        }
        return q;
    }


    // The pad's local east and north, beside upAt().
    inline Vec3 eastAt(const Geodetic& g){
        const double lon = g.longitude_deg * DEG;
        return { -std::sin(lon), std::cos(lon), 0 };
    }
    inline Vec3 northAt(const Geodetic& g){
        const double lat = g.latitude_deg * DEG;
        const double lon = g.longitude_deg * DEG;
        return { -std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat) };
    }

    // North laid flat across the nose, or east when north runs along it.
    inline Vec3 rollReference(Vec3 nose, const Geodetic& pad){
        Vec3 reference = northAt(pad);
        Vec3 across = reference - nose * dot(reference, nose);
        if (norm(across) < 1e-6){
            reference = eastAt(pad);
            across = reference - nose * dot(reference, nose);
        }
        return normalised(across);
    }


    struct Attitude{
        double tilt_deg = 0;
        double lean_dir_deg = 0;
        double roll_deg = 0;
    };

    // The quaternion for an attitude at the pad.
    inline Quat quaternionOf(const Attitude& a, const Geodetic& pad){
        const Vec3 up = upAt(pad);
        const double tilt = a.tilt_deg * DEG;
        const double lean = a.lean_dir_deg * DEG;
        const Vec3 level = eastAt(pad) * std::sin(lean) + northAt(pad) * std::cos(lean);
        const Vec3 nose = normalised(up * std::cos(tilt) + level * std::sin(tilt));
        // Clockwise seen from above the nose is a negative turn about it.
        const Vec3 reference = rollReference(nose, pad);
        const double turn = -a.roll_deg * DEG;
        const Vec3 body_y = reference * std::cos(turn) + cross(nose, reference) * std::sin(turn);
        return fromAxes(nose, body_y, cross(nose, body_y));
    }

    // The attitude a quaternion stands for at the pad.
    inline Attitude attitudeOf(const Quat& q, const Geodetic& pad){
        const Vec3 up = upAt(pad);
        const Vec3 nose = normalised(rotate(q, { 1, 0, 0 }));
        const Vec3 body_y = rotate(q, { 0, 1, 0 });

        Attitude a;
        a.tilt_deg = std::acos(std::clamp(dot(nose, up), -1.0, 1.0)) / DEG;
        const double east = dot(nose, eastAt(pad));
        const double north = dot(nose, northAt(pad));
        a.lean_dir_deg = std::hypot(east, north) > 1e-9 ? wrap360(std::atan2(east, north) / DEG) : 0;
        const Vec3 reference = rollReference(nose, pad);
        const double turn = std::atan2(dot(nose, cross(reference, body_y)), dot(reference, body_y));
        a.roll_deg = wrap360(-turn / DEG);
        return a;
    }
}
