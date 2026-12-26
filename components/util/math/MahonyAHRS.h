#pragma once

// The device's extended Mahony tilt filter, shared with flight replay. Body and nav axes are NED;
// accel is specific force [g], gyro is body rate [rad/s], tas [m/s], dt [s].
#include "math/Quaternion.h"
#include "math/vector_3d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace MahonyAHRS {

struct Config {
    second_t tiltTau = 12.f;         // low-dynamics tilt correction time constant (sec)
    second_t dynamicTau = 60.f;      // weak correction during suspected acceleration
    gee_t    accelNormGate = 0.12f;  // deviation from 1g considered dynamic
    rad_t    innovationGate = 0.18f; // ~10deg accel/gyro disagreement
    second_t maxDt = 0.3f;
    // in a steady turn the pitch reference from the accelerometer's x axis, else a pitch rate bias integrates freely
    // while circling (RESULTS-2026-12-26-ahrs-pitch.md)
    bool     turnPitchFromAccel = true;
    // the airspeed change out of the accelerometer's x axis: f_x = sin(pitch) + dTAS/dt / g
    bool     tasDotComp = true;
    second_t tasDotTau = 0.5f;
    // the in flight x and y gyro bias, the integral term of a PI filter settling in softBiasTau, 0: off. Straight
    // flight only: in a banked turn the x axis reads sin(pitch) + sin(aoa) sin(bank) tan(bank). z is the wind filter's.
    second_t softBiasTau = 600.f;
    rps_t    softBiasMax = Units::deg_to_rad(1.f);
};

// what the filter carries from step to step besides the attitude
struct State {
    vector_f softBias{0.f, 0.f, 0.f}; // body rates, subtracted from the gyro
    float    tasPrev = 0.f;
    float    tasDot = 0.f;            // m/s², low passed
};

inline float pitchRad(const Quaternion& q) {
    return std::asin(std::clamp(2.f * (q._w * q._y - q._z * q._x), -1.f, 1.f));
}

inline bool update(Quaternion& q, float& omega, int8_t& calibrating, State& st, const Config& cfg,
                   const vector_f& accel_in, const vector_f& gyro_in, float tas, float dt) {
    const bool dtOk = dt > 0.f && dt <= cfg.maxDt;
    const vector_f gyro = gyro_in - st.softBias;
    vector_f accel = accel_in;
    if ( cfg.tasDotComp ) {
        if ( dtOk && st.tasPrev > 0.f ) {
            st.tasDot += -std::expm1f(-dt / cfg.tasDotTau) * ((tas - st.tasPrev) / dt - st.tasDot);
        }
        st.tasPrev = tas;
        if ( tas > 12.f ) {
            accel.x -= st.tasDot / Units::g0;
        }
    }

    // extended Mahoney filter update step
    const float an = accel.get_norm();
    const float loadError = std::fabs(an - 1.f);
    if (!(an>0.1f && an<5.f)) return false;

    // gyro integration
    // q body->nav: q(t+dt) = q(t) * exp(omega_body*dt/2).
    q = q * Quaternion::fromGyro(gyro, dt);
    const vector_f predicted = q.rotateInv({0,0,1});

    // Coordinated-turn estimate
    // Yaw rate around NED down, expressed using body axes
    omega = gyro.dot(predicted);

    // Only trust turn model for approximately steady turns.
    // Avoid interpreting quick roll/pitch maneuvers as steady turns.
    const bool steadyTurn = (tas > 12.f
        && std::fabs(omega) > Units::deg_to_rad(2.4f)
        && std::fabs(gyro.x) < Units::deg_to_rad(6.5f)
        && std::fabs(gyro.y) < Units::deg_to_rad(6.5f));

    // Current attitude
    vector_f measured = accel.get_negated();
    measured.normalize();
    const float pitch = pitchRad(q);

    // Select reference and correction time constant
    vector_f reference = measured;
    float tau = cfg.tiltTau;
    float biasWeight = 0.f; // how far the reference is trusted for the bias

    if (calibrating) {
        // reference = measured;
        tau = 0.3f;  // Fast correction during adjustment
        if (calibrating > 0) {
            calibrating--;
        }
    } else if (steadyTurn) {
        // Coordinated-turn roll estimate
        const float rollTurn = std::atan2(  tas * omega, Units::g0);
        // the load factor of the turn lies in the body's y-z plane: along x the specific force is sin(pitch), in g
        const float pitchRef = cfg.turnPitchFromAccel ? std::asin(std::clamp(accel.x, -1.f, 1.f)) : pitch;
        reference = {-std::sin(pitchRef), std::sin(rollTurn) * std::cos(pitchRef), std::cos(rollTurn) * std::cos(pitchRef)};
    } else if (loadError > cfg.accelNormGate) {
        // Unreliable acceleration reference: gyro only
        tau = 1.0e6f;
    } else {
        // Standard Mahony correction, with innovation gating
        const float angle = std::acos(std::clamp(predicted.dot(measured),-1.f,1.f));
        const float dyn = std::max(std::clamp(loadError / cfg.accelNormGate,0.f,1.f),
                        std::clamp(angle / cfg.innovationGate,0.f,1.f));
        tau = cfg.tiltTau + (cfg.dynamicTau - cfg.tiltTau) * dyn;
        // not the innovation part of dyn: a large tilt error is what the bias estimate has to remove. Straight flight
        // only: in manoeuvres the accelerometer shows the apparent vertical
        const float calm = Units::deg_to_rad(3.f);
        if ( tas > 12.f && std::fabs(omega) < Units::deg_to_rad(2.4f) && std::fabs(gyro.x) < calm && std::fabs(gyro.y) < calm ) {
            biasWeight = 1.f - std::clamp(loadError / cfg.accelNormGate, 0.f, 1.f);
        }
    }
    const float alpha = -std::expm1f(-dt / tau); // 1.f - std::exp(-dt / tau);

    // Mahony-style attitude correction:
    // e = reference x predicted (both in body coordinates).
    // Right-multiply the body->NED quaternion by a positive correction.
    const vector_f e = reference.cross(predicted);
    // a time jump would make one step of the integral as large as the whole bias
    if ( cfg.softBiasTau > 0.f && biasWeight > 0.f && dtOk ) {
        const float ki = 1.f / (cfg.tiltTau * cfg.softBiasTau);
        const float gate = cfg.innovationGate;
        const float lim = cfg.softBiasMax;
        st.softBias.x = std::clamp(st.softBias.x - ki * biasWeight * std::clamp(e.x, -gate, gate) * dt, -lim, lim);
        st.softBias.y = std::clamp(st.softBias.y - ki * biasWeight * std::clamp(e.y, -gate, gate) * dt, -lim, lim);
    }
    Quaternion correction = Quaternion(1.f, 0.5f * alpha * e.x, 0.5f * alpha * e.y, 0.5f * alpha * e.z);
    correction.normalize();
    q = q * correction;
    return true;
}

} // namespace MahonyAHRS
