// Copyright 2024 Anton Bredenbeck, Till Blaha (Delft University of Technology)
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT
// ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
// FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along
// with this program. If not, see <https://www.gnu.org/licenses/>.

#include "pose_calculations.hpp"

#include <algorithm>
#include <iostream>

std::ostream& operator<<(std::ostream& lhs, CoordinateSystem e) {
    switch(e) {
    case NED: lhs << "NED"; break;
    case ENU: lhs << "ENU"; break;
    }
    return lhs;
}

std::ostream& operator<<(std::ostream& lhs, ArenaDirection e) {
    switch(e) {
    case RIGHT: lhs << "RIGHT"; break;
    case FAR: lhs << "FAR"; break;
    case LEFT: lhs << "LEFT"; break;
    case NEAR: lhs << "NEAR"; break;
    case TRUE_NORTH: lhs << "TRUE_NORTH"; break;
    }
    return lhs;
}

void quaternion_of_rotationMatrix(quaternion_t *q, const rotationMatrix_t *r) {
    if (!q || !r) {
        return;
    }
    // https://www.euclideanspace.com/maths/geometry/rotations/conversions/matrixToQuaternion/
    const float trace = r->m[0][0] + r->m[1][1] + r->m[2][2];
    float s, si;
    if (trace > 1e-6f) {
        s = 0.5f * std::sqrt(1.0f + trace);
        si = 0.25f / s;
        q->w = s;
        q->x = si * (r->m[2][1] - r->m[1][2]);
        q->y = si * (r->m[0][2] - r->m[2][0]);
        q->z = si * (r->m[1][0] - r->m[0][1]);
    } else if (r->m[0][0] > r->m[1][1] && r->m[0][0] > r->m[2][2]) {
        s = 0.5f * std::sqrt(std::fmax(0.0f, 1.0f + r->m[0][0] - r->m[1][1] - r->m[2][2]));
        si = (s > 1e-12f) ? (0.25f / s) : 0.0f;
        q->w = si * (r->m[2][1] - r->m[1][2]);
        q->x = s;
        q->y = si * (r->m[0][1] + r->m[1][0]);
        q->z = si * (r->m[0][2] + r->m[2][0]);
    } else if (r->m[1][1] > r->m[2][2]) {
        s = 0.5f * std::sqrt(std::fmax(0.0f, 1.0f + r->m[1][1] - r->m[0][0] - r->m[2][2]));
        si = (s > 1e-12f) ? (0.25f / s) : 0.0f;
        q->w = si * (r->m[0][2] - r->m[2][0]);
        q->x = si * (r->m[0][1] + r->m[1][0]);
        q->y = s;
        q->z = si * (r->m[1][2] + r->m[2][1]);
    } else {
        s = 0.5f * std::sqrt(std::fmax(0.0f, 1.0f + r->m[2][2] - r->m[0][0] - r->m[1][1]));
        si = (s > 1e-12f) ? (0.25f / s) : 0.0f;
        q->w = si * (r->m[1][0] - r->m[0][1]);
        q->x = si * (r->m[0][2] + r->m[2][0]);
        q->y = si * (r->m[1][2] + r->m[2][1]);
        q->z = s;
    }
}

void PoseDifferentiator::updateStageOmegas() noexcept
{
    constexpr float two_pi = 6.28318530717958647692f;
    // For 2nd-order critically-damped cascade H(s) = 1 / (1 + s/w_stage)^2,
    // scale w_stage by 1 / sqrt(sqrt(2) - 1) so overall -3 dB cutoff equals f_break exactly.
    constexpr float order2_scale = 1.5537739740300374f;
    const float scale = (_filterOrder >= 2U) ? (two_pi * order2_scale) : two_pi;
    _omegaVel = (_fBreakVelHz > 0.f) ? (scale * _fBreakVelHz) : 0.f;
    _omegaRate = (_fBreakRateHz > 0.f) ? (scale * _fBreakRateHz) : 0.f;
}

void PoseDifferentiator::setFilterCutoffHz(float fBreakVelHz, float fBreakRateHz)
{
    if (std::isfinite(fBreakVelHz) && fBreakVelHz >= 1e-3f) {
        _fBreakVelHz = fBreakVelHz;
    } else {
        _fBreakVelHz = 0.f;
        if (fBreakVelHz != 0.f) {
            std::cout << "WARNING: Velocity lowpass filter cutoff (" << fBreakVelHz
                      << " Hz) is invalid/too low; velocity filtering disabled." << std::endl;
        }
    }

    if (std::isfinite(fBreakRateHz) && fBreakRateHz >= 1e-3f) {
        _fBreakRateHz = fBreakRateHz;
    } else {
        _fBreakRateHz = 0.f;
        if (fBreakRateHz != 0.f) {
            std::cout << "WARNING: Angular rate lowpass filter cutoff (" << fBreakRateHz
                      << " Hz) is invalid/too low; angular rate filtering disabled." << std::endl;
        }
    }

    updateStageOmegas();
    _filterInitialized = false;
}

void PoseDifferentiator::setFilterOrder(unsigned int order)
{
    _filterOrder = (order >= 2U) ? 2U : 1U;
    updateStageOmegas();
    _filterInitialized = false;
}

void PoseDifferentiator::newSample(const pose_t &newPose)
{
    // First sample, backward timestamp jump (e.g. replay loop), or >2 s tracking dropout:
    // reset baseline and zero twist so stale pre-dropout velocities never leak out.
    if (_pose.timeUs == 0 || newPose.timeUs < _pose.timeUs ||
        (newPose.timeUs - _pose.timeUs) > 2000000ULL) {
        _pose = newPose;
        _unfiltered = twist_t{newPose.timeUs, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
        _stage1 = _unfiltered;
        _filtered = _unfiltered;
        _nominalDtUs = 0.f;
        _valid = false;
        _filterInitialized = false;
        return;
    }

    const uint64_t delta = newPose.timeUs - _pose.timeUs;
    if (delta < 100ULL) {
        // Duplicate or sub-100us packet burst: keep reference _pose and current twist
        _unfiltered.timeUs = newPose.timeUs;
        _stage1.timeUs = newPose.timeUs;
        _filtered.timeUs = newPose.timeUs;
        _valid = false;
        return;
    }

    // Adaptive blind-spot / occlusion reset (250 ms .. 2.0 s depending on observed frame interval):
    // prevents stale chord velocities and >180-deg shortest-arc sign flips after short dropouts.
    if (_nominalDtUs > 0.f) {
        const float maxGapUs = std::min(2000000.f, std::max(250000.f, 8.0f * _nominalDtUs));
        if (static_cast<float>(delta) > maxGapUs) {
            _pose = newPose;
            _unfiltered = twist_t{newPose.timeUs, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
            _stage1 = _unfiltered;
            _filtered = _unfiltered;
            _nominalDtUs = 0.f;
            _valid = false;
            _filterInitialized = false;
            return;
        }
        _nominalDtUs += 0.1f * (static_cast<float>(delta) - _nominalDtUs);
    } else {
        _nominalDtUs = static_cast<float>(delta);
    }

    _valid = true;

    const double dt = static_cast<double>(delta) * 1.0e-6;
    const double iDelta = 1.0 / dt;
    _unfiltered.timeUs = newPose.timeUs;
    _unfiltered.vx = static_cast<float>(iDelta * (static_cast<double>(newPose.x) - static_cast<double>(_pose.x)));
    _unfiltered.vy = static_cast<float>(iDelta * (static_cast<double>(newPose.y) - static_cast<double>(_pose.y)));
    _unfiltered.vz = static_cast<float>(iDelta * (static_cast<double>(newPose.z) - static_cast<double>(_pose.z)));

    // Body-frame relative rotation dq = q1^* (*) q2 in double precision to avoid
    // float32 subtractive cancellation when q1 ~= q2 at high mocap frame rates.
    const double q1w = _pose.qw, q1x = _pose.qx, q1y = _pose.qy, q1z = _pose.qz;
    const double q2w = newPose.qw, q2x = newPose.qx, q2y = newPose.qy, q2z = newPose.qz;
    double dqw = q1w * q2w + q1x * q2x + q1y * q2y + q1z * q2z;
    double dqx = q1w * q2x - q1x * q2w - q1y * q2z + q1z * q2y;
    double dqy = q1w * q2y + q1x * q2z - q1y * q2w - q1z * q2x;
    double dqz = q1w * q2z - q1x * q2y + q1y * q2x - q1z * q2w;
    if (dqw < 0.0) {
        dqw = -dqw;
        dqx = -dqx;
        dqy = -dqy;
        dqz = -dqz;
    }

    // Exact SO(3) logarithmic map: omega = (2 * atan2(||dq_vec||, dqw) / (dt * ||dq_vec||)) * dq_vec
    // Invariant to float32 quaternion norm drift and exact across all rotation angles [0, pi].
    const double dq_vec_norm = std::sqrt(dqx * dqx + dqy * dqy + dqz * dqz);
    double omega_scale = 0.0;
    if (dq_vec_norm > 1.0e-9) {
        const double angle = 2.0 * std::atan2(dq_vec_norm, dqw);
        omega_scale = angle * iDelta / dq_vec_norm;
    } else if (dqw > 1.0e-9) {
        omega_scale = (2.0 * iDelta) / dqw;
    }
    _unfiltered.wx = static_cast<float>(omega_scale * dqx);
    _unfiltered.wy = static_cast<float>(omega_scale * dqy);
    _unfiltered.wz = static_cast<float>(omega_scale * dqz);

    _pose = newPose;

    if (!isFilteringEnabled()) {
        _stage1 = _unfiltered;
        _filtered = _unfiltered;
        return;
    }

    if (!_filterInitialized) {
        _stage1 = _unfiltered;
        _filtered = _unfiltered;
        _filterInitialized = true;
        return;
    }

    // Exact Zero-Order Hold (step-invariant) low-pass filter:
    // alpha = 1 - exp(-w_stage * dt) in (0, 1], unconditionally stable for all w_stage > 0, dt > 0.
    const float alphaVel = (_omegaVel > 0.f) ? static_cast<float>(1.0 - std::exp(-static_cast<double>(_omegaVel) * dt)) : 1.0f;
    const float alphaRate = (_omegaRate > 0.f) ? static_cast<float>(1.0 - std::exp(-static_cast<double>(_omegaRate) * dt)) : 1.0f;

    _stage1.timeUs = _unfiltered.timeUs;
    _stage1.vx += alphaVel * (_unfiltered.vx - _stage1.vx);
    _stage1.vy += alphaVel * (_unfiltered.vy - _stage1.vy);
    _stage1.vz += alphaVel * (_unfiltered.vz - _stage1.vz);
    _stage1.wx += alphaRate * (_unfiltered.wx - _stage1.wx);
    _stage1.wy += alphaRate * (_unfiltered.wy - _stage1.wy);
    _stage1.wz += alphaRate * (_unfiltered.wz - _stage1.wz);

    if (_filterOrder >= 2U) {
        _filtered.timeUs = _unfiltered.timeUs;
        _filtered.vx += alphaVel * (_stage1.vx - _filtered.vx);
        _filtered.vy += alphaVel * (_stage1.vy - _filtered.vy);
        _filtered.vz += alphaVel * (_stage1.vz - _filtered.vz);
        _filtered.wx += alphaRate * (_stage1.wx - _filtered.wx);
        _filtered.wy += alphaRate * (_stage1.wy - _filtered.wy);
        _filtered.wz += alphaRate * (_stage1.wz - _filtered.wz);
    } else {
        _filtered = _stage1;
    }
}

FilteredPoseDifferentiator::FilteredPoseDifferentiator(float fBreakVelHz,
                                                       float fBreakRateHz,
                                                       float fSampleHz)
    : PoseDifferentiator()
{
    (void)fSampleHz; // Exact per-frame dt from pose.timeUs is used directly
    setFilterCutoffHz(fBreakVelHz, fBreakRateHz);
}

twist_t FilteredPoseDifferentiator::apply(const pose_t &newPose)
{
    newSample(newPose);
    return _filtered;
}