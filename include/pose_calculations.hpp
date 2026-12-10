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

#ifndef H_POSE_CALCULATIONS
#define H_POSE_CALCULATIONS

#include <cmath>
#include <cstdint>
#include <iosfwd>

enum CoordinateSystem { NED, ENU };
enum ArenaDirection { RIGHT = 0, FAR, LEFT, NEAR, TRUE_NORTH };

std::ostream &operator<<(std::ostream &lhs, CoordinateSystem e);
std::ostream &operator<<(std::ostream &lhs, ArenaDirection e);

typedef struct pose_s {
    uint64_t timeUs;
    float x;
    float y;
    float z;
    float qx;
    float qy;
    float qz;
    float qw;
} pose_t;

typedef struct twist_s {
    uint64_t timeUs;
    float vx;
    float vy;
    float vz;
    float wx;
    float wy;
    float wz;
} twist_t;

typedef struct quaternions_s {
    float w;
    float x;
    float y;
    float z;
} quaternion_t;

typedef struct rotationMatrix_s {
    float m[3][3];
} rotationMatrix_t;

void quaternion_of_rotationMatrix(quaternion_t *q, const rotationMatrix_t *r);

inline bool is_valid_pose(const pose_t &p) noexcept
{
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(p.qx) || !std::isfinite(p.qy) || !std::isfinite(p.qz) || !std::isfinite(p.qw)) {
        return false;
    }
    const float q_norm_sq = p.qx * p.qx + p.qy * p.qy + p.qz * p.qz + p.qw * p.qw;
    return std::isfinite(q_norm_sq) && (q_norm_sq > 1e-6f);
}

inline bool is_valid_twist(const twist_t &t) noexcept
{
    return std::isfinite(t.vx) && std::isfinite(t.vy) && std::isfinite(t.vz) &&
           std::isfinite(t.wx) && std::isfinite(t.wy) && std::isfinite(t.wz);
}

class PoseDifferentiator
{
protected:
    pose_t _pose{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 1.f};
    twist_t _unfiltered{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    twist_t _stage1{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    twist_t _filtered{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    float _fBreakVelHz{0.f};
    float _fBreakRateHz{0.f};
    float _omegaVel{0.f};     // per-stage break rad/s, 0 = unfiltered
    float _omegaRate{0.f};    // per-stage break rad/s, 0 = unfiltered
    float _nominalDtUs{0.f};  // adaptive nominal frame interval [us] for occlusion detection
    unsigned int _filterOrder{1};
    bool _valid{false};
    bool _filterInitialized{false};

    void updateStageOmegas() noexcept;

public:
    PoseDifferentiator() = default;
    virtual ~PoseDifferentiator() = default;

    void setFilterCutoffHz(float fBreakVelHz, float fBreakRateHz);
    void setFilterOrder(unsigned int order);
    unsigned int getFilterOrder() const noexcept { return _filterOrder; }
    bool isFilteringEnabled() const noexcept { return (_omegaVel > 0.f) || (_omegaRate > 0.f); }
    bool isValid() const noexcept { return _valid; }

    twist_t getUnfiltered() const { return _unfiltered; }
    virtual twist_t getFiltered() const { return isFilteringEnabled() ? _filtered : _unfiltered; }
    virtual twist_t apply(const pose_t &newPose)
    {
        newSample(newPose);
        return isFilteringEnabled() ? _filtered : _unfiltered;
    }

protected:
    void newSample(const pose_t &newPose);
};

class FilteredPoseDifferentiator : public PoseDifferentiator
{
public:
    FilteredPoseDifferentiator(float fBreakVelHz, float fBreakRateHz, float fSampleHz = 0.f);
    twist_t getFiltered() const override { return _filtered; }
    twist_t apply(const pose_t &newPose) override;
};

#endif // H_POSE_CALCULATIONS