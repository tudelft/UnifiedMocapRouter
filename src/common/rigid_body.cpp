

#include "rigid_body.hpp"
#include "pose_calculations.hpp"

#include <cmath>
#include <string>
#include <utility>

RigidBody::RigidBody(unsigned int streaming_id, ArenaDirection nose_direction)
    : RigidBody(streaming_id, std::to_string(streaming_id), nose_direction)
{
}

RigidBody::RigidBody(unsigned int streaming_id,
                     std::string streaming_name,
                     ArenaDirection nose_direction)
    : streaming_id{streaming_id}, streaming_name{std::move(streaming_name)}
{
    constexpr float half_pi = 1.57079632679489661923f;
    constexpr float pi = 3.14159265358979323846f;
    switch (nose_direction) {
        // left hand pi/2 rotation around Y axis (up)
        case ArenaDirection::RIGHT:
            this->nose_rot_angle = -half_pi;
            break;
        // no change, because this is what we want to have
        case ArenaDirection::FAR:
        case ArenaDirection::TRUE_NORTH:
            this->nose_rot_angle = 0.0f;
            break;
        // right hand pi/2 rotation around Y axis (up)
        case ArenaDirection::LEFT:
            this->nose_rot_angle = half_pi;
            break;
        // pi rotation around Y
        case ArenaDirection::NEAR:
            this->nose_rot_angle = pi;
            break;
    }
    this->cached_cos_nose = std::cos(this->nose_rot_angle);
    this->cached_sin_nose = std::sin(this->nose_rot_angle);
    updateTrigCache(0.0f);
}

void RigidBody::enableDerivativeFiltering(float fBreakVelHz, float fBreakRateHz)
{
    this->poseDiff.setFilterCutoffHz(fBreakVelHz, fBreakRateHz);
}

void RigidBody::enableDerivativeFiltering(float fBreakVelHz, float fBreakRateHz, float fSampleHz)
{
    (void)fSampleHz;
    this->poseDiff.setFilterCutoffHz(fBreakVelHz, fBreakRateHz);
}

void RigidBody::setDerivativeFilterOrder(unsigned int order)
{
    this->poseDiff.setFilterOrder(order);
}

pose_t RigidBody::getPoseIn(CoordinateSystem co, float north_angle)
{
    updateTrigCache(north_angle);

    // Nose rotation around Z (qx = 0, qy = 0): q_north = q_enu * [cw, 0, 0, cz]
    const float cw = this->cached_nose_qw;
    const float cz = this->cached_nose_qz;
    pose_t poseNorth = this->poseENU;
    poseNorth.qw = this->poseENU.qw * cw - this->poseENU.qz * cz;
    poseNorth.qx = this->poseENU.qx * cw + this->poseENU.qy * cz;
    poseNorth.qy = this->poseENU.qy * cw - this->poseENU.qx * cz;
    poseNorth.qz = this->poseENU.qz * cw + this->poseENU.qw * cz;

    const float cn = this->cached_cos_north;
    const float sn = this->cached_sin_north;
    pose_t poseCo = poseNorth;
    switch (co) {
        case CoordinateSystem::ENU:
            poseCo.x = cn * poseNorth.x + sn * poseNorth.y;
            poseCo.y = -sn * poseNorth.x + cn * poseNorth.y;
            poseCo.z = poseNorth.z;

            poseCo.qx = cn * poseNorth.qx + sn * poseNorth.qy;
            poseCo.qy = -sn * poseNorth.qx + cn * poseNorth.qy;
            poseCo.qz = poseNorth.qz;
            break;
        case CoordinateSystem::NED:
            poseCo.x = cn * poseNorth.y - sn * poseNorth.x;
            poseCo.y = sn * poseNorth.y + cn * poseNorth.x;
            poseCo.z = -poseNorth.z;

            poseCo.qx = cn * poseNorth.qy - sn * poseNorth.qx;
            poseCo.qy = sn * poseNorth.qy + cn * poseNorth.qx;
            poseCo.qz = -poseNorth.qz;
            break;
    }

    return poseCo;
}

twist_t RigidBody::getTwistIn(CoordinateSystem co, float north_angle)
{
    updateTrigCache(north_angle);

    const float cn = this->cached_cos_north;
    const float sn = this->cached_sin_north;
    const float cb = this->cached_cos_nose;
    const float sb = this->cached_sin_nose;

    // Transform body angular rates from Motive creation frame B0 to nose-aligned RFU body frame.
    // Under q_ENU = q_z(-north/2) * q_0 * q_z(nose/2), world north_angle cancels out identically.
    const float wx_rfu = cb * this->twistENU.wx + sb * this->twistENU.wy;
    const float wy_rfu = -sb * this->twistENU.wx + cb * this->twistENU.wy;
    const float wz_rfu = this->twistENU.wz;

    twist_t twistCo = this->twistENU;

    switch (co) {
        case CoordinateSystem::ENU:
            twistCo.vx = cn * this->twistENU.vx + sn * this->twistENU.vy;
            twistCo.vy = -sn * this->twistENU.vx + cn * this->twistENU.vy;
            twistCo.vz = this->twistENU.vz;

            twistCo.wx = wx_rfu;
            twistCo.wy = wy_rfu;
            twistCo.wz = wz_rfu;
            break;
        case CoordinateSystem::NED:
            twistCo.vx = cn * this->twistENU.vy - sn * this->twistENU.vx;
            twistCo.vy = sn * this->twistENU.vy + cn * this->twistENU.vx;
            twistCo.vz = -this->twistENU.vz;

            // RFU (Right-Forward-Up) -> FRD (Forward-Right-Down) body rates (p, q, r)
            twistCo.wx = wy_rfu;
            twistCo.wy = wx_rfu;
            twistCo.wz = -wz_rfu;
            break;
    }

    return twistCo;
}

void RigidBody::setNewPoseENU_NorthFarSide(const pose_t &newPose, time_sync::SampleTiming timing)
{
    this->poseENU = newPose;
    this->twistENU = this->poseDiff.apply(newPose);
    this->latest_sample_time = newPose.timeUs;
    this->latest_sample_timing = timing;
    if (this->poseDiff.isValid()) {
        this->unpublished_samples++;
    }
}
