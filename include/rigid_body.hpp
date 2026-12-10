
#ifndef H_RIGID_BODY
#define H_RIGID_BODY

#include <cmath>
#include <string>

#include "pose_calculations.hpp"
#include "time_sync.hpp"

class RigidBody
{
private:
    pose_t poseENU{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 1.f};
    twist_t twistENU{0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    float nose_rot_angle{0.f};
    unsigned int unpublished_samples{0};

    uint64_t latest_sample_time{0};
    uint64_t last_published_sample_time{0};
    time_sync::SampleTiming latest_sample_timing{};

    PoseDifferentiator poseDiff{};

    // Cached trigonometry for constant nose_rot_angle and north_angle (zero trig calls per frame)
    float cached_cos_nose{1.f};
    float cached_sin_nose{0.f};
    float cached_north_angle{NAN};
    float cached_cos_north{1.f};
    float cached_sin_north{0.f};
    float cached_nose_qw{1.f};
    float cached_nose_qz{0.f};

    void updateTrigCache(float north_angle)
    {
        if (north_angle == cached_north_angle) {
            return;
        }
        cached_north_angle = north_angle;
        cached_cos_north = std::cos(north_angle);
        cached_sin_north = std::sin(north_angle);
        const float half_angle = 0.5f * (nose_rot_angle - north_angle);
        cached_nose_qw = std::cos(half_angle);
        cached_nose_qz = std::sin(half_angle);
    }

public:
    unsigned int streaming_id{0};
    std::string streaming_name;

    RigidBody(unsigned int streaming_id, ArenaDirection nose_direction);
    RigidBody(unsigned int streaming_id, std::string streaming_name, ArenaDirection nose_direction);

    void enableDerivativeFiltering(float fBreakVelHz, float fBreakRateHz);
    void enableDerivativeFiltering(float fBreakVelHz, float fBreakRateHz, float fSampleHz);
    void setDerivativeFilterOrder(unsigned int order);
    bool hasValidTwist() const noexcept { return this->poseDiff.isValid(); }
    pose_t getPoseIn(CoordinateSystem co, float north_angle);
    twist_t getTwistIn(CoordinateSystem co, float north_angle);
    void setNewPoseENU_NorthFarSide(const pose_t &newPose,
                                    time_sync::SampleTiming timing = time_sync::SampleTiming{});
    void setPublished()
    {
        this->unpublished_samples = 0;
        this->last_published_sample_time = this->poseENU.timeUs;
    }
    unsigned int getNumUnpublishedSamples() const { return this->unpublished_samples; }
    uint64_t getLatestSampleTime() const { return this->latest_sample_time; }
    uint64_t getLastPublishedSampleTime() const { return this->last_published_sample_time; }
    const time_sync::SampleTiming &getLatestSampleTiming() const noexcept { return this->latest_sample_timing; }
};

#endif // H_RIGID_BODY