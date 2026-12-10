// Copyright 2026 Delft University of Technology / The Paparazzi Team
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

#ifndef H_TIME_SYNC
#define H_TIME_SYNC

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ctime>

namespace time_sync {

inline uint64_t steady_now_ns() noexcept
{
    struct timespec ts = {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

inline uint64_t system_now_ns() noexcept
{
    struct timespec ts = {};
    ::clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

struct SampleTiming
{
    uint64_t exposureSteadyNs{0}; // Capture instant mapped to router CLOCK_MONOTONIC [ns]
    bool valid{false};
};

// Convert a monotonic capture timestamp into CLOCK_REALTIME (UNIX epoch) nanoseconds.
inline uint64_t exposure_system_ns(const SampleTiming &timing) noexcept
{
    const uint64_t sys_ns = system_now_ns();
    const uint64_t std_ns = steady_now_ns();
    if (!timing.valid || timing.exposureSteadyNs == 0 || timing.exposureSteadyNs > std_ns) {
        return sys_ns;
    }
    const uint64_t age_ns = std_ns - timing.exposureSteadyNs;
    return (sys_ns > age_ns) ? (sys_ns - age_ns) : 0ULL;
}

// Lock-free minimum-delay envelope clock synchronizer for mocap streams without RTT probes
// (e.g. Qualisys RT, or OptiTrack Motive in .tak Edit/Replay mode).
// Separates variable network/OS queuing bursts from the constant clock offset + minimum pipeline floor.
class MinDelayClockSync
{
public:
    explicit MinDelayClockSync(uint64_t basePipelineDelayNs = 0ULL) noexcept
        : base_delay_ns_{basePipelineDelayNs}
    {
    }

    void set_base_delay_ns(uint64_t delayNs) noexcept { base_delay_ns_ = delayNs; }

    void reset() noexcept { initialized_ = false; }

    SampleTiming estimate(uint64_t mocapTimeUs, uint64_t rxSteadyNs) noexcept
    {
        if (rxSteadyNs == 0) {
            return SampleTiming{0, false};
        }
        if (mocapTimeUs == 0) {
            const uint64_t exp_ns = (rxSteadyNs > base_delay_ns_) ? (rxSteadyNs - base_delay_ns_) : rxSteadyNs;
            return SampleTiming{exp_ns, true};
        }

        const uint64_t mocap_ns = mocapTimeUs * 1000ULL;
        const int64_t raw_offset_ns = static_cast<int64_t>(rxSteadyNs - mocap_ns);

        // Resync on first frame or backward mocap timestamp (e.g. replay loop / server restart)
        if (!initialized_ || mocapTimeUs < last_mocap_us_) {
            anchor(mocapTimeUs, rxSteadyNs, raw_offset_ns);
            const uint64_t exp_ns = (rxSteadyNs > base_delay_ns_) ? (rxSteadyNs - base_delay_ns_) : rxSteadyNs;
            return SampleTiming{exp_ns, true};
        }

        const double rel_offset_ns = static_cast<double>(raw_offset_ns - offset_ref_ns_);

        // Resync if relative clock offset jumped by > 1 second
        if (std::fabs(rel_offset_ns - min_rel_offset_ns_) > 1.0e9) {
            anchor(mocapTimeUs, rxSteadyNs, raw_offset_ns);
            const uint64_t exp_ns = (rxSteadyNs > base_delay_ns_) ? (rxSteadyNs - base_delay_ns_) : rxSteadyNs;
            return SampleTiming{exp_ns, true};
        }

        // Allow up to 200 ppm relative crystal drift between mocap clock and router CLOCK_MONOTONIC
        const uint64_t dt_mocap_us = mocapTimeUs - last_mocap_us_;
        last_mocap_us_ = mocapTimeUs;
        const double drift_allowance_ns = static_cast<double>(dt_mocap_us) * 0.2; // 200 ns per ms = 200 ppm
        min_rel_offset_ns_ = std::min(min_rel_offset_ns_ + drift_allowance_ns, rel_offset_ns);

        double jitter_ns = std::max(0.0, rel_offset_ns - min_rel_offset_ns_);

        // If latency stepped up permanently (> 250 ms continuously for > 500 ms), re-anchor baseline
        if (jitter_ns > 2.5e8) {
            if (rxSteadyNs - last_low_jitter_steady_ns_ > 500000000ULL) {
                min_rel_offset_ns_ = rel_offset_ns;
                jitter_ns = 0.0;
                last_low_jitter_steady_ns_ = rxSteadyNs;
            }
        } else {
            last_low_jitter_steady_ns_ = rxSteadyNs;
        }

        const uint64_t total_delay_ns = static_cast<uint64_t>(jitter_ns) + base_delay_ns_;
        const uint64_t exp_ns = (rxSteadyNs > total_delay_ns) ? (rxSteadyNs - total_delay_ns) : 1ULL;
        return SampleTiming{exp_ns, true};
    }

private:
    void anchor(uint64_t mocapTimeUs, uint64_t rxSteadyNs, int64_t rawOffsetNs) noexcept
    {
        initialized_ = true;
        last_mocap_us_ = mocapTimeUs;
        offset_ref_ns_ = rawOffsetNs;
        min_rel_offset_ns_ = 0.0;
        last_low_jitter_steady_ns_ = rxSteadyNs;
    }

    uint64_t base_delay_ns_{0};
    uint64_t last_mocap_us_{0};
    uint64_t last_low_jitter_steady_ns_{0};
    int64_t offset_ref_ns_{0};
    double min_rel_offset_ns_{0.0};
    bool initialized_{false};
};

} // namespace time_sync

#endif // H_TIME_SYNC
