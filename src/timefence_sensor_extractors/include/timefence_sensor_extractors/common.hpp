#ifndef TIMEFENCE_SENSOR_EXTRACTORS__COMMON_HPP_
#define TIMEFENCE_SENSOR_EXTRACTORS__COMMON_HPP_

#include <cstdint>

#include "builtin_interfaces/msg/time.hpp"
#include "rmw_fastrtps_shared_cpp/timefence.hpp"

namespace timefence_sensor_extractors
{

inline int64_t to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}

inline int set_sample_time(
  int64_t sample_time_ns,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output)
{
  if (output == nullptr || sample_time_ns < 0) {
    return 1;
  }
  output->abi_version =
    rmw_fastrtps_shared_cpp::timefence::kPayloadMetadataAbiVersion;
  output->valid_mask =
    rmw_fastrtps_shared_cpp::timefence::kPayloadHasSampleTime;
  output->sample_time_ns = sample_time_ns;
  output->publish_time_ns = 0;
  output->application_sequence = 0;
  return 0;
}

inline int set_px4_times(
  uint64_t sample_time_us,
  uint64_t publish_time_us,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output)
{
  if (output == nullptr || sample_time_us == 0U) {
    return 1;
  }
  output->abi_version =
    rmw_fastrtps_shared_cpp::timefence::kPayloadMetadataAbiVersion;
  output->valid_mask =
    rmw_fastrtps_shared_cpp::timefence::kPayloadHasSampleTime;
  output->sample_time_ns = static_cast<int64_t>(sample_time_us) * 1000LL;
  output->publish_time_ns = 0;
  output->application_sequence = 0;
  if (publish_time_us > 0U) {
    output->valid_mask |=
      rmw_fastrtps_shared_cpp::timefence::kPayloadHasPublishTime;
    output->publish_time_ns = static_cast<int64_t>(publish_time_us) * 1000LL;
  }
  return 0;
}

}  // namespace timefence_sensor_extractors

#endif  // TIMEFENCE_SENSOR_EXTRACTORS__COMMON_HPP_
