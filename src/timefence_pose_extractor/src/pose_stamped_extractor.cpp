#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rmw_fastrtps_shared_cpp/timefence.hpp"

extern "C" int timefence_extract_payload_metadata_v1(
  const void * ros_message,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output)
{
  if (ros_message == nullptr || output == nullptr) {
    return 1;
  }
  const auto * m = static_cast<const geometry_msgs::msg::PoseStamped *>(ros_message);
  const int64_t ns = static_cast<int64_t>(m->header.stamp.sec) * 1000000000LL +
    static_cast<int64_t>(m->header.stamp.nanosec);
  if (ns < 0) {
    return 1;
  }
  output->abi_version = rmw_fastrtps_shared_cpp::timefence::kPayloadMetadataAbiVersion;
  output->valid_mask = rmw_fastrtps_shared_cpp::timefence::kPayloadHasSampleTime;
  output->sample_time_ns = ns;
  output->publish_time_ns = 0;
  output->application_sequence = 0;
  return 0;
}
