#include "px4_msgs/msg/vehicle_global_position.hpp"
#include "timefence_sensor_extractors/common.hpp"

extern "C" int timefence_extract_payload_metadata_v1(
  const void * ros_message,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output)
{
  if (ros_message == nullptr || output == nullptr) {
    return 1;
  }
  const auto * message = static_cast<const px4_msgs::msg::VehicleGlobalPosition *>(ros_message);
  return timefence_sensor_extractors::set_px4_times(
    message->timestamp_sample, message->timestamp, output);
}
