#include "sensor_msgs/msg/point_cloud2.hpp"
#include "timefence_sensor_extractors/common.hpp"

extern "C" int timefence_extract_payload_metadata_v1(
  const void * ros_message,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output)
{
  if (ros_message == nullptr || output == nullptr) {
    return 1;
  }
  const auto * message = static_cast<const sensor_msgs::msg::PointCloud2 *>(ros_message);
  return timefence_sensor_extractors::set_sample_time(
    timefence_sensor_extractors::to_ns(message->header.stamp), output);
}
