#ifndef RMW_FASTRTPS_SHARED_CPP__TIMEFENCE_HPP_
#define RMW_FASTRTPS_SHARED_CPP__TIMEFENCE_HPP_

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

#include "rmw/types.h"
#include "rmw_fastrtps_shared_cpp/visibility_control.h"

namespace rmw_fastrtps_shared_cpp
{
namespace timefence
{

// Stable C-compatible ABI shared between TimeFence and type-specific extractor
// plugins. A plugin exports:
//   extern "C" int timefence_extract_payload_metadata_v1(
//     const void * ros_message, PayloadMetadataV1 * output);
// Return 0 on success and nonzero when metadata is unavailable.
constexpr uint32_t kPayloadMetadataAbiVersion = 1U;
constexpr uint32_t kPayloadHasSampleTime = 1U << 0;
constexpr uint32_t kPayloadHasPublishTime = 1U << 1;
constexpr uint32_t kPayloadHasApplicationSequence = 1U << 2;

struct PayloadMetadataV1
{
  uint32_t abi_version{kPayloadMetadataAbiVersion};
  uint32_t valid_mask{0};
  int64_t sample_time_ns{0};
  int64_t publish_time_ns{0};
  uint64_t application_sequence{0};
};

using PayloadExtractorV1 = int (*)(
  const void * ros_message,
  PayloadMetadataV1 * output);

enum class Mode : uint8_t
{
  DISABLED,
  OBSERVE,
  ENFORCE
};

struct EndpointCheckResult
{
  bool protected_topic{false};
  bool compliant{true};
  bool should_block{false};
  std::string reason;
};

enum class MessageAction : uint8_t
{
  PASS,
  WARN,
  DROP
};

enum class ViolationReason : uint8_t
{
  NONE = 0,
  TOO_FAST,
  TOO_SLOW,
  SOURCE_TIMESTAMP_REGRESSION,
  SEQUENCE_NON_MONOTONIC,
  UNEXPECTED_PUBLISHER,
  TRANSPORT_DELAY,
  QUEUE_AGE,
  PAYLOAD_METADATA_MISSING,
  SAMPLE_TIMESTAMP_NON_MONOTONIC,
  APPLICATION_SEQUENCE_NON_MONOTONIC,
  SAMPLE_AGE,
  SAMPLE_IN_FUTURE,
  SAMPLE_TO_PUBLISH_DELAY,
  CLOCK_UNAVAILABLE,
  COHORT_SKEW,
  COUNT
};

enum class ReceivePath : uint8_t
{
  TYPED = 0,
  SERIALIZED,
  DYNAMIC,
  LOANED,
  COUNT
};

struct MessageDecision
{
  bool protected_topic{false};
  MessageAction action{MessageAction::PASS};
  ViolationReason reason{ViolationReason::NONE};
  uint32_t violation_mask{0};

  double inter_arrival_ms{-1.0};
  double transport_delay_ms{-1.0};
  double queue_age_ms{-1.0};
  double sample_age_ms{-1.0};
  double sample_to_publish_delay_ms{-1.0};
  double cohort_skew_ms{-1.0};

  bool payload_metadata_available{false};
  int64_t sample_time_ns{0};
  int64_t payload_publish_time_ns{0};
  uint64_t application_sequence{0};

  // Set only when TIMEFENCE_TELEMETRY is enabled. This measures the
  // TimeFence policy evaluation itself; end-to-end experiments must still
  // measure the full subscriber path externally.
  uint64_t evaluation_time_ns{0};
};

struct SubscriptionState
{
  // 0 = unresolved, 1 = unprotected, 2 = protected. The policy pointer is
  // immutable after resolution and is published by the release store below.
  std::atomic<uint8_t> policy_status{0};
  const void * policy_cache{nullptr};

  std::mutex mutex;

  bool initialized{false};
  bool publisher_pinned{false};
  bool payload_initialized{false};

  rmw_gid_t allowed_publisher_gid{};

  int64_t last_seen_sequence{0};
  int64_t last_seen_source_timestamp_ns{0};
  int64_t last_accepted_steady_time_ns{0};
  int64_t last_seen_sample_timestamp_ns{0};
  uint64_t last_seen_application_sequence{0};

  uint64_t accepted_count{0};
  uint64_t warned_count{0};
  uint64_t dropped_count{0};
};

RMW_FASTRTPS_SHARED_CPP_PUBLIC
Mode current_mode();

RMW_FASTRTPS_SHARED_CPP_PUBLIC
const char * mode_name(Mode mode);

RMW_FASTRTPS_SHARED_CPP_PUBLIC
bool is_protected_topic(const char * topic_name);

// Resolve the immutable topic policy once per subscription. Subsequent calls
// are a single atomic load and do not allocate or perform a hash-table lookup.
RMW_FASTRTPS_SHARED_CPP_PUBLIC
bool is_protected_subscription(
  const char * topic_name,
  SubscriptionState & state);

RMW_FASTRTPS_SHARED_CPP_PUBLIC
EndpointCheckResult check_endpoint_qos(
  const char * topic_name,
  const rmw_qos_profile_t & qos);

RMW_FASTRTPS_SHARED_CPP_PUBLIC
MessageDecision evaluate_message(
  const char * topic_name,
  const rmw_message_info_t & message_info,
  const void * ros_message,
  SubscriptionState & state,
  ReceivePath receive_path);

}  // namespace timefence
}  // namespace rmw_fastrtps_shared_cpp

#endif  // RMW_FASTRTPS_SHARED_CPP__TIMEFENCE_HPP_
