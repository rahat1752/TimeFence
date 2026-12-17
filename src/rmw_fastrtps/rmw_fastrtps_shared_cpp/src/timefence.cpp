#include "rmw_fastrtps_shared_cpp/timefence.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "yaml-cpp/yaml.h"

namespace rmw_fastrtps_shared_cpp
{
namespace timefence
{
namespace
{

enum class ConfiguredAction : uint8_t
{
  PASS,
  WARN,
  DROP
};

enum class ClockDomain : uint8_t
{
  STEADY,
  SYSTEM,
  ROS,
  RELATIVE
};

struct EndpointPolicy
{
  bool check_reliability{false};
  rmw_qos_reliability_policy_t reliability{RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT};

  bool check_history{false};
  rmw_qos_history_policy_t history{RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT};

  bool check_depth{false};
  size_t depth{0};
};

struct TemporalPolicy
{
  double expected_period_ms{0.0};
  double period_tolerance_ms{0.0};
  double maximum_transport_delay_ms{0.0};
  double maximum_queue_age_ms{0.0};

  bool enforce_sequence_order{false};
  bool enforce_source_timestamp_order{false};
  bool pin_first_publisher{false};
};

struct PayloadPolicy
{
  std::string extractor_library;
  void * extractor_handle{nullptr};
  PayloadExtractorV1 extractor{nullptr};

  ClockDomain clock_domain{ClockDomain::STEADY};
  bool clock_source{false};
  bool require_metadata{false};
  bool enforce_sample_timestamp_order{false};
  bool enforce_application_sequence_order{false};

  double maximum_sample_age_ms{0.0};
  double maximum_future_skew_ms{-1.0};
  double maximum_sample_to_publish_delay_ms{0.0};
};

struct ActionPolicy
{
  ConfiguredAction too_fast{ConfiguredAction::DROP};
  ConfiguredAction too_slow{ConfiguredAction::WARN};
  ConfiguredAction sequence_violation{ConfiguredAction::DROP};
  ConfiguredAction timestamp_regression{ConfiguredAction::DROP};
  ConfiguredAction unexpected_publisher{ConfiguredAction::DROP};
  ConfiguredAction transport_delay{ConfiguredAction::DROP};
  ConfiguredAction queue_age{ConfiguredAction::DROP};
  ConfiguredAction payload_metadata_missing{ConfiguredAction::WARN};
  ConfiguredAction sample_timestamp_violation{ConfiguredAction::DROP};
  ConfiguredAction application_sequence_violation{ConfiguredAction::DROP};
  ConfiguredAction sample_age{ConfiguredAction::DROP};
  ConfiguredAction sample_in_future{ConfiguredAction::DROP};
  ConfiguredAction sample_to_publish_delay{ConfiguredAction::DROP};
  ConfiguredAction clock_unavailable{ConfiguredAction::WARN};
  ConfiguredAction cohort_skew{ConfiguredAction::DROP};
};

struct TopicPolicy
{
  std::string name;
  EndpointPolicy endpoint;
  TemporalPolicy temporal;
  PayloadPolicy payload;
  ActionPolicy actions;
};

struct CohortPolicy
{
  std::string name;
  std::vector<std::string> topics;
  double maximum_skew_ms{0.0};
  ConfiguredAction action{ConfiguredAction::DROP};
  std::unordered_map<std::string, int64_t> latest_sample_ns;
};

constexpr uint8_t kPolicyUnresolved = 0;
constexpr uint8_t kPolicyUnprotected = 1;
constexpr uint8_t kPolicyProtected = 2;
constexpr uint64_t kHistogramBucketWidthNs = 100;
constexpr size_t kHistogramRegularBuckets = 512;
constexpr size_t kHistogramBucketCount = kHistogramRegularBuckets + 1;
constexpr size_t kReasonCount = static_cast<size_t>(ViolationReason::COUNT);
constexpr size_t kPathCount = static_cast<size_t>(ReceivePath::COUNT);

std::string lowercase(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char character) {
      return static_cast<char>(std::tolower(character));
    });
  return value;
}

std::string normalize_topic(const char * topic_name)
{
  if (topic_name == nullptr || topic_name[0] == '\0') {
    return {};
  }

  std::string result(topic_name);
  if (result.front() != '/') {
    result.insert(result.begin(), '/');
  }
  return result;
}

Mode parse_mode(const std::string & value)
{
  const std::string normalized = lowercase(value);
  if (normalized == "disabled" || normalized == "off") {
    return Mode::DISABLED;
  }
  if (normalized == "observe" || normalized == "monitor") {
    return Mode::OBSERVE;
  }
  if (normalized == "enforce" || normalized == "block") {
    return Mode::ENFORCE;
  }
  throw std::runtime_error("unknown TimeFence mode: " + value);
}

ConfiguredAction parse_action(const std::string & value)
{
  const std::string normalized = lowercase(value);
  if (normalized == "pass" || normalized == "allow" || normalized == "ignore") {
    return ConfiguredAction::PASS;
  }
  if (normalized == "warn" || normalized == "observe" || normalized == "log") {
    return ConfiguredAction::WARN;
  }
  if (normalized == "drop" || normalized == "block" || normalized == "reject") {
    return ConfiguredAction::DROP;
  }
  throw std::runtime_error("unknown TimeFence action: " + value);
}

ClockDomain parse_clock_domain(const std::string & value)
{
  const std::string normalized = lowercase(value);
  if (normalized == "steady" || normalized == "monotonic") {
    return ClockDomain::STEADY;
  }
  if (normalized == "system" || normalized == "wall") {
    return ClockDomain::SYSTEM;
  }
  if (normalized == "ros" || normalized == "simulation" || normalized == "sim") {
    return ClockDomain::ROS;
  }
  if (normalized == "relative" || normalized == "device" || normalized == "px4") {
    return ClockDomain::RELATIVE;
  }
  throw std::runtime_error("unknown TimeFence clock domain: " + value);
}

rmw_qos_reliability_policy_t parse_reliability(const std::string & value)
{
  const std::string normalized = lowercase(value);
  if (normalized == "reliable") {
    return RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  }
  if (normalized == "best_effort") {
    return RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  }
  throw std::runtime_error("unknown reliability policy: " + value);
}

rmw_qos_history_policy_t parse_history(const std::string & value)
{
  const std::string normalized = lowercase(value);
  if (normalized == "keep_last") {
    return RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  }
  if (normalized == "keep_all") {
    return RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  }
  throw std::runtime_error("unknown history policy: " + value);
}

bool parse_boolean_environment(const char * name, bool default_value)
{
  const char * raw_value = std::getenv(name);
  if (raw_value == nullptr || raw_value[0] == '\0') {
    return default_value;
  }

  const std::string value = lowercase(raw_value);
  if (value == "1" || value == "true" || value == "yes" || value == "on") {
    return true;
  }
  if (value == "0" || value == "false" || value == "no" || value == "off") {
    return false;
  }
  return default_value;
}

bool parse_telemetry_environment()
{
  const char * raw_value = std::getenv("TIMEFENCE_TELEMETRY");
  if (raw_value == nullptr || raw_value[0] == '\0') {
    return false;
  }

  const std::string value = lowercase(raw_value);
  return value == "1" || value == "true" || value == "yes" || value == "on" ||
         value == "summary" || value == "aggregate";
}

std::string join_reasons(const std::vector<std::string> & reasons)
{
  if (reasons.empty()) {
    return "none";
  }

  std::ostringstream output;
  for (size_t index = 0; index < reasons.size(); ++index) {
    if (index != 0) {
      output << '|';
    }
    output << reasons[index];
  }
  return output.str();
}

std::string gid_to_hex(const rmw_gid_t & gid)
{
  std::ostringstream output;
  output << std::hex << std::setfill('0');
  for (size_t index = 0; index < RMW_GID_STORAGE_SIZE; ++index) {
    output << std::setw(2) << static_cast<unsigned int>(gid.data[index]);
  }
  return output.str();
}

bool gids_equal(const rmw_gid_t & left, const rmw_gid_t & right)
{
  return std::memcmp(left.data, right.data, RMW_GID_STORAGE_SIZE) == 0;
}

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t system_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

void load_payload_extractor(TopicPolicy & policy)
{
  if (policy.payload.extractor_library.empty()) {
    return;
  }

  policy.payload.extractor_handle = dlopen(
    policy.payload.extractor_library.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (policy.payload.extractor_handle == nullptr) {
    const char * error = dlerror();
    throw std::runtime_error(
            "cannot load payload extractor for " + policy.name + ": " +
            (error != nullptr ? std::string(error) : std::string("unknown dlopen error")));
  }

  dlerror();
  void * symbol = dlsym(
    policy.payload.extractor_handle, "timefence_extract_payload_metadata_v1");
  const char * error = dlerror();
  if (error != nullptr || symbol == nullptr) {
    throw std::runtime_error(
            "payload extractor for " + policy.name +
            " does not export timefence_extract_payload_metadata_v1");
  }

  policy.payload.extractor = reinterpret_cast<PayloadExtractorV1>(symbol);
}

int action_rank(MessageAction action)
{
  switch (action) {
    case MessageAction::PASS:
      return 0;
    case MessageAction::WARN:
      return 1;
    case MessageAction::DROP:
      return 2;
    default:
      return 0;
  }
}

MessageAction effective_action(ConfiguredAction configured_action, Mode mode)
{
  switch (configured_action) {
    case ConfiguredAction::PASS:
      return MessageAction::PASS;
    case ConfiguredAction::WARN:
      return MessageAction::WARN;
    case ConfiguredAction::DROP:
      return mode == Mode::ENFORCE ? MessageAction::DROP : MessageAction::WARN;
    default:
      return MessageAction::PASS;
  }
}

const char * message_action_name(MessageAction action)
{
  switch (action) {
    case MessageAction::PASS:
      return "PASS";
    case MessageAction::WARN:
      return "WARN";
    case MessageAction::DROP:
      return "DROP";
    default:
      return "UNKNOWN";
  }
}

const char * violation_reason_name(ViolationReason reason)
{
  switch (reason) {
    case ViolationReason::NONE:
      return "none";
    case ViolationReason::TOO_FAST:
      return "too_fast";
    case ViolationReason::TOO_SLOW:
      return "too_slow";
    case ViolationReason::SOURCE_TIMESTAMP_REGRESSION:
      return "source_timestamp_regression";
    case ViolationReason::SEQUENCE_NON_MONOTONIC:
      return "sequence_non_monotonic";
    case ViolationReason::UNEXPECTED_PUBLISHER:
      return "unexpected_publisher";
    case ViolationReason::TRANSPORT_DELAY:
      return "transport_delay";
    case ViolationReason::QUEUE_AGE:
      return "queue_age";
    case ViolationReason::PAYLOAD_METADATA_MISSING:
      return "payload_metadata_missing";
    case ViolationReason::SAMPLE_TIMESTAMP_NON_MONOTONIC:
      return "sample_timestamp_non_monotonic";
    case ViolationReason::APPLICATION_SEQUENCE_NON_MONOTONIC:
      return "application_sequence_non_monotonic";
    case ViolationReason::SAMPLE_AGE:
      return "sample_age";
    case ViolationReason::SAMPLE_IN_FUTURE:
      return "sample_in_future";
    case ViolationReason::SAMPLE_TO_PUBLISH_DELAY:
      return "sample_to_publish_delay";
    case ViolationReason::CLOCK_UNAVAILABLE:
      return "clock_unavailable";
    case ViolationReason::COHORT_SKEW:
      return "cohort_skew";
    case ViolationReason::COUNT:
      return "count";
    default:
      return "unknown";
  }
}

uint32_t violation_bit(ViolationReason reason)
{
  const uint8_t value = static_cast<uint8_t>(reason);
  return value == 0 ? 0U : (1U << value);
}

void apply_violation(
  MessageDecision & decision,
  ViolationReason reason,
  ConfiguredAction configured_action,
  Mode mode)
{
  decision.violation_mask |= violation_bit(reason);
  const MessageAction candidate_action = effective_action(configured_action, mode);
  if (action_rank(candidate_action) > action_rank(decision.action)) {
    decision.action = candidate_action;
    decision.reason = reason;
  }
}

class Telemetry
{
public:
  Telemetry()
  {
    for (auto & bucket : histogram_) {
      bucket.store(0, std::memory_order_relaxed);
    }
    for (auto & count : reason_counts_) {
      count.store(0, std::memory_order_relaxed);
    }
    for (auto & count : path_counts_) {
      count.store(0, std::memory_order_relaxed);
    }
  }

  void record(const MessageDecision & decision, ReceivePath receive_path)
  {
    evaluated_.fetch_add(1, std::memory_order_relaxed);
    total_ns_.fetch_add(decision.evaluation_time_ns, std::memory_order_relaxed);

    update_min(decision.evaluation_time_ns);
    update_max(decision.evaluation_time_ns);

    const size_t bucket = std::min(
      static_cast<size_t>(decision.evaluation_time_ns / kHistogramBucketWidthNs),
      kHistogramRegularBuckets);
    histogram_[bucket].fetch_add(1, std::memory_order_relaxed);

    switch (decision.action) {
      case MessageAction::PASS:
        passed_.fetch_add(1, std::memory_order_relaxed);
        break;
      case MessageAction::WARN:
        warned_.fetch_add(1, std::memory_order_relaxed);
        break;
      case MessageAction::DROP:
        dropped_.fetch_add(1, std::memory_order_relaxed);
        break;
      default:
        break;
    }

    const size_t path_index = static_cast<size_t>(receive_path);
    if (path_index < kPathCount) {
      path_counts_[path_index].fetch_add(1, std::memory_order_relaxed);
    }

    for (size_t index = 1; index < kReasonCount; ++index) {
      const auto reason = static_cast<ViolationReason>(index);
      if ((decision.violation_mask & violation_bit(reason)) != 0U) {
        reason_counts_[index].fetch_add(1, std::memory_order_relaxed);
      }
    }
  }

  void dump(Mode mode) const
  {
    const uint64_t evaluated = evaluated_.load(std::memory_order_relaxed);
    if (evaluated == 0) {
      return;
    }

    const uint64_t total_ns = total_ns_.load(std::memory_order_relaxed);
    const uint64_t min_ns = min_ns_.load(std::memory_order_relaxed);
    const uint64_t max_ns = max_ns_.load(std::memory_order_relaxed);
    const double mean_ns = static_cast<double>(total_ns) / static_cast<double>(evaluated);

    const char * stats_path = std::getenv("TIMEFENCE_STATS_FILE");
    const char * run_label = std::getenv("TIMEFENCE_RUN_LABEL");
    if (run_label == nullptr || run_label[0] == '\0') {
      run_label = "unlabeled";
    }

    FILE * output = stderr;
    bool close_output = false;
    bool write_header = false;

    if (stats_path != nullptr && stats_path[0] != '\0') {
      output = std::fopen(stats_path, "a+");
      if (output == nullptr) {
        std::fprintf(
          stderr,
          "[TimeFence ERROR] cannot open telemetry file=%s; writing summary to stderr.\n",
          stats_path);
        output = stderr;
      } else {
        close_output = true;
        if (std::fseek(output, 0, SEEK_END) == 0) {
          write_header = std::ftell(output) == 0;
        }
      }
    }

    if (write_header) {
      std::fprintf(
        output,
        "run_label,mode,evaluated,passed,warned,dropped,total_eval_ns,mean_eval_ns,"
        "min_eval_ns,p50_eval_ns,p95_eval_ns,p99_eval_ns,max_eval_ns,"
        "typed_count,serialized_count,dynamic_count,loaned_count,"
        "too_fast_count,too_slow_count,source_timestamp_regression_count,"
        "sequence_non_monotonic_count,unexpected_publisher_count,"
        "transport_delay_count,queue_age_count,payload_metadata_missing_count,"
        "sample_timestamp_non_monotonic_count,application_sequence_non_monotonic_count,"
        "sample_age_count,sample_in_future_count,sample_to_publish_delay_count,"
        "clock_unavailable_count,cohort_skew_count\n");
    }

    std::fprintf(
      output,
      "%s,%s,%llu,%llu,%llu,%llu,%llu,%.3f,%llu,%llu,%llu,%llu,%llu",
      run_label,
      mode_name(mode),
      static_cast<unsigned long long>(evaluated),
      static_cast<unsigned long long>(passed_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(warned_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(dropped_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(total_ns),
      mean_ns,
      static_cast<unsigned long long>(min_ns),
      static_cast<unsigned long long>(percentile_ns(evaluated, 50)),
      static_cast<unsigned long long>(percentile_ns(evaluated, 95)),
      static_cast<unsigned long long>(percentile_ns(evaluated, 99)),
      static_cast<unsigned long long>(max_ns));

    for (size_t index = 0; index < kPathCount; ++index) {
      std::fprintf(
        output, ",%llu",
        static_cast<unsigned long long>(
          path_counts_[index].load(std::memory_order_relaxed)));
    }
    for (size_t index = 1; index < kReasonCount; ++index) {
      std::fprintf(
        output, ",%llu",
        static_cast<unsigned long long>(
          reason_counts_[index].load(std::memory_order_relaxed)));
    }
    std::fprintf(output, "\n");

    std::fflush(output);
    if (close_output) {
      std::fclose(output);
    }
  }

private:
  void update_min(uint64_t value)
  {
    uint64_t current = min_ns_.load(std::memory_order_relaxed);
    while (
      value < current &&
      !min_ns_.compare_exchange_weak(
        current, value, std::memory_order_relaxed, std::memory_order_relaxed))
    {
    }
  }

  void update_max(uint64_t value)
  {
    uint64_t current = max_ns_.load(std::memory_order_relaxed);
    while (
      value > current &&
      !max_ns_.compare_exchange_weak(
        current, value, std::memory_order_relaxed, std::memory_order_relaxed))
    {
    }
  }

  uint64_t percentile_ns(uint64_t evaluated, uint64_t percentile) const
  {
    const uint64_t target = (evaluated * percentile + 99U) / 100U;
    uint64_t cumulative = 0;
    for (size_t index = 0; index < kHistogramBucketCount; ++index) {
      cumulative += histogram_[index].load(std::memory_order_relaxed);
      if (cumulative >= target) {
        if (index == kHistogramRegularBuckets) {
          return max_ns_.load(std::memory_order_relaxed);
        }
        return static_cast<uint64_t>(index + 1U) * kHistogramBucketWidthNs;
      }
    }
    return max_ns_.load(std::memory_order_relaxed);
  }

  uint64_t reason_count(ViolationReason reason) const
  {
    const size_t index = static_cast<size_t>(reason);
    return index < kReasonCount ? reason_counts_[index].load(std::memory_order_relaxed) : 0;
  }

  uint64_t path_count(ReceivePath path) const
  {
    const size_t index = static_cast<size_t>(path);
    return index < kPathCount ? path_counts_[index].load(std::memory_order_relaxed) : 0;
  }

  std::atomic<uint64_t> evaluated_{0};
  std::atomic<uint64_t> passed_{0};
  std::atomic<uint64_t> warned_{0};
  std::atomic<uint64_t> dropped_{0};
  std::atomic<uint64_t> total_ns_{0};
  std::atomic<uint64_t> min_ns_{std::numeric_limits<uint64_t>::max()};
  std::atomic<uint64_t> max_ns_{0};
  std::array<std::atomic<uint64_t>, kHistogramBucketCount> histogram_;
  std::array<std::atomic<uint64_t>, kReasonCount> reason_counts_;
  std::array<std::atomic<uint64_t>, kPathCount> path_counts_;
};

void dump_telemetry_at_exit();

class Engine
{
public:
  Engine()
  : log_pass_(parse_boolean_environment("TIMEFENCE_LOG_PASS", false)),
    log_violations_(parse_boolean_environment("TIMEFENCE_LOG_VIOLATIONS", true)),
    telemetry_enabled_(parse_telemetry_environment())
  {
    if (telemetry_enabled_) {
      std::atexit(dump_telemetry_at_exit);
    }

    const char * contract_path = std::getenv("TIMEFENCE_CONTRACT");
    if (contract_path == nullptr || contract_path[0] == '\0') {
      std::fprintf(
        stderr,
        "[TimeFence] TIMEFENCE_CONTRACT is not set; TimeFence is disabled.\n");
      return;
    }

    try {
      const YAML::Node root = YAML::LoadFile(contract_path);

      if (root["mode"]) {
        mode_ = parse_mode(root["mode"].as<std::string>());
      } else {
        mode_ = Mode::OBSERVE;
      }

      const char * mode_override = std::getenv("TIMEFENCE_MODE");
      if (mode_override != nullptr && mode_override[0] != '\0') {
        mode_ = parse_mode(mode_override);
      }

      const YAML::Node protected_topics = root["protected_topics"];
      if (!protected_topics || !protected_topics.IsSequence()) {
        throw std::runtime_error("protected_topics must be a YAML sequence");
      }

      for (const YAML::Node & topic_node : protected_topics) {
        TopicPolicy policy;
        policy.name = normalize_topic(topic_node["name"].as<std::string>().c_str());
        if (policy.name.empty()) {
          throw std::runtime_error("protected topic name cannot be empty");
        }

        const YAML::Node endpoint = topic_node["endpoint"];
        if (endpoint) {
          if (endpoint["reliability"]) {
            policy.endpoint.check_reliability = true;
            policy.endpoint.reliability =
              parse_reliability(endpoint["reliability"].as<std::string>());
          }
          if (endpoint["history"]) {
            policy.endpoint.check_history = true;
            policy.endpoint.history =
              parse_history(endpoint["history"].as<std::string>());
          }
          if (endpoint["depth"]) {
            policy.endpoint.check_depth = true;
            policy.endpoint.depth = endpoint["depth"].as<size_t>();
          }
        }

        const YAML::Node temporal = topic_node["temporal"];
        if (temporal) {
          if (temporal["expected_period_ms"]) {
            policy.temporal.expected_period_ms =
              temporal["expected_period_ms"].as<double>();
          }
          if (temporal["period_tolerance_ms"]) {
            policy.temporal.period_tolerance_ms =
              temporal["period_tolerance_ms"].as<double>();
          }
          if (temporal["maximum_transport_delay_ms"]) {
            policy.temporal.maximum_transport_delay_ms =
              temporal["maximum_transport_delay_ms"].as<double>();
          } else if (temporal["maximum_age_ms"]) {
            policy.temporal.maximum_transport_delay_ms =
              temporal["maximum_age_ms"].as<double>();
          }
          if (temporal["maximum_queue_age_ms"]) {
            policy.temporal.maximum_queue_age_ms =
              temporal["maximum_queue_age_ms"].as<double>();
          }
          if (temporal["enforce_sequence_order"]) {
            policy.temporal.enforce_sequence_order =
              temporal["enforce_sequence_order"].as<bool>();
          }
          if (temporal["enforce_source_timestamp_order"]) {
            policy.temporal.enforce_source_timestamp_order =
              temporal["enforce_source_timestamp_order"].as<bool>();
          }
          if (temporal["publisher_policy"]) {
            const std::string publisher_policy =
              lowercase(temporal["publisher_policy"].as<std::string>());
            if (publisher_policy == "pin_first") {
              policy.temporal.pin_first_publisher = true;
            } else if (publisher_policy == "any" || publisher_policy == "allow_any") {
              policy.temporal.pin_first_publisher = false;
            } else {
              throw std::runtime_error(
                      "unknown publisher_policy for " + policy.name + ": " + publisher_policy);
            }
          }
        }

        const YAML::Node payload = topic_node["payload"];
        if (payload) {
          if (payload["clock_domain"]) {
            policy.payload.clock_domain =
              parse_clock_domain(payload["clock_domain"].as<std::string>());
          }
          if (payload["clock_source"]) {
            policy.payload.clock_source = payload["clock_source"].as<bool>();
          }
          if (payload["extractor_library"]) {
            policy.payload.extractor_library =
              payload["extractor_library"].as<std::string>();
          }
          if (payload["require_metadata"]) {
            policy.payload.require_metadata = payload["require_metadata"].as<bool>();
          }
          if (payload["enforce_sample_timestamp_order"]) {
            policy.payload.enforce_sample_timestamp_order =
              payload["enforce_sample_timestamp_order"].as<bool>();
          }
          if (payload["enforce_application_sequence_order"]) {
            policy.payload.enforce_application_sequence_order =
              payload["enforce_application_sequence_order"].as<bool>();
          }
          if (payload["maximum_sample_age_ms"]) {
            policy.payload.maximum_sample_age_ms =
              payload["maximum_sample_age_ms"].as<double>();
          }
          if (payload["maximum_future_skew_ms"]) {
            policy.payload.maximum_future_skew_ms =
              payload["maximum_future_skew_ms"].as<double>();
          }
          if (payload["maximum_sample_to_publish_delay_ms"]) {
            policy.payload.maximum_sample_to_publish_delay_ms =
              payload["maximum_sample_to_publish_delay_ms"].as<double>();
          }
        }

        const YAML::Node actions = topic_node["actions"];
        if (actions) {
          if (actions["too_fast"]) {
            policy.actions.too_fast = parse_action(actions["too_fast"].as<std::string>());
          }
          if (actions["too_slow"]) {
            policy.actions.too_slow = parse_action(actions["too_slow"].as<std::string>());
          }
          if (actions["sequence_violation"]) {
            policy.actions.sequence_violation =
              parse_action(actions["sequence_violation"].as<std::string>());
          }
          if (actions["timestamp_regression"]) {
            policy.actions.timestamp_regression =
              parse_action(actions["timestamp_regression"].as<std::string>());
          }
          if (actions["unexpected_publisher"]) {
            policy.actions.unexpected_publisher =
              parse_action(actions["unexpected_publisher"].as<std::string>());
          }
          if (actions["transport_delay"]) {
            policy.actions.transport_delay =
              parse_action(actions["transport_delay"].as<std::string>());
          }
          if (actions["queue_age"]) {
            policy.actions.queue_age = parse_action(actions["queue_age"].as<std::string>());
          }
          if (actions["payload_metadata_missing"]) {
            policy.actions.payload_metadata_missing =
              parse_action(actions["payload_metadata_missing"].as<std::string>());
          }
          if (actions["sample_timestamp_violation"]) {
            policy.actions.sample_timestamp_violation =
              parse_action(actions["sample_timestamp_violation"].as<std::string>());
          }
          if (actions["application_sequence_violation"]) {
            policy.actions.application_sequence_violation =
              parse_action(actions["application_sequence_violation"].as<std::string>());
          }
          if (actions["sample_age"]) {
            policy.actions.sample_age = parse_action(actions["sample_age"].as<std::string>());
          }
          if (actions["sample_in_future"]) {
            policy.actions.sample_in_future =
              parse_action(actions["sample_in_future"].as<std::string>());
          }
          if (actions["sample_to_publish_delay"]) {
            policy.actions.sample_to_publish_delay =
              parse_action(actions["sample_to_publish_delay"].as<std::string>());
          }
          if (actions["clock_unavailable"]) {
            policy.actions.clock_unavailable =
              parse_action(actions["clock_unavailable"].as<std::string>());
          }
          if (actions["cohort_skew"]) {
            policy.actions.cohort_skew =
              parse_action(actions["cohort_skew"].as<std::string>());
          }
        }

        load_payload_extractor(policy);
        topics_.insert_or_assign(policy.name, std::move(policy));
      }

      const YAML::Node cohorts = root["cohorts"];
      if (cohorts) {
        if (!cohorts.IsSequence()) {
          throw std::runtime_error("cohorts must be a YAML sequence");
        }
        for (const YAML::Node & cohort_node : cohorts) {
          CohortPolicy cohort;
          cohort.name = cohort_node["name"].as<std::string>();
          cohort.maximum_skew_ms = cohort_node["maximum_skew_ms"].as<double>();
          if (cohort.maximum_skew_ms < 0.0) {
            throw std::runtime_error("negative maximum_skew_ms for cohort " + cohort.name);
          }
          if (cohort_node["action"]) {
            cohort.action = parse_action(cohort_node["action"].as<std::string>());
          }
          const YAML::Node cohort_topics = cohort_node["topics"];
          if (!cohort_topics || !cohort_topics.IsSequence() || cohort_topics.size() < 2) {
            throw std::runtime_error("cohort " + cohort.name + " needs at least two topics");
          }
          const size_t cohort_index = cohorts_.size();
          for (const YAML::Node & topic_value : cohort_topics) {
            const std::string topic = normalize_topic(topic_value.as<std::string>().c_str());
            if (topics_.find(topic) == topics_.end()) {
              throw std::runtime_error(
                      "cohort " + cohort.name + " references unprotected topic " + topic);
            }
            cohort.topics.push_back(topic);
            topic_to_cohorts_[topic].push_back(cohort_index);
          }
          cohorts_.push_back(std::move(cohort));
        }
      }

      std::fprintf(
        stderr,
        "[TimeFence] loaded contract=%s mode=%s protected_topics=%zu cohorts=%zu telemetry=%s\n",
        contract_path,
        mode_name(mode_),
        topics_.size(),
        cohorts_.size(),
        telemetry_enabled_ ? "aggregate" : "off");
    } catch (const std::exception & error) {
      mode_ = Mode::DISABLED;
      topics_.clear();
      std::fprintf(
        stderr,
        "[TimeFence ERROR] failed to load contract=%s error=%s; TimeFence disabled.\n",
        contract_path,
        error.what());
    }
  }

  Mode mode() const
  {
    return mode_;
  }

  bool log_pass() const
  {
    return log_pass_;
  }

  bool log_violations() const
  {
    return log_violations_;
  }

  bool telemetry_enabled() const
  {
    return telemetry_enabled_;
  }

  const TopicPolicy * find(const char * topic_name) const
  {
    const auto iterator = topics_.find(normalize_topic(topic_name));
    if (iterator == topics_.end()) {
      return nullptr;
    }
    return &iterator->second;
  }

  void update_ros_clock(int64_t now_ns)
  {
    if (now_ns > 0) {
      ros_now_ns_.store(now_ns, std::memory_order_release);
    }
  }

  int64_t clock_now_ns(
    ClockDomain domain,
    int64_t local_steady_ns,
    int64_t local_system_ns,
    bool & available) const
  {
    available = true;
    switch (domain) {
      case ClockDomain::STEADY:
        return local_steady_ns;
      case ClockDomain::SYSTEM:
        return local_system_ns;
      case ClockDomain::ROS: {
          const int64_t ros_now = ros_now_ns_.load(std::memory_order_acquire);
          available = ros_now > 0;
          return ros_now;
        }
      case ClockDomain::RELATIVE:
        available = false;
        return 0;
      default:
        available = false;
        return 0;
    }
  }

  void evaluate_and_commit_cohorts(
    const std::string & topic_name,
    int64_t sample_time_ns,
    MessageDecision & decision,
    Mode mode)
  {
    const auto mapping = topic_to_cohorts_.find(topic_name);
    if (mapping == topic_to_cohorts_.end() || sample_time_ns <= 0) {
      return;
    }

    // A receive-side firewall cannot wait for a future counterpart without
    // stalling the executor. We therefore reject only a sample that is older
    // than an already accepted member of its cohort by more than the allowed
    // skew. A leading sample is provisionally accepted; the lagging sample is
    // checked when it arrives. The later LF verification gate will provide
    // atomic cohort release.
    std::lock_guard<std::mutex> guard(cohort_mutex_);
    for (const size_t cohort_index : mapping->second) {
      CohortPolicy & cohort = cohorts_.at(cohort_index);
      double maximum_lag_ms = 0.0;

      for (const std::string & member : cohort.topics) {
        if (member == topic_name) {
          continue;
        }
        const auto latest = cohort.latest_sample_ns.find(member);
        if (latest == cohort.latest_sample_ns.end()) {
          continue;
        }
        if (latest->second > sample_time_ns) {
          maximum_lag_ms = std::max(
            maximum_lag_ms,
            static_cast<double>(latest->second - sample_time_ns) / 1.0e6);
        }
      }

      decision.cohort_skew_ms = std::max(decision.cohort_skew_ms, maximum_lag_ms);
      if (maximum_lag_ms > cohort.maximum_skew_ms) {
        apply_violation(
          decision, ViolationReason::COHORT_SKEW, cohort.action, mode);
      }
    }

    if (decision.action != MessageAction::DROP) {
      for (const size_t cohort_index : mapping->second) {
        cohorts_.at(cohort_index).latest_sample_ns[topic_name] = sample_time_ns;
      }
    }
  }

  void record(const MessageDecision & decision, ReceivePath receive_path)
  {
    telemetry_.record(decision, receive_path);
  }

  void dump_telemetry() const
  {
    telemetry_.dump(mode_);
  }

private:
  Mode mode_{Mode::DISABLED};
  bool log_pass_{false};
  bool log_violations_{true};
  bool telemetry_enabled_{false};
  std::unordered_map<std::string, TopicPolicy> topics_;
  std::vector<CohortPolicy> cohorts_;
  std::unordered_map<std::string, std::vector<size_t>> topic_to_cohorts_;
  std::mutex cohort_mutex_;
  std::atomic<int64_t> ros_now_ns_{0};
  Telemetry telemetry_;
};

Engine & engine()
{
  // Intentionally never destroyed. This keeps atexit telemetry independent
  // of static destruction order.
  static Engine * instance = new Engine();
  return *instance;
}

void dump_telemetry_at_exit()
{
  engine().dump_telemetry();
}

const TopicPolicy * resolve_subscription_policy(
  const char * topic_name,
  SubscriptionState & state)
{
  uint8_t status = state.policy_status.load(std::memory_order_acquire);
  if (status == kPolicyUnprotected) {
    return nullptr;
  }
  if (status == kPolicyProtected) {
    return static_cast<const TopicPolicy *>(state.policy_cache);
  }

  const TopicPolicy * resolved = engine().find(topic_name);
  {
    std::lock_guard<std::mutex> guard(state.mutex);
    status = state.policy_status.load(std::memory_order_relaxed);
    if (status == kPolicyUnresolved) {
      state.policy_cache = resolved;
      state.policy_status.store(
        resolved == nullptr ? kPolicyUnprotected : kPolicyProtected,
        std::memory_order_release);
      return resolved;
    }
  }

  status = state.policy_status.load(std::memory_order_acquire);
  return status == kPolicyProtected ?
         static_cast<const TopicPolicy *>(state.policy_cache) : nullptr;
}

}  // namespace

Mode current_mode()
{
  return engine().mode();
}

const char * mode_name(Mode mode)
{
  switch (mode) {
    case Mode::DISABLED:
      return "disabled";
    case Mode::OBSERVE:
      return "observe";
    case Mode::ENFORCE:
      return "enforce";
    default:
      return "unknown";
  }
}

bool is_protected_topic(const char * topic_name)
{
  return engine().find(topic_name) != nullptr;
}

bool is_protected_subscription(
  const char * topic_name,
  SubscriptionState & state)
{
  if (engine().mode() == Mode::DISABLED) {
    return false;
  }
  return resolve_subscription_policy(topic_name, state) != nullptr;
}

EndpointCheckResult check_endpoint_qos(
  const char * topic_name,
  const rmw_qos_profile_t & qos)
{
  EndpointCheckResult result;
  const TopicPolicy * policy = engine().find(topic_name);
  if (policy == nullptr) {
    return result;
  }

  result.protected_topic = true;
  std::vector<std::string> reasons;

  if (
    policy->endpoint.check_reliability &&
    qos.reliability != policy->endpoint.reliability)
  {
    reasons.emplace_back("reliability");
  }

  if (
    policy->endpoint.check_history &&
    qos.history != policy->endpoint.history)
  {
    reasons.emplace_back("history");
  }

  if (
    policy->endpoint.check_depth &&
    qos.depth != policy->endpoint.depth)
  {
    reasons.emplace_back("depth");
  }

  result.compliant = reasons.empty();
  result.should_block =
    !result.compliant && engine().mode() == Mode::ENFORCE;
  result.reason = result.compliant ? "allowed" : join_reasons(reasons);
  return result;
}

MessageDecision evaluate_message(
  const char * topic_name,
  const rmw_message_info_t & message_info,
  const void * ros_message,
  SubscriptionState & state,
  ReceivePath receive_path)
{
  MessageDecision decision;

  Engine & current_engine = engine();
  const Mode mode = current_engine.mode();
  const TopicPolicy * policy = resolve_subscription_policy(topic_name, state);
  if (policy == nullptr || mode == Mode::DISABLED) {
    return decision;
  }

  decision.protected_topic = true;
  const int64_t evaluation_start_ns = steady_now_ns();
  const int64_t local_steady_ns = evaluation_start_ns;
  const int64_t local_system_ns = system_now_ns();
  const int64_t source_ns = message_info.source_timestamp;
  const int64_t dds_receive_ns = message_info.received_timestamp;
  const int64_t sequence = message_info.publication_sequence_number;

  PayloadMetadataV1 payload_metadata;
  bool payload_metadata_available = false;
  if (policy->payload.extractor != nullptr && ros_message != nullptr) {
    payload_metadata.abi_version = kPayloadMetadataAbiVersion;
    payload_metadata.valid_mask = 0;
    const int extractor_result = policy->payload.extractor(ros_message, &payload_metadata);
    payload_metadata_available =
      extractor_result == 0 &&
      payload_metadata.abi_version == kPayloadMetadataAbiVersion &&
      payload_metadata.valid_mask != 0U;
  }

  decision.payload_metadata_available = payload_metadata_available;
  if (payload_metadata_available) {
    if ((payload_metadata.valid_mask & kPayloadHasSampleTime) != 0U) {
      decision.sample_time_ns = payload_metadata.sample_time_ns;
    }
    if ((payload_metadata.valid_mask & kPayloadHasPublishTime) != 0U) {
      decision.payload_publish_time_ns = payload_metadata.publish_time_ns;
    }
    if ((payload_metadata.valid_mask & kPayloadHasApplicationSequence) != 0U) {
      decision.application_sequence = payload_metadata.application_sequence;
    }
  }

  const bool extracted_sample_time =
    payload_metadata_available &&
    (payload_metadata.valid_mask & kPayloadHasSampleTime) != 0U;
  if (policy->payload.clock_source && extracted_sample_time) {
    current_engine.update_ros_clock(payload_metadata.sample_time_ns);
  }

  bool unexpected_publisher = false;

  {
    std::lock_guard<std::mutex> guard(state.mutex);

    unexpected_publisher =
      policy->temporal.pin_first_publisher &&
      state.publisher_pinned &&
      !gids_equal(message_info.publisher_gid, state.allowed_publisher_gid);

    if (unexpected_publisher) {
      apply_violation(
        decision,
        ViolationReason::UNEXPECTED_PUBLISHER,
        policy->actions.unexpected_publisher,
        mode);
    }

    // Compare sequence, source timestamp, and period only against the
    // pinned and previously accepted stream.
    if (!unexpected_publisher && state.initialized) {
      decision.inter_arrival_ms =
        static_cast<double>(local_steady_ns - state.last_accepted_steady_time_ns) / 1.0e6;

      if (
        policy->temporal.expected_period_ms > 0.0 &&
        policy->temporal.period_tolerance_ms >= 0.0)
      {
        const double minimum_period_ms = std::max(
          0.0,
          policy->temporal.expected_period_ms - policy->temporal.period_tolerance_ms);
        const double maximum_period_ms =
          policy->temporal.expected_period_ms + policy->temporal.period_tolerance_ms;

        if (decision.inter_arrival_ms < minimum_period_ms) {
          apply_violation(
            decision, ViolationReason::TOO_FAST, policy->actions.too_fast, mode);
        } else if (decision.inter_arrival_ms > maximum_period_ms) {
          apply_violation(
            decision, ViolationReason::TOO_SLOW, policy->actions.too_slow, mode);
        }
      }

      if (
        policy->temporal.enforce_sequence_order &&
        sequence <= state.last_seen_sequence)
      {
        apply_violation(
          decision,
          ViolationReason::SEQUENCE_NON_MONOTONIC,
          policy->actions.sequence_violation,
          mode);
      }

      if (
        policy->temporal.enforce_source_timestamp_order &&
        source_ns > 0 &&
        state.last_seen_source_timestamp_ns > 0 &&
        source_ns < state.last_seen_source_timestamp_ns)
      {
        apply_violation(
          decision,
          ViolationReason::SOURCE_TIMESTAMP_REGRESSION,
          policy->actions.timestamp_regression,
          mode);
      }
    }

    if (source_ns > 0 && dds_receive_ns > 0) {
      decision.transport_delay_ms =
        static_cast<double>(dds_receive_ns - source_ns) / 1.0e6;

      if (
        policy->temporal.maximum_transport_delay_ms > 0.0 &&
        (decision.transport_delay_ms < 0.0 ||
        decision.transport_delay_ms > policy->temporal.maximum_transport_delay_ms))
      {
        apply_violation(
          decision,
          ViolationReason::TRANSPORT_DELAY,
          policy->actions.transport_delay,
          mode);
      }
    }

    if (dds_receive_ns > 0) {
      decision.queue_age_ms =
        static_cast<double>(local_system_ns - dds_receive_ns) / 1.0e6;

      if (
        policy->temporal.maximum_queue_age_ms > 0.0 &&
        (decision.queue_age_ms < 0.0 ||
        decision.queue_age_ms > policy->temporal.maximum_queue_age_ms))
      {
        apply_violation(
          decision,
          ViolationReason::QUEUE_AGE,
          policy->actions.queue_age,
          mode);
      }
    }

    const bool has_sample_time =
      payload_metadata_available &&
      (payload_metadata.valid_mask & kPayloadHasSampleTime) != 0U;
    const bool has_publish_time =
      payload_metadata_available &&
      (payload_metadata.valid_mask & kPayloadHasPublishTime) != 0U;
    const bool has_application_sequence =
      payload_metadata_available &&
      (payload_metadata.valid_mask & kPayloadHasApplicationSequence) != 0U;

    if (policy->payload.require_metadata && !payload_metadata_available) {
      apply_violation(
        decision,
        ViolationReason::PAYLOAD_METADATA_MISSING,
        policy->actions.payload_metadata_missing,
        mode);
    }

    if (has_sample_time) {
      if (
        policy->payload.enforce_sample_timestamp_order &&
        state.payload_initialized &&
        payload_metadata.sample_time_ns < state.last_seen_sample_timestamp_ns)
      {
        apply_violation(
          decision,
          ViolationReason::SAMPLE_TIMESTAMP_NON_MONOTONIC,
          policy->actions.sample_timestamp_violation,
          mode);
      }

      if (!policy->payload.clock_source) {
        bool clock_available = false;
        const int64_t sample_clock_now_ns = current_engine.clock_now_ns(
          policy->payload.clock_domain, local_steady_ns, local_system_ns, clock_available);

        const bool age_check_requested =
          policy->payload.maximum_sample_age_ms > 0.0 ||
          policy->payload.maximum_future_skew_ms >= 0.0;

        if (!clock_available && age_check_requested) {
          apply_violation(
            decision,
            ViolationReason::CLOCK_UNAVAILABLE,
            policy->actions.clock_unavailable,
            mode);
        } else if (clock_available) {
          decision.sample_age_ms =
            static_cast<double>(sample_clock_now_ns - payload_metadata.sample_time_ns) / 1.0e6;

          if (
            policy->payload.maximum_future_skew_ms >= 0.0 &&
            decision.sample_age_ms < -policy->payload.maximum_future_skew_ms)
          {
            apply_violation(
              decision,
              ViolationReason::SAMPLE_IN_FUTURE,
              policy->actions.sample_in_future,
              mode);
          }

          if (
            policy->payload.maximum_sample_age_ms > 0.0 &&
            decision.sample_age_ms > policy->payload.maximum_sample_age_ms)
          {
            apply_violation(
              decision,
              ViolationReason::SAMPLE_AGE,
              policy->actions.sample_age,
              mode);
          }
        }
      }
    }

    if (
      has_application_sequence &&
      policy->payload.enforce_application_sequence_order &&
      state.payload_initialized &&
      payload_metadata.application_sequence <= state.last_seen_application_sequence)
    {
      apply_violation(
        decision,
        ViolationReason::APPLICATION_SEQUENCE_NON_MONOTONIC,
        policy->actions.application_sequence_violation,
        mode);
    }

    if (has_sample_time && has_publish_time) {
      decision.sample_to_publish_delay_ms =
        static_cast<double>(
        payload_metadata.publish_time_ns - payload_metadata.sample_time_ns) / 1.0e6;
      if (
        policy->payload.maximum_sample_to_publish_delay_ms > 0.0 &&
        (decision.sample_to_publish_delay_ms < 0.0 ||
        decision.sample_to_publish_delay_ms >
        policy->payload.maximum_sample_to_publish_delay_ms))
      {
        apply_violation(
          decision,
          ViolationReason::SAMPLE_TO_PUBLISH_DELAY,
          policy->actions.sample_to_publish_delay,
          mode);
      }
    }

    if (has_sample_time && !policy->payload.clock_source) {
      current_engine.evaluate_and_commit_cohorts(
        policy->name, payload_metadata.sample_time_ns, decision, mode);
    }

    if (decision.action == MessageAction::DROP) {
      ++state.dropped_count;
    } else {
      if (decision.action == MessageAction::WARN) {
        ++state.warned_count;
      } else {
        ++state.accepted_count;
      }

      // An unexpected publisher is never allowed to replace the pinned
      // stream's state, even in observe mode.
      if (!unexpected_publisher) {
        if (policy->temporal.pin_first_publisher && !state.publisher_pinned) {
          state.allowed_publisher_gid = message_info.publisher_gid;
          state.publisher_pinned = true;
        }

        state.initialized = true;
        state.last_seen_sequence = sequence;
        state.last_seen_source_timestamp_ns = source_ns;
        state.last_accepted_steady_time_ns = local_steady_ns;

        if (payload_metadata_available) {
          if ((payload_metadata.valid_mask & kPayloadHasSampleTime) != 0U) {
            state.last_seen_sample_timestamp_ns = payload_metadata.sample_time_ns;
          }
          if ((payload_metadata.valid_mask & kPayloadHasApplicationSequence) != 0U) {
            state.last_seen_application_sequence = payload_metadata.application_sequence;
          }
          state.payload_initialized = true;
        }
      }
    }
  }

  const bool should_log =
    (decision.action == MessageAction::PASS && current_engine.log_pass()) ||
    (decision.action != MessageAction::PASS && current_engine.log_violations());

  if (should_log) {
    const std::string publisher_gid = gid_to_hex(message_info.publisher_gid);
    std::fprintf(
      stderr,
      "[TimeFence MESSAGE][%s] "
      "topic=%s seq=%lld source_ns=%lld dds_receive_ns=%lld "
      "inter_arrival_ms=%.3f transport_delay_ms=%.3f queue_age_ms=%.3f "
      "sample_ns=%lld app_seq=%llu sample_age_ms=%.3f sample_to_publish_ms=%.3f "
      "cohort_skew_ms=%.3f publisher_gid=%s verdict=%s primary_reason=%s "
      "violation_mask=0x%08x\n",
      mode_name(mode),
      topic_name != nullptr ? topic_name : "<null>",
      static_cast<long long>(sequence),
      static_cast<long long>(source_ns),
      static_cast<long long>(dds_receive_ns),
      decision.inter_arrival_ms,
      decision.transport_delay_ms,
      decision.queue_age_ms,
      static_cast<long long>(decision.sample_time_ns),
      static_cast<unsigned long long>(decision.application_sequence),
      decision.sample_age_ms,
      decision.sample_to_publish_delay_ms,
      decision.cohort_skew_ms,
      publisher_gid.c_str(),
      message_action_name(decision.action),
      violation_reason_name(decision.reason),
      decision.violation_mask);
  }

  if (current_engine.telemetry_enabled()) {
    const int64_t evaluation_end_ns = steady_now_ns();
    decision.evaluation_time_ns = evaluation_end_ns > evaluation_start_ns ?
      static_cast<uint64_t>(evaluation_end_ns - evaluation_start_ns) : 0U;
    current_engine.record(decision, receive_path);
  }

  return decision;
}

}  // namespace timefence
}  // namespace rmw_fastrtps_shared_cpp
