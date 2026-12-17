# TimeFence

**Runtime Temporal Integrity Enforcement and Recovery in UAV Systems**  
TimeFence implementation accompanying DATE 2027 (Design, Automation and Test in Europe) paper with the same title.

TimeFence is a temporal integrity enforcement framework for ROS 2. It checks incoming messages against configurable timing contracts before delivering them to protected application nodes. The framework complements DDS QoS and application-level synchronization by checking publisher continuity, message progression, freshness, and delivery rate. Its enforcement architecture can be adapted to different ROS 2 middleware implementations.

## Contents

- [Architecture](#architecture)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Timing contracts](#timing-contracts)
- [Protecting an existing application](#protecting-an-existing-application)
- [Message metadata extractors](#message-metadata-extractors)
- [Clock domains and synchronization](#clock-domains-and-synchronization)
- [Using other DDS implementations](#using-other-dds-implementations)
- [Recovery integration](#recovery-integration)
- [Citation](#citation)

## Architecture

```mermaid
flowchart LR
    P[ROS 2 publisher] --> D[DDS middleware]
    D --> T[TimeFence receive gate]
    Y[YAML contract] --> T
    M[Sample metadata extractor] --> T
    T -->|PASS or WARN| A[Application subscriber]
    T -->|DROP| L[Violation log]
    A --> R[Availability watchdog]
    R --> F[Application recovery policy]
```

TimeFence operates in the RMW receive path. In the Fast DDS integration, each protected subscription maintains state for its accepted publisher, sequence, timestamps and delivery intervals. A rejected message is consumed by the middleware but is not delivered as a successful take to the application. A warning permits delivery. The timing state is advanced on admitted messages from the expected publisher, not on dropped messages.

The threat model covers temporal manipulation of already finalized observations (delay, drift, replay, reorder, freeze, and jitter/burst delivery). It assumes that original sample contents and acquisition metadata are trustworthy. A publisher GID establishes continuity of the selected association, rather than cryptographic proof of the publisher's identity. Configure trusted startup and use SROS 2 where appropriate.

### Repository structure

```text
TimeFence/
├── README.md
├── contracts/
│   ├── transport.yaml          # Generic transport-level protection
│   ├── camera_lidar.yaml       # Stamped camera and LiDAR, system clock
│   ├── camera_lidar_sim.yaml   # Stamped sensors, ROS simulation clock
│   └── coordination.yaml       # Stamped coordination updates
├── docs/
│   └── rmw_base_commit.txt     # Upstream source revision
└── src/
    ├── rmw_fastrtps/           # Modified ROS 2 Jazzy RMW packages
    ├── timefence_sensor_extractors/
    └── timefence_pose_extractor/
```

The policy engine is in [`timefence.cpp`](src/rmw_fastrtps/rmw_fastrtps_shared_cpp/src/timefence.cpp); the public policy and extractor interface is in [`timefence.hpp`](src/rmw_fastrtps/rmw_fastrtps_shared_cpp/include/rmw_fastrtps_shared_cpp/timefence.hpp). The Fast DDS receive integration is in [`rmw_take.cpp`](src/rmw_fastrtps/rmw_fastrtps_shared_cpp/src/rmw_take.cpp).

## Installation

### 1. Prerequisites

Use Ubuntu 24.04 LTS and ROS 2 Jazzy (64-bit). Install ROS 2 following the [official Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). The build below uses a local overlay and leaves the system ROS installation unchanged.

```bash
sudo apt update
sudo apt install -y build-essential cmake git \
  python3-colcon-common-extensions python3-rosdep libyaml-cpp-dev \
  ros-jazzy-rmw-fastrtps-cpp ros-jazzy-demo-nodes-cpp \
  ros-jazzy-ros2cli ros-jazzy-ros2topic
```

If rosdep has not been initialized, run `sudo rosdep init` once, then run `rosdep update` as your normal user.

### 2. Build TimeFence

Clone this repository using its GitHub clone URL, or download and extract it. Open a fresh terminal without any unrelated ROS workspace sourced. From the repository root (the directory containing `src/` and `contracts/`), run:

```bash
source /opt/ros/jazzy/setup.bash
export TF_ROOT="$(pwd -P)"
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install \
  --packages-up-to rmw_fastrtps_cpp timefence_sensor_extractors timefence_pose_extractor \
  --allow-overriding rmw_fastrtps_cpp rmw_fastrtps_shared_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF
```

For a transport-only build, use `--packages-up-to rmw_fastrtps_cpp` instead. The full command builds standard ROS message extractors as well. PX4 extractors are built conditionally when a compatible `px4_msgs` package is discoverable in the sourced build environment.

The bundled RMW fork is based on `rmw_fastrtps` version 8.4.4, upstream commit [`54d2240637f18e3ec710bb73c51c79abaf91ece4`](https://github.com/ros2/rmw_fastrtps/commit/54d2240637f18e3ec710bb73c51c79abaf91ece4). Use compatible Jazzy middleware dependencies and rebuild dependent packages if their ABI requires it. If colcon reports another intentional package override, review it before acknowledging it.

### 3. Activate and verify the overlay

Run this in each new terminal that launches a protected process (from the repository root):

```bash
export TF_ROOT="$(pwd -P)"
source /opt/ros/jazzy/setup.bash
source "$TF_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 pkg prefix rmw_fastrtps_cpp
ros2 pkg prefix rmw_fastrtps_shared_cpp
```

Both prefixes should be inside `$TF_ROOT/install`. For an additional library-path check:

```bash
ldd "$(ros2 pkg prefix rmw_fastrtps_cpp)/lib/librmw_fastrtps_cpp.so" \
  | grep rmw_fastrtps_shared_cpp
```

The resolved shared library should come from the TimeFence overlay. Select a contract using an absolute path, and launch the receiver in this environment:

```bash
export TIMEFENCE_CONTRACT="$TF_ROOT/contracts/transport.yaml"
export TIMEFENCE_MODE=enforce
export TIMEFENCE_LOG_PASS=1
export TIMEFENCE_LOG_VIOLATIONS=1
```

Check for `[TimeFence] loaded contract=... mode=enforce` on the receiver. The engine initializes when first accessed in a process. Restart the process after changing the contract or mode. A contract loading error disables enforcement in this implementation; treat successful loading and a functional admission test as mandatory before deployment.

## Quick start

Use a fresh, isolated ROS domain. This smoke test uses standard String messages and demonstrates the transport-level checks without sensors or simulators.

**Terminal 1 — receiver** (run the overlay activation commands above first):

```bash
export ROS_DOMAIN_ID=42
ros2 daemon stop
export TIMEFENCE_CONTRACT="$TF_ROOT/contracts/transport.yaml"
export TIMEFENCE_MODE=enforce
export TIMEFENCE_LOG_PASS=1
ros2 topic echo /timefence/demo std_msgs/msg/String \
  --qos-reliability reliable --qos-history keep_last --qos-depth 10
```

**Terminal 2 — publisher** (a new shell sourcing stock ROS 2):

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=42
ros2 topic pub /timefence/demo std_msgs/msg/String "{data: 'Hello TimeFence'}" \
  --rate 1 --qos-reliability reliable --qos-history keep_last --qos-depth 10
```

The receiver should display admitted messages and log `verdict=PASS` (or `WARN` if a warning policy fires). The nominal period is 1000 ms, with an allowable early-arrival tolerance of 200 ms.

To check rate enforcement, stop both processes, restart the receiver, then repeat the publisher command with `--rate 2`. Early updates should generate `verdict=DROP` with `primary_reason=too_fast`; other updates can still pass because the reference is the last admitted message. Restart the receiver between publisher sessions so the GID can be pinned again. Timing outcomes depend on scheduling and transport behavior.

Repeat in `observe` mode to measure violations without dropping them. For an unmodified ROS baseline, run the receiver in a separate clean shell sourcing only `/opt/ros/jazzy/setup.bash` with the same QoS, domain and traffic.

### Runtime configuration

| Variable | Values / purpose |
| --- | --- |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` for the bundled native integration |
| `TIMEFENCE_CONTRACT` | Absolute path to a YAML contract |
| `TIMEFENCE_MODE` | `enforce`, `observe`, `disabled`; overrides the YAML mode |
| `TIMEFENCE_LOG_PASS` | `1` logs PASS messages (default off) |
| `TIMEFENCE_LOG_VIOLATIONS` | `1` logs WARN/DROP messages (default on) |
| `TIMEFENCE_TELEMETRY` | `aggregate` enables evaluation statistics |
| `TIMEFENCE_STATS_FILE` | Optional output path for statistics; unique per process |
| `TIMEFENCE_RUN_LABEL` | Optional label for statistics |

## Timing contracts

The YAML contract is loaded per process. Each entry under `protected_topics` uses the fully resolved ROS topic name (including namespace). Unlisted topics pass through the normal RMW path. The examples use milliseconds for configured time bounds and nanoseconds for extracted message timestamps.

| Example | Message type / assumptions |
| --- | --- |
| [`transport.yaml`](contracts/transport.yaml) | Any compatible message; 1 Hz DDS transport checks |
| [`camera_lidar.yaml`](contracts/camera_lidar.yaml) | Image and PointCloud2; 10 Hz; system-clock acquisition timestamps |
| [`camera_lidar_sim.yaml`](contracts/camera_lidar_sim.yaml) | Image and PointCloud2; 10 Hz; trusted ROS `/clock` |
| [`coordination.yaml`](contracts/coordination.yaml) | PoseStamped; 20 Hz; system-clock acquisition timestamps |

All example values are illustrative; measure and tune them for your application. The schema is shared across examples.

### Complete example: protecting one stamped camera stream

```yaml
version: 3
mode: enforce
protected_topics:
  - name: /camera/image_raw
    endpoint:
      reliability: best_effort
      history: keep_last
      depth: 10
    temporal:
      publisher_policy: pin_first
      enforce_sequence_order: true
      enforce_source_timestamp_order: true
      expected_period_ms: 100.0
      period_tolerance_ms: 40.0
    payload:
      extractor_library: libtimefence_image_extractor.so
      clock_domain: system
      require_metadata: true
      enforce_sample_timestamp_order: true
      maximum_sample_age_ms: 200.0
      maximum_future_skew_ms: 20.0
    actions:
      unexpected_publisher: drop
      sequence_violation: drop
      timestamp_regression: drop
      too_fast: drop
      too_slow: warn
      payload_metadata_missing: drop
      sample_timestamp_violation: drop
      sample_age: drop
      sample_in_future: drop
      clock_unavailable: drop
```

This config expects a 10 Hz camera, admits intervals of at least 60 ms, warns for intervals greater than 140 ms, and permits sample age in the range −20 to 200 ms. Other enabled conditions must also pass. The first accepted sample initializes the order and rate state. `pin_first` requires the first admitted publisher to be trusted; restart the subscriber following an authorized publisher replacement.

### Contract parameter reference

| Section / key | Meaning |
| --- | --- |
| `mode` | `enforce` applies drop policies; `observe` logs instead of dropping; `disabled` bypasses message enforcement |
| `protected_topics[].name` | Exact resolved topic name |
| `endpoint.reliability` | `reliable` or `best_effort` |
| `endpoint.history` | `keep_last` or `keep_all` |
| `endpoint.depth` | Expected QoS history depth; use the actual application setting |
| `temporal.publisher_policy` | `pin_first` pins the first admitted publisher GID; `any` disables pinning |
| `temporal.enforce_sequence_order` | Require increasing DDS publication sequence numbers |
| `temporal.enforce_source_timestamp_order` | Reject decreasing DDS source timestamps |
| `temporal.expected_period_ms` | Nominal period P = 1000 / frequency in Hz; zero disables rate check |
| `temporal.period_tolerance_ms` | Tolerance η, recommended 0 ≤ η < P |
| `temporal.maximum_transport_delay_ms` | DDS source-to-reception bound, when timestamps are available; zero disables |
| `temporal.maximum_queue_age_ms` | DDS reception-to-take bound, when reception timestamp is available; zero disables |
| `payload.extractor_library` | Shared library name or absolute path matching the receiver's message type |
| `payload.clock_domain` | `system`, `steady`, `ros`, or `relative` |
| `payload.clock_source` | Feed extracted time to the process-local ROS clock reference (e.g., `/clock`) |
| `payload.require_metadata` | Check that the extractor returns valid metadata; set its action to `drop` to reject failures |
| `payload.enforce_sample_timestamp_order` | Reject decreasing acquisition timestamps in this implementation |
| `payload.enforce_application_sequence_order` | Require increasing source application sequences when the extractor supplies them |
| `payload.maximum_sample_age_ms` | Maximum acquisition age Amax; zero disables |
| `payload.maximum_future_skew_ms` | Future timestamp tolerance ε; negative disables |
| `payload.maximum_sample_to_publish_delay_ms` | Bound sample-to-publication time when both fields are extracted; zero disables |
| `actions` | Per-violation `drop`, `warn`, or `pass` |
| `cohorts` | Optional cross-topic timestamp lag checks |

The four core requirements are publisher continuity, message order, freshness and rate. DDS source timestamps and publication sequences describe transport publication; use payload metadata to check original sample progression and age. Timestamp checks in the bundled code reject regressions (equal timestamps are permitted); if strict sample-time progression is required, validate and adapt that comparison in the engine. Source sequence validation is particularly useful for repeated observations when the message type carries a genuine acquisition sequence. Missing metadata and clock policies default to warning; use explicit drop policies when they are required.

The `endpoint` section is optional. In the Fast DDS static RMW, enforced QoS mismatches block endpoint creation. Configure both endpoints appropriately if both use the modified middleware. Omitting the section avoids checking exact QoS settings while leaving temporal rules enabled.

### Actions

Set actions per topic. Supported keys are `unexpected_publisher`, `sequence_violation`, `timestamp_regression`, `too_fast`, `too_slow`, `transport_delay`, `queue_age`, `payload_metadata_missing`, `sample_timestamp_violation`, `application_sequence_violation`, `sample_age`, `sample_in_future`, `sample_to_publish_delay`, `clock_unavailable`, and `cohort_skew`. Drop takes precedence over warning when multiple policies fire in enforce mode. A warning delivers the sample.

### Optional cross-stream lag check

For related streams in the same process and clock domain, add this top-level entry after the topic definitions:

```yaml
cohorts:
  - name: camera_lidar
    topics: [/camera/image_raw, /lidar/points]
    maximum_skew_ms: 100.0
    action: drop
```

This compares an incoming sample against the latest accepted related samples, rejecting excessive lag according to the configured action. It is not a buffer-based pair matcher. Use it only when the applications consume both streams in the same process and their timestamps share a comparable clock.

## Protecting an existing application

1. Identify the fully resolved topic name, message type and QoS using the application's configuration or ROS graph tools.
2. Measure its nominal update rate, variation in accepted delivery intervals, and sample ages in representative benign conditions. Choose bounds according to application deadlines and clock uncertainty, not just observed averages.
3. Copy and edit a contract from `contracts/`. Choose the extractor for the actual receiver message representation if checking acquisition metadata. Set `drop` for required checks and `warn` for recoverable late updates.
4. Source the TimeFence overlay in the receiver's launch environment. Set the contract path and start in `observe` mode while tuning. Verify the loaded policy and PASS/WARN records.
5. Switch to `enforce`, restart the receiver, and check that compliant messages are delivered and selected test violations are dropped. Ensure all paths that consume protected inputs pass through the modified receiver middleware; disable intra-process delivery for such paths or enforce equivalent rules separately.
6. Connect the admitted streams to the existing application and implement availability handling appropriate to the system.

Example for a C++ camera–LiDAR subscriber launched from its own sourced application overlay:

```bash
source /opt/ros/jazzy/setup.bash
source "$TF_ROOT/install/setup.bash"
# Source your application's overlay here, if needed.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export TIMEFENCE_CONTRACT="$TF_ROOT/contracts/camera_lidar.yaml"
export TIMEFENCE_MODE=enforce
export TIMEFENCE_LOG_VIOLATIONS=1
```

Launch your existing application using its normal `ros2 run` or `ros2 launch` command in that shell. Verify that any application overlay has not shadowed the TimeFence RMW. Adjust `/camera/image_raw`, `/lidar/points` and the example QoS to match your driver and subscriber.

### Synchronization and fusion

TimeFence filters individual messages before downstream synchronization. A perception application can use ROS 2 `message_filters` (e.g., ApproximateTime) to pair admitted camera and LiDAR messages and then perform its usual sensor fusion. Synchronization constrains the disparity between paired observations; TimeFence separately constrains their temporal validity and age. A synchronized pair can still be stale. Coordination applications can consume admitted state updates directly.

## Message metadata extractors

Extractors are shared libraries loaded by `dlopen`. The overlay setup adds the installed library directories to the runtime search path. The example contracts therefore use portable library basenames rather than machine-specific paths. To use an absolute path instead:

```bash
ros2 pkg prefix timefence_sensor_extractors
ls "$(ros2 pkg prefix timefence_sensor_extractors)/lib/"libtimefence_*_extractor.so
ls "$(ros2 pkg prefix timefence_pose_extractor)/lib/libtimefence_pose_stamped_extractor.so"
```

| ROS message type | Library basename |
| --- | --- |
| `sensor_msgs/msg/Image` | `libtimefence_image_extractor.so` |
| `sensor_msgs/msg/PointCloud2` | `libtimefence_pointcloud2_extractor.so` |
| `sensor_msgs/msg/LaserScan` | `libtimefence_laserscan_extractor.so` |
| `sensor_msgs/msg/Imu` | `libtimefence_imu_extractor.so` |
| `sensor_msgs/msg/NavSatFix` | `libtimefence_navsatfix_extractor.so` |
| `nav_msgs/msg/Odometry` | `libtimefence_odometry_extractor.so` |
| `geometry_msgs/msg/PoseStamped` | `libtimefence_pose_stamped_extractor.so` |
| `rosgraph_msgs/msg/Clock` | `libtimefence_clock_extractor.so` |

The conditional PX4 extractors follow the same naming convention: `libtimefence_px4_<type>_extractor.so`, where `<type>` is `vehicle_local_position`, `vehicle_odometry`, `vehicle_attitude`, `vehicle_global_position`, `sensor_gps`, or `vehicle_imu`. They convert microseconds to nanoseconds and expose the available sample/publication timestamps. Use the PX4 clock semantics described below.

### Adding a custom message type

Use [`image_extractor.cpp`](src/timefence_sensor_extractors/src/image_extractor.cpp) as a template. The extractor exports this C-linkage function:

```cpp
extern "C" int timefence_extract_payload_metadata_v1(
  const void * ros_message,
  rmw_fastrtps_shared_cpp::timefence::PayloadMetadataV1 * output);
```

Return `0` for successful extraction; otherwise return a nonzero value. Set `abi_version` to `kPayloadMetadataAbiVersion` and set `valid_mask` bits for fields actually available: `kPayloadHasSampleTime`, `kPayloadHasPublishTime`, and `kPayloadHasApplicationSequence`. Populate times in nanoseconds and the genuine source sequence if present. Build the extractor as a shared library against the TimeFence interface and message type, then add its library name or path to the topic contract.

**Representation requirement:** the bundled extractors cast the input pointer to the generated C++ message type. Use ordinary typed C++ subscribers (`rclcpp`) with these libraries. Do not use these payload contracts with Python/C message storage, a differently typed subscriber, or serialized/dynamic receive buffers without an extractor adapted to that representation. A transport-only contract does not require a typed payload extractor. Verify every receive path used by the application before relying on enforcement.

## Clock domains and synchronization

The receiver measures accepted delivery intervals using a local monotonic clock. Acquisition age requires a receiver time reference comparable to the source's acquisition timestamp.

| `clock_domain` | Appropriate use |
| --- | --- |
| `system` | Source and receiver use synchronized wall/system clocks. Bound offset and drift across hosts. |
| `steady` | Source and receiver timestamps share the same monotonic epoch; typically a single host. |
| `ros` | Simulated ROS time; the protected process must consume trusted `/clock` messages via the clock extractor. |
| `relative` | Device-relative timestamps (e.g., PX4 boot time). Use ordering and compatible relative interval checks; absolute age needs a trusted clock mapping. |

For simulation, use `camera_lidar_sim.yaml` and configure the protected C++ process to take `/clock` messages with a matching C++ Clock representation (for example, through its ROS time source). `use_sim_time` alone is not a substitute for verifying that the TimeFence clock extractor receives updates. Ensure `/clock` is trusted and remains current; restart the protected process when the simulated clock resets. Wall-clock transport delay checks and simulation-clock payload age checks use different domains. For `system`, synchronize the hosts (e.g., NTP/PTP) and measure their uncertainty. Never compare unrelated monotonic or device timestamps to wall clock.

## Using other DDS implementations

TimeFence's policy engine uses ROS 2 RMW metadata, typed sample extractors, C++ clocks and YAML. The receive hook is backend-specific. There are two practical integration approaches.

### A. Mixed-DDS deployment: keep TimeFence at the receiver

DDS publishers can use another interoperable DDS RMW while protected subscribers use the supplied Fast DDS integration. This is useful when an existing publisher already runs Cyclone DDS. The middleware choice is per process; TimeFence enforcement occurs in the patched receiver, not the remote publisher.

Install the Cyclone DDS RMW on the publisher host:

```bash
sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp
```

Keep the TimeFence subscriber running as in the quick start (Fast DDS, domain 42, transport contract). In a separate fresh publisher terminal, use:

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=42
ros2 topic pub /timefence/demo std_msgs/msg/String "{data: 'Cyclone DDS publisher'}" \
  --rate 1 --qos-reliability reliable --qos-history keep_last --qos-depth 10
```

Use the same ROS domain, topic type, compatible QoS, discovery/network settings, and compatible DDS security configuration. Restart the receiver between publisher sessions. Confirm delivery and inspect the receiver's TimeFence verdicts. Repeat with the rate check from the quick start. This is a cross-vendor interoperability recipe to validate on your setup; discovery, timestamp availability and metadata semantics can vary by DDS version and configuration. Repeat the same procedure with other interoperable DDS publishers using their supported ROS 2 RMW package and identifier.

### B. Native TimeFence integration into another RMW

To use Cyclone DDS or another DDS implementation **in the protected receiver itself**, integrate the TimeFence gate into that RMW's receive path. Setting `RMW_IMPLEMENTATION` alone selects a middleware; it does not install the TimeFence hook. The following is the porting workflow for a researcher developing a native adapter.

1. Obtain the target RMW source matching ROS 2 Jazzy (e.g., [rmw_cyclonedds](https://github.com/ros2/rmw_cyclonedds) or [rmw_connextdds](https://github.com/ros2/rmw_connextdds)). Pin the exact source revision.
2. Reuse `timefence.cpp` and `timefence.hpp`. Build the policy engine as part of the target RMW or an independent shared library. Replace the Fast DDS-specific namespace/export header if separating it; keep the metadata ABI consistent. Link `yaml-cpp` and `${CMAKE_DL_LIBS}` and declare ROS `rmw` dependencies. Rebuild the extractors against the resulting public header if changed.
3. Add one `SubscriptionState` per subscription. Preserve its lifetime and synchronization. Resolve the configured topic once using `is_protected_subscription`.
4. Populate `rmw_message_info_t` with a stable publisher GID, original DDS publication sequence, source timestamp and reception timestamp where available. Inspect the target RMW implementation and map its metadata faithfully; do not substitute a local receive counter for a source publication sequence. If a sequence is unsupported, adapt the engine to handle the sentinel explicitly and use an application sequence or trusted sample progression with a documented policy. An unsupported sequence must not be compared as a valid counter.
5. Invoke `evaluate_message` after obtaining/deserializing the typed sample but before reporting a successful take. Discard DROP samples and continue to the next candidate within a bounded loop; handle loaned-buffer return and resource ownership correctly. Pass WARN/PASS samples through unchanged. Preserve the normal no-data return, error handling and unprotected-topic behavior. Apply `check_endpoint_qos` at endpoint creation if using endpoint contracts.
6. Cover every receive path used by the application (typed, serialized, dynamic and loaned as applicable). Select the correct `ReceivePath` and extractor representation. For metadata-dependent contracts, decode the payload into the required representation or define an explicit unsupported-path policy. Test single-sample and batched APIs, executor behavior and intra-process delivery separately.
7. Build the adapted target RMW in a clean Jazzy overlay with `rosdep` and `colcon`, source it, and select its implementation identifier (for Cyclone DDS, `rmw_cyclonedds_cpp`). Use the same contract environment variables. Verify that the modified library is loaded, that the gate runs in the selected receive path, and that accepted/rejected samples behave correctly.

The receive integration follows this conceptual pattern (adapt it to the target RMW API and sample ownership):

```cpp
// Adapter pseudocode: after receiving a valid typed sample
if (timefence::is_protected_subscription(topic, subscription_state)) {
  auto verdict = timefence::evaluate_message(
      topic, message_info, typed_message, subscription_state,
      timefence::ReceivePath::TYPED);
  if (verdict.action == timefence::MessageAction::DROP) {
    // Release/discard this sample, then continue the bounded take loop.
  } else {
    // Return this sample to the application as a successful take.
  }
}
```

Use the supplied Fast DDS implementation in `rmw_take.cpp` as the reference for the complete hook. Check GID stability, sequence support, timestamp units and origins, acceptable clock uncertainty, correct typed extraction, first-message initialization, late-update warnings, drop behavior, publisher restart, and resource cleanup. ROS 2's [multiple-RMW guide](https://docs.ros.org/en/jazzy/How-To-Guides/Working-with-multiple-RMW-implementations.html) explains runtime middleware selection.

## Recovery integration

The DATE design couples temporal admission with a separate application-level availability supervisor. Track the monotonic time of the last usable accepted update and, when possible, its sample age. After a startup grace interval, mark an input unavailable if either its accepted-update timeout W expires or its sample exceeds the freshness limit Amax. Rejected messages must not refresh the usable-input timer. Monitor independently of arrivals so complete stream silence also triggers the watchdog.

For a UAV application, the supervisor can request HOLD, stop deriving new commands from the invalid input, verify flight-mode feedback, and invoke the configured fallback if unavailability persists for H. The paper uses RTL for single-UAV operation and LAND for the swarm setting. For other ROS applications, select a suitable fallback and validate it in an isolated test environment. Implement W, H, startup grace and fallback in the application supervisor; the RMW YAML keys above configure message admission rather than flight-control commands.

## Citation

If you use TimeFence in your research, please cite:

> *TimeFence: Runtime Temporal Integrity Enforcement and Recovery in UAV Systems*. Design, Automation and Test in Europe Conference (DATE), 2027.

Upstream ROS 2 `rmw_fastrtps` license and copyright notices are retained in [`src/rmw_fastrtps/LICENSE`](src/rmw_fastrtps/LICENSE).
