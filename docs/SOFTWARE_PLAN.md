# Daloft UAV Mission — Software Plan

## Mission baseline and scope

Build an autonomous UAV that takes off, detects and follows a rover, recognizes its landing target, stops following, aligns over the target, descends, and lands. Hardware baseline from the supplied conversation: SIYI A8 Mini camera, Raspberry Pi companion computer, PX4 flight controller, an AprilTag on the rover, and a QR marker for landing.

The project mirror had no synced source notes when this plan was prepared. The supplied AeroTHON `run_training.bat` is a reference and has not been modified.

This plan now covers two related software capabilities:

1. **GPS-denied navigation:** estimate the aircraft's own motion/pose and provide a usable local navigation solution without GNSS.
2. **Rover-following and precision landing:** detect the rover and landing target, estimate target-relative pose, then guide the vehicle through the mission.

They can share cameras, compute, calibration, time synchronization, logging, the YOLO model, and a common navigation-data interface. They are not the same estimator or mission: target-relative AprilTag/QR observations do not continuously localize the aircraft when the target is out of view. GPS-denied flight needs an independent continuous source such as VIO (camera plus IMU), optical flow plus a downward range sensor for constrained low-altitude motion, or another suitable localization source. The A8 Mini is a gimbal camera; do not assume it can replace a calibrated, rigidly mounted, global-shutter/IMU-synchronized VIO camera without testing.

## Locked software decisions

- **Detector:** Ultralytics YOLOv8, one model with two classes: `rover_apriltag` and `landing_qr`.
- **Training:** Laptop with the NVIDIA GPU; export a deployment artifact for the exact Raspberry Pi model and inference runtime.
- **Flight controller:** support PX4 and ArduPilot through separate, tested adapters. Each autopilot remains responsible for stabilization, arming, failsafes, and flight mode management.
- **Companion interface:** isolate the mission and navigation software from autopilot transport. PX4 supports uXRCE-DDS/ROS 2 (and newer middleware options); ArduPilot has its own optional DDS interface but also supports external navigation over MAVLink ODOMETRY. A vendor transport/firmware adapter can be added only after its documentation and target autopilots are identified. No single protocol is currently verified to work on “everything.”
- **Transport performance:** do not claim uXRCE-DDS or any transport is universally faster than Pymavlink. Pymavlink is a Python MAVLink library; compare equivalent message rates, payloads, serial baud/Ethernet, timestamps, queueing and CPU load end-to-end on the actual setup. The direct PX4 DDS path is not interchangeable with ArduPilot's DDS interface.
- **Vision pipeline:** detect both marker classes with YOLOv8; decode/validate QR contents using a QR decoder; estimate AprilTag/QR target pose from marker corners and known physical dimensions. YOLO boxes alone are not sufficient for accurate landing pose.

## Latency objective

“Maximum less ms” needs an explicit measurable bound. Optimize and report end-to-end age from camera capture to usable target estimate, not just YOLO inference time. Initial engineering target: measure p50/p95/p99, with p95 camera-to-target-output under 100 ms and detector inference under 40 ms on the selected Pi at the selected camera stream resolution. These are provisional targets, not guaranteed performance; revise after hardware benchmark. Safety and reliable pose take precedence over a headline FPS number.

Measure stages independently: stream decode, resize/colorspace, YOLO inference, confidence/NMS, QR decode or tag geometry, and output transport. Use monotonic timestamps and log dropped/stale frames. Process the newest frame only; discard queued old frames. Benchmark with the final camera stream and lighting, and thermal-throttle tests.

## GPS-denied navigation: dedicated capability

### What it must estimate

The companion's navigation estimator should produce a continuous, timestamped local pose and/or odometry stream: position, orientation, linear velocity when available, covariance/quality, frame convention, and validity. It must keep running when the rover and its markers are not visible. The autopilot fuses this input with its IMU and other enabled sensors; the companion must not replace the flight controller's attitude/rate stabilization.

### Candidate sensing modes

- **VIO:** forward or stereo camera rigidly mounted to the airframe plus synchronized IMU. Best general-purpose candidate for continuous local 3D motion in a textured environment; drift accumulates and poor light, blur, low texture, vibration, or rolling shutter can degrade it.
- **Optical flow + rangefinder:** downward camera/flow sensor plus distance-to-ground measurement. Useful for low-altitude horizontal velocity/position stabilization over textured surfaces; constrained by altitude/rangefinder limits and does not provide globally bounded position by itself.
- **AprilTag localization:** known fixed tags can provide local pose corrections when visible. A tag riding on a rover is a moving target and must not be fused as a stationary world landmark. A QR code is primarily an identity/landing marker, not a continuous navigation source.
- **Other localization:** motion capture, UWB, lidar-inertial odometry, or a surveyed beacon network may be suitable if competition field and budget permit.

Altitude and heading need explicit observability/backup decisions (barometer, rangefinder, compass, VIO/visual yaw); a camera-only monocular detector does not solve all six degrees of freedom or eliminate drift.

### Shared navigation interface

Define an internal transport-neutral `OdometryEstimate`: capture/measurement timestamp, position, quaternion, velocity, angular velocity if supported, covariance, child/body frame, parent/local frame, reset counter, source identifier, and quality/valid flag. Use SI units and document frame transforms (ROS ENU/FLU versus PX4 NED/FRD). Timestamp at sensor capture/estimator time, not packet arrival. Include stale-data and covariance gates.

Each autopilot adapter maps that common contract to the firmware's supported interface and estimator configuration. This shared contract is the reusable layer; firmware-specific topic names, message definitions, parameters, EKF source selection, mode behavior, and failsafes remain in separate adapters.

### Autopilot support matrix

| Target | Candidate navigation input | Transport/control notes | Known constraints / work |
|---|---|---|---|
| PX4 | EKF2 external vision / vehicle visual odometry; optical-flow sensor input where applicable | uXRCE-DDS/ROS 2 is a direct PX4 bridge; MAVLink ODOMETRY is another integration path | Match PX4 firmware and `px4_msgs`; configure EKF2 vision fusion, sensor lever arm and delay. GNSS-denied automatic modes need valid local/global-origin behavior; do not assume every RTL/mission mode works without GNSS. |
| ArduPilot | EKF3 ExternalNav via MAVLink ODOMETRY (preferred by docs); optical flow is a separate velocity source | MAVLink is the documented portable baseline. ArduPilot ROS 2 DDS is optional/custom-build and has its own interface, not PX4 uXRCE topic compatibility | Configure EK3 source sets, camera extrinsics and EKF origin; test GPS/non-GPS transition and actual mode/vehicle/board support. |
| Vendor/custom firmware (unknown) | Unknown until the firmware/SDK and estimator input contract are supplied | Treat as a third adapter; require protocol/API, message units/frames, rate, timing, versioning, failsafe semantics and support list | “Works on everything” is a vendor claim, not yet verified. Bench-test read-only telemetry, odometry injection, command acknowledgment, dropout handling, and a safe-mode transition on each claimed autopilot. |

The mission application should consume normalized state and emit bounded high-level intent through an adapter; it should not depend on PX4 topics or ArduPilot parameters directly. Use separate config profiles and SITL/HIL acceptance evidence for every supported firmware. A vendor package only becomes a supported target after the same conformance suite passes.

## Mission vision versus navigation vision

1. **Camera services:** receive A8 Mini RTSP for rover/landing perception. If VIO is selected, provide a separate rigidly mounted and calibrated navigation camera/IMU unless measured testing proves the A8 stream and gimbal pose are suitable. Keep video and flight-control links independently monitored.
2. **Frame service:** bounded latest-frame buffers, capture timestamps, health monitor, and image normalization. Navigation-estimator inputs must not be starved by YOLO load.
3. **YOLOv8 inference:** one two-class detector. Train with flight-relevant distance, angles, blur, glare, shadows, partial occlusion and target sizes. Do not treat QR decoding as learned text recognition.
4. **Target refinement:** track detections between inference frames if needed; run QR decoder only on QR candidate crops; recover marker corners and use calibration plus known marker dimensions for target-relative pose. Smooth pose and reject invalid jumps.
5. **Navigation estimator:** independent VIO/flow or selected sensor stack; publish the shared `OdometryEstimate`. Monitor tracking quality, covariance, timestamps, resets and estimator loss.
6. **Mission state machine:** `PRECHECK → TAKEOFF → SEARCH_ROVER → FOLLOW → SEARCH_LANDING_MARKER → ALIGN → DESCEND → LANDED`, with explicit `HOLD/ABORT/LAND/MANUAL` responses. Transitions depend on both target-relative vision and healthy aircraft navigation.
7. **Guidance and firmware adapters:** translate target-relative guidance and local navigation state to bounded setpoints through the selected autopilot adapter. Keep commands rate-limited, freshness-checked and gated on armed/mode/estimator status. Do not put motor mixing or stabilization on the Pi.
8. **Logging and operator interface:** record camera and estimator timestamps, detections, target pose, odometry quality/covariance, frames, state transitions, commands, EKF state, link health and abort reason. Provide manual takeover and a hardware kill path.

## One-model dataset and training

Create a project-local dataset with YOLO format:

```text
dataset/
  images/{train,val,test}/
  labels/{train,val,test}/
  data.yaml
```

`data.yaml` class order must remain fixed:

```yaml
names:
  0: rover_apriltag
  1: landing_qr
```

Label the visible marker quadrilateral (or consistent tight box if the chosen deployment pipeline only uses boxes). Split by recording session/location rather than random neighboring frames to avoid leakage. Keep a held-out test set. Include negative frames with no target and confusing patterns. Record physical marker dimensions and camera calibration separately; these are needed for pose, not learned from labels.

Train YOLOv8n first for latency, then compare YOLOv8s only if the small model misses the validation requirements and the Pi has measured headroom. The requested deliverable remains a single model file per chosen deployment format. Select imgsz using Pi benchmarks (for example 320, 416, 512); do not assume the largest image or highest nominal FPS is best. Save metrics, confusion matrix, per-class recall, false positive rate, and latency alongside the weights.

## Implementation phases and gates

### Phase 0 — freeze interfaces
- Record exact Pi model/RAM, OS, navigation camera/IMU/flow/range sensors, A8 stream settings, flight controller/board, firmware versions, and serial/Ethernet topology.
- Obtain the vendor firmware name, SDK/API docs, supported flight-controller/firmware matrix, and claimed timing data. Until then, mark it unsupported/unverified.
- Select the intended primary GNSS-denied mode (VIO or optical flow+range) and define frame/timestamp contracts.
- Gate: stable camera feeds, estimator data in replay/SITL, and stable read-only telemetry on each target.

### Phase 1 — dataset and laptop training
- Gather/label balanced images for both classes and negative scenes.
- Train YOLOv8n with reproducible config and fixed split.
- Gate: held-out recall/false-positive goals agreed for each class; QR decoding and pose validated separately.

### Phase 2 — Pi inference benchmark
- Export and compare supported runtimes (e.g. ONNX or NCNN) on the actual Pi; select only after measuring accuracy parity, p95 latency, and thermal behavior.
- Benchmark camera-to-detection pipeline with latest-frame policy and target stream settings.
- Gate: latency objective met without thermal throttling and with acceptable per-class recall.

### Phase 3 — SITL and software-in-loop
- Test state machine, frame freshness, lost-target behavior, setpoint limits, invalid QR, navigation drift/degradation, GPS loss/recovery, link interruptions, and abort behavior in PX4 and ArduPilot SITL.
- Build a transport adapter conformance harness; add vendor SITL/HIL only if supplied/supported.
- Inject recorded video and synthetic detections before enabling closed-loop vision.
- Gate: all failure cases reach a firmware-appropriate safe state; no stale detection or invalid odometry drives motion.

### Phase 4 — bench and restrained flight
- Props-off test of camera, companion link, mode gating, manual takeover, and stop/abort.
- Props-off and restrained tests: GPS-disabled estimator validity, sensor dropout, tag/QR target-relative pose, rover following, alignment and staged descent. Follow a gradual risk ladder with a qualified pilot and flight-area controls.
- Gate: repeatable trials, logged safety boundaries, and independent pilot able to take over.

### Phase 5 — competition rehearsal
- Measure task completion rate, landing error, rover-follow error, time-to-land, p95 perception latency, false triggers, recovery success, and battery reserve.
- Run randomized lighting/route/marker pose trials and full mission rehearsals.

## Safety rules for software

- Never arm or enter offboard solely because vision reports a target.
- Require fresh valid observations across multiple frames before state transitions.
- Enforce maximum horizontal/vertical speed, acceleration, altitude, geofence, descent rate, and landing timeout in a safety supervisor.
- On stale frames or lost target, freeze descent and transition to a defined hold/search/abort behavior; never continue a blind descent.
- On invalid/stale external odometry, do not keep issuing position commands that depend on it. Select a tested firmware-specific fallback (pilot takeover, controlled landing, or another validated estimator source); never assume RTL is available without a valid global position.
- GPS-denied performance is bounded by estimator drift, sensor quality, field texture/light, vibration, altitude sensing and flight time. Define maximum tested duration/range and abort thresholds from logs.
- Keep RC/manual takeover and PX4 failsafes configured and tested. Test failsafes in simulation before flight.
- For a moving rover, constrain rover speed and landing surface motion during initial tests; define a safe miss/abort zone.

## Competition benchmarking

- **Closest historical benchmark:** MBZIRC 2017 Challenge 1 required an MAV to land on a moving ground vehicle. It is a strong technical benchmark for target perception, relative guidance, trajectory planning, and moving-target landing, but verify current event status/rules before treating it as an available entry.
- **Current-style student benchmark:** IMAV outdoor competition evaluates autonomous flight and landing precision/reliability; check the current edition's rules and mission changes before selecting a scored mapping.
- Benchmark this project's own staged results against the public mission outcomes/papers, while clearly distinguishing stationary QR precision landing from true moving-platform landing. Following a rover and landing after it stops is materially easier than landing on a moving vehicle.

## Training automation deliverable

The requested Windows launcher is `run_training_yolov8.bat`, paired with `train_yolov8.py` and a dataset config. It must create an isolated venv, install pinned dependencies, validate CUDA, validate dataset paths/classes, train one two-class YOLOv8 model, export candidate artifacts, generate a report, and retain logs. It should never print or store API keys in command arguments/logs. The supplied AeroTHON script prompts for a Roboflow key, but no Daloft dataset/workspace credentials or folder structure were provided, so this plan does not assume Roboflow or start a training run.

## Immediate next inputs

1. Exact Raspberry Pi model and RAM.
2. PX4 version and flight-controller model.
3. Camera-to-Pi connection and actual A8 Mini stream URI/resolution/FPS.
4. Exact custom-firmware name, vendor, manual/SDK link, claimed autopilot compatibility list, and communication/odometry API.
5. What “GPS denial” means for this project: no GNSS hardware, GNSS intentionally unavailable, or GNSS degraded/jammed. Do not test or create intentional radio/GNSS interference.
6. Which localization sensors are available (VIO camera/IMU, optical-flow sensor, rangefinder, lidar, UWB) and whether the A8 Mini is being proposed for navigation or only mission perception.
7. Dataset directory and whether images are already labeled.

## References

- PX4 companion-computer interface and uXRCE-DDS configuration: [PX4 companion computer](https://docs.px4.io/main/en/companion_computer/pixhawk_companion), [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds).
- PX4 ROS 2 offboard behavior and setpoint requirements: [PX4 ROS 2 Offboard Control](https://docs.px4.io/main/en/ros2/offboard_control).
- PX4 GNSS-degraded/denied flight and external vision: [GNSS-degraded or denied flight](https://docs.px4.io/main/en/advanced_config/gnss_degraded_or_denied_flight), [computer vision and VIO/optical flow](https://docs.px4.io/main/en/advanced/computer_vision), [external position estimation](https://docs.px4.io/main/en/ros/external_position_estimation).
- ArduPilot non-GPS external navigation, optical flow, and ROS 2: [Non-GPS position estimation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html), [optical-flow setup](https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html), [ROS 2 on Raspberry Pi](https://docs.ardupilot.org/dev/docs/ros2-pi.html), [ROS 2 interfaces](https://ardupilot.org/dev/docs/ros2-interfaces.html).
- SIYI A8 Mini manuals/downloads: [SIYI A8 Mini downloads](https://www.siyi.biz/en/product/tri-axis-single-camera-gimbal/a8-mini/download/).
- Competition references: [IMAV 2025 rules](https://www.imavs.org/2025/rulebook-imav-2025/index.html), [MBZIRC moving-vehicle landing paper](https://arxiv.org/abs/1811.05471).
