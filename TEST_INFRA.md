# E2E Test Infra: SECS Autopilot Node

## Test Philosophy
- **Opaque-box, requirement-driven**: We treat the compiled C++ `secs_edge` binary as a black box. We run it as a subprocess and verify its correctness by inspecting its stdout/stderr streams and its UDP socket communication.
- **Mocking external environment**: We use a Python-based test runner that spawns `secs_edge` and mocks:
  1. A Flight Controller sending/receiving MAVLink-like telemetry over UDP.
  2. Hardware thermal readings by creating a mock sysfs file and directing the binary to it via the `SECS_THERMAL_PATH` environment variable.
- **Methodology**: 4-Tier Test Suite (Feature Coverage, Boundary/Corner cases, Cross-Feature combinations, and Real-World Application Scenarios).

## Feature Inventory
The E2E test suite targets 7 key features from the system requirements:
1. **UDP Sockets**: Reliable Socket binding, non-blocking receive behavior, target transmission, and shutdown.
2. **MAVLink Telemetry Receiving**: Parsing heartbeats, odometry state updates, and tracking connection health/loss.
3. **Policy Load/Evaluate**: ONNX flight policy file loading, state vector construction, evaluation, and safe control fallbacks.
4. **Behavior Tree State Transitions**: BT XML loading, tick execution, and mission state sequencing.
5. **Thermal Downscaling**: Temp monitoring, downscale activation at >80°C, and recovery with a 5°C hysteresis loop (at <75°C).
6. **Fail-Safes**: Battery voltage checks, VIO quality & ambient lux confidence checks, and fallback landing control overrides.
7. **Main 100Hz Control Loop**: Maintaining precise 10ms loop intervals, signal trapping (SIGINT/SIGTERM), and shutdown.

---

## 4-Tier Test Cases

### Tier 1: Feature Coverage (>=5 per feature, 7 features)
We define the baseline happy-path feature coverage tests.

#### Feature 1: UDP Sockets
- **Test 1.1.1**: Successful startup and binding to local UDP port 14540.
- **Test 1.1.2**: Loop continues running without blocking when no UDP packets are present.
- **Test 1.1.3**: Binary transmits UDP data to target port 14557.
- **Test 1.1.4**: Socket handles are closed cleanly during program termination.
- **Test 1.1.5**: Re-binding works after a quick restart of the node.

#### Feature 2: MAVLink Telemetry
- **Test 1.2.1**: Establish connection upon receiving a mock MAVLink heartbeat (message ID 0).
- **Test 1.2.2**: Update state variables on receiving mock MAVLink odometry (message ID 31).
- **Test 1.2.3**: Print standard connection message on stdout: `[MAVLink Bridge] Flight controller connected!`.
- **Test 1.2.4**: Continuous telemetry updates are parsed and mapped to the observation vector.
- **Test 1.2.5**: Log warnings when no telemetry updates are received.

#### Feature 3: Policy Load/Evaluate
- **Test 1.3.1**: Successful ONNX model loading from the specified file path.
- **Test 1.3.2**: Log confirmation on stdout: `[Policy Evaluator] Loading model weights from: <path>`.
- **Test 1.3.3**: Evaluate inputs to produce 4 actuator output commands.
- **Test 1.3.4**: Send actuator output commands via UDP or print to stdout (`[MAVLink TX] Actuators -> ...`).
- **Test 1.3.5**: Default/safe outputs are applied when running nominal operations.

#### Feature 4: Behavior Tree
- **Test 1.4.1**: Parse and initialize behavior tree from XML.
- **Test 1.4.2**: Log confirmation: `[Behavior Tree] Loading XML mission tree from: <path>`.
- **Test 1.4.3**: Tick the behavior tree at every control loop iteration.
- **Test 1.4.4**: Verify nominal tick execution logs or internal states.
- **Test 1.4.5**: BT execution starts after connection is established.

#### Feature 5: Thermal Downscaling
- **Test 1.5.1**: Periodic thermal monitor loop executes (1Hz read interval).
- **Test 1.5.2**: System runs normally with no downscaling at nominal temperatures (e.g. 45°C).
- **Test 1.5.3**: Downscaling triggers when temperature exceeds the 80°C limit.
- **Test 1.5.4**: Downscaling logs a warning: `[Thermal Scheduler] Target temperature reached: <temp>C. Reducing inference threads.`.
- **Test 1.5.5**: Restoring full processing logs a message: `[Thermal Scheduler] Target cooled: <temp>C. Restoring full processing.`.

#### Feature 6: Fail-Safes
- **Test 1.6.1**: Run battery check against calculations; accept if energy margin is healthy.
- **Test 1.6.2**: Run sensor confidence check; accept if confidence and illumination are healthy.
- **Test 1.6.3**: Detect battery depletion and print warning logs.
- **Test 1.6.4**: Detect degraded VIO camera confidence and trigger fallback landing.
- **Test 1.6.5**: Detect degraded ambient lux illumination and trigger fallback landing.

#### Feature 7: Main 100Hz Control Loop
- **Test 1.7.1**: Start companion computer node control loop.
- **Test 1.7.2**: Verify control loop rate is 100Hz (10ms steps).
- **Test 1.7.3**: Trap SIGINT (Ctrl+C) and print shutdown log.
- **Test 1.7.4**: Trap SIGTERM and print shutdown log.
- **Test 1.7.5**: Finalize cleanup and exit with status code 0.

---

### Tier 2: Boundary & Corner Cases (>=5 per feature)

#### Feature 1: UDP Sockets
- **Test 2.1.1 (Port Conflict)**: Python mock binds port 14540 first; verify `secs_edge` exits with error code and prints `[SECS Main] Failed to bind local socket.`.
- **Test 2.1.2 (Large Payload)**: Flooding socket with large UDP datagrams (e.g. >2048 bytes); verify no crash or memory corruption occurs.
- **Test 2.1.3 (Host Unreachable)**: Start with invalid target IP address; verify socket init or start behaves gracefully.
- **Test 2.1.4 (Socket Buffer Flood)**: Rapidly send UDP packets; verify the non-blocking receiver reads all of them without falling behind.
- **Test 2.1.5 (Rapid Restart)**: Start, kill, and restart the binary immediately; verify port release prevents bind conflicts.

#### Feature 2: MAVLink Telemetry
- **Test 2.2.1 (Timeout)**: Stop heartbeat/telemetry stream for >3000ms; verify connection loss message: `[MAVLink Warning] Connection lost to flight controller.`.
- **Test 2.2.2 (Corrupted Bytes)**: Inject random bytes in telemetry stream; verify parser ignores them and parses the next valid packet.
- **Test 2.2.3 (Out-of-Order Packets)**: Send telemetry packets with descending timestamps; verify robustness.
- **Test 2.2.4 (Max/Min Telemetry Values)**: Send telemetry coordinates at limits (e.g. extremely high floats, negative voltage); verify system handles them.
- **Test 2.2.5 (High Frequency Telemetry)**: Flood telemetry at 500Hz; verify no loop delay in the C++ companion node.

#### Feature 3: Policy Load/Evaluate
- **Test 2.3.1 (Missing Model)**: Remove/rename model file; verify that `secs_edge` defaults all actuator commands to safe minimums (`-1.0f`).
- **Test 2.3.2 (Corrupted ONNX)**: Pass an empty or non-ONNX file; verify error logs and fallback.
- **Test 2.3.3 (Extreme Observations)**: Send NaN, Inf, or extremely large values for position/velocity observations; verify the output is clamped or handled safely.
- **Test 2.3.4 (Dimension Mismatch)**: Send observation vector of incorrect size; verify safety/fallback checks.
- **Test 2.3.5 (Uninitialized State)**: Tick evaluation before loading policy; verify outputs are safe (`-1.0f`).

#### Feature 4: Behavior Tree
- **Test 2.4.1 (Missing XML)**: Remove BT XML file; verify initialization fails or handles error gracefully.
- **Test 2.4.2 (Malformed XML)**: Provide XML with syntax errors; verify parser handles errors without crashing.
- **Test 2.4.3 (Empty XML)**: Provide XML with no tree nodes; verify handling.
- **Test 2.4.4 (Rapid Ticking)**: Artificially accelerate control loop speed; verify BT engine remains stable.
- **Test 2.4.5 (Fallback Mission)**: Inject invalid tree configurations; verify safe fallback sequence.

#### Feature 5: Thermal Downscaling
- **Test 2.5.1 (Overheat Edge)**: Write temperature exactly 80.1°C; verify downscale triggers.
- **Test 2.5.2 (Cooling Hysteresis Edge)**: Trigger downscaling at 81°C, then drop temperature to 75.1°C; verify downscaling remains active. Drop to 74.9°C; verify downscaling deactivates.
- **Test 2.5.3 (Missing Sysfs)**: Delete/rename sysfs temp file; verify fallback temperature (45°C) is used and no crash occurs.
- **Test 2.5.4 (Thermal Bounce)**: Cycle temperature rapidly between 79°C and 81°C; verify downscaling toggles correctly with hysteresis.
- **Test 2.5.5 (Extreme Temperatures)**: Read extreme inputs (e.g., -50°C or 150°C); verify temperature reads and triggers safe actions.

#### Feature 6: Fail-Safes
- **Test 2.6.1 (Battery Boundary - Marginal)**: Set battery voltage to exactly 1.25 * RTH cost; verify it passes. Set to 1.249 * RTH cost; verify fail-safe warning is printed.
- **Test 2.6.2 (VIO Boundary - Marginal)**: Set VIO confidence to exactly 0.15; verify normal operation. Set to 0.149; verify fallback landing is triggered.
- **Test 2.6.3 (Lux Boundary - Marginal)**: Set Ambient Lux to exactly 10.0; verify normal operation. Set to 9.9; verify fallback landing.
- **Test 2.6.4 (Double Degradation)**: Degrade both battery and VIO simultaneously; verify fail-safes prioritize landing immediately.
- **Test 2.6.5 (NaN Input)**: Inject NaN values for battery voltage or sensor quality; verify fail-safe triggers to prevent crashes.

#### Feature 7: Main Loop
- **Test 2.7.1 (Processing Lag)**: Simulate heavy system load; verify control loop stays as close to 100Hz as possible and logs any loop overruns.
- **Test 2.7.2 (Instant Termination)**: Send SIGINT immediately on startup; verify threads join and exit cleanly.
- **Test 2.7.3 (Gated Start)**: Do not send MAVLink heartbeats; verify the loop does not run the policy evaluation or command transmission steps.
- **Test 2.7.4 (SIGTERM cleanup)**: Verify socket handles and thread state variables are deleted/joined upon receiving SIGTERM.
- **Test 2.7.5 (Control Loop Recovery)**: Simulate temporary CPU spike causing loop delays; verify loop recovers its 10ms target interval after load resolves.

---

### Tier 3: Cross-Feature Combinations (>=7 combinations)
- **Test 3.1 (Network Dropout + Low Battery)**: Lose MAVLink connection (failsafe timeout) while battery voltage falls below the RTH limit; verify both events are logged and the node shuts down or handles them safely.
- **Test 3.2 (Thermal Overheat + Policy Execution)**: Jetson temperature spikes to 85°C during active policy evaluation; verify downscaling activates while the control commands continue to output correctly (with reduced thread priority or frequency).
- **Test 3.3 (VIO Degradation + Telemetry Loss)**: VIO quality drops below 0.15, triggering optical flow landing, and simultaneously the telemetry connection drops; verify the system overrides commands and halts.
- **Test 3.4 (Behavior Tree Tick + Thermal Downscaling)**: BT sequence is ticked while thermal downscaling is active; verify the BT reads the downscaled state and behaves accordingly.
- **Test 3.5 (Fail-Safe Landing + Main Loop Exit)**: Fail-safe manager triggers optical flow landing, which successfully commands a landing override and exits the main control loop.
- **Test 3.6 (Socket Bind Conflict + Graceful Exit)**: Port conflict prevents socket initialization; verify it prevents other subsystems from starting and exits cleanly.
- **Test 3.7 (Telemetry Loss + BT Recovery)**: Lose MAVLink connection; verify BT transits to a "Connection Lost" state. Reconnect within 2 seconds; verify BT recovers.

---

### Tier 4: Real-World Application Scenarios (>=5 scenarios)
These tests execute full flight scenarios from end to end.

- **Scenario 4.1: Nominal Flight (Full Mission)**
  - Steps: Start node -> establish connection -> send nominal telemetry -> verify 100Hz control outputs for 10 seconds -> stop node via SIGINT.
  - Expected: No warnings, stable loop timing (10ms ± 1ms average), exit code 0.

- **Scenario 4.2: Mid-Flight Battery Depletion**
  - Steps: Start node -> establish connection -> run nominal flight -> battery drops to 14.5V (below 1.25 * RTH buffer) -> verify RTH warning is printed.
  - Expected: Fail-safe triggers and logs error, control loop handles transition.

- **Scenario 4.3: GPS/VIO Failure in Dark Environment**
  - Steps: Start node -> establish connection -> run nominal flight -> drop ambient lux to 5.0 and VIO confidence to 0.05 -> verify landing override.
  - Expected: Prints `[FailSafe] VIO quality degraded!...` and `[FailSafe Override] Overriding companion controls! Sending descent commands.`, then exits the control loop.

- **Scenario 4.4: High-Temperature Downscaling Recovery**
  - Steps: Start node -> run nominal -> thermal zone temp rises to 83°C -> verify downscaling warning -> temp drops to 73°C -> verify restore message.
  - Expected: Downscaling toggles on and off according to hysteresis limits.

- **Scenario 4.5: Multiple Sensor Loss and Emergency Abort**
  - Steps: Start node -> telemetry disconnect -> battery depletes -> temperature overheats -> send SIGINT.
  - Expected: Multiple errors logged, graceful shutdown cleanup completes.

---

## Test Runner Architecture
- The test runner is implemented in `edge/tests/test_runner.py`.
- It executes each test case by:
  1. Creating a temporary thermal zone file and policy/BT configurations.
  2. Starting the compiled `secs_edge` binary as a subprocess.
  3. Starting a mock flight controller thread that communicates with the binary over UDP.
  4. Injecting test parameters (such as changing mock sysfs temperature or sending specific telemetry values).
  5. Reading stdout/stderr and UDP controls, verifying they match expected behavior.
  6. Cleaning up resources (killing subprocess, removing temp files).
