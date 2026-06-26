# Project: SECS (Simulation-to-Edge Co-Synthesis) Autopilot Node

## Architecture
- The SECS companion computer node runs an onboard C++ runtime targeting NVIDIA Jetson and desktop platforms.
- It interfaces with PX4/ArduPilot via UDP socket (Winsock on Windows, POSIX sockets on Linux) and handles MAVLink-like telemetry (heartbeats, odometry) and actuator control commands.
- Subsystems:
  - MavlinkBridge: Thread-safe UDP communication, heartbeats, message decoding.
  - PolicyEvaluator: Handles loading/mock execution of ONNX neural network flight policies.
  - MissionOrchestrator: Ticks behavior trees (mocked state machine).
  - ThermalScheduler: Thread-safe Jetson temperature monitoring loop (via `/sys/devices/virtual/thermal/thermal_zone0/temp`).
  - FailSafeManager: Battery voltage margin and sensor tracking validation.
  - Main: Core 100Hz execution node loop.

## Milestones
| # | Name | Scope | Dependencies | Status |
|---|---|---|---|---|
| M1 | E2E Test Suite | Create test infrastructure, mock flight controller, and tests | None | PLANNED |
| M2 | MAVLink Bridge & Sockets | Implement socket layer and message decoding with cross-platform winsock/posix support | M1 | PLANNED |
| M3 | Policy Evaluator & Fail-Safes | Implement policy execution and safety check logic | M1 | PLANNED |
| M4 | Mission BT & Thermal Scheduler | Implement behavior tree simulation and temp monitoring | M1 | PLANNED |
| M5 | Main Integration | Coordinate startup, 100Hz control loop, and signals | M2, M3, M4 | PLANNED |

## Interface Contracts
### MavlinkBridge ↔ Main
- `init(targetIp, localPort, targetPort)`: Binds UDP socket, sets target.
- `start()`/`stop()`: Control rx/tx threads.
- `getTelemetryState()`: Thread-safe copy of `TelemetryState` (contains `qw`, `qx`, `qy`, `qz` quaternion).
- `sendActuatorControls(controls[4])`: Serializes control outputs.

### FailSafeManager ↔ Main
- `checkEnergyMargin(voltage, rthCost)`: Checks battery status.
- `verifySensorConfidence(confidence, lux)`: Evaluates VIO health.
- `executeOpticalFlowLanding()`: Triggers emergency landing logic.

### PolicyEvaluator ↔ Main
- `loadPolicy(modelPath)`: Load flight model.
- `evaluate(observations, outputs[4])`: Compute controls.

### MissionOrchestrator ↔ Main
- `initTree(xmlPath)`: Setup tree.
- `tick()`: Step state machine.

### ThermalScheduler ↔ Main
- `startMonitoring(limit)`: Runs temp observer loop thread.
- `shouldDownscale()`: Check if downscaling requested.
