# SECS Autopilot Platform - Handover Briefing
**Project**: Simulation-to-Edge Co-Synthesis (SECS)  
**Target Audience**: Python & Simulation Engineering Leads (Jeremy, Ouya, Andy, Hitarth)  
**Objective**: Interfacing the Python Differentiable Simulator (`synz Sim`) with the C++ Onboard Autopilot Node (`synz Edge`)

---

## 1. Project Folder Structure

The project has been organized as follows:
- **`config/`**: Configuration parameters (`params.yaml`) and behavior trees (`behavior_tree.xml`).
- **`edge/`**: The C++ companion computer autopilot brain.
  - `edge/include/`: Header files defining class interfaces, mutex locks, and structures.
  - `edge/src/`: Fully implemented and heavily documented source files.
  - `edge/CMakeLists.txt`: Cross-platform build script (supports MSVC, GCC, and Clang).
- **`sim/`**: Differentiable physics simulator in NVIDIA Warp (Placeholder scripts created for Python leads).
- **`telemetry/`**: Storage folder for physical telemetry and flight logs.

---

## 2. The C++ Autopilot Core Node (`secs_edge`)

The C++ companion computer runtime resides in `edge/`. It runs a high-frequency **100Hz control loop** coordinating VIO, policy evaluation, behavior transitions, and fail-safes.

### Core C++ Components Implemented:
1. **`MavlinkBridge`**:
   - Manages non-blocking UDP socket communications between the companion computer (Jetson) and the flight controller (Pixhawk/PX4).
   - Local Port: `14540` (listens to Pixhawk state streams).
   - Target Port: `14557` (transmits commands to Pixhawk).
   - Threading: Spawns background threads for asynchronous RX and TX (heartbeats) protected by mutexes to prevent telemetry state race conditions.
2. **`PolicyEvaluator`**:
   - Runtime model inference wrapper. In physical flight, this links to the TensorRT C++ API to run `secs_flight_policy.onnx` on the Jetson tensor cores.
3. **`MissionOrchestrator`**:
   - Parses the XML Behavior Tree structure (`config/behavior_tree.xml`) to manage flight stages.
4. **`ThermalScheduler`**:
   - Monitors `/sys/devices/virtual/thermal/thermal_zone0/temp`. If the Jetson CPU exceeds 80 degrees Celsius under concurrent VIO/nvblox load, it downscales non-critical target detection frequencies to protect the 100Hz flight loop.
5. **`FailSafeManager`**:
   - Evaluates remaining LiPo battery voltage margins against calculated return-to-home energy costs.
   - Automatically overrides controls to execute a localized hover/landing using optical flow and lidar sensors if VIO tracking confidence drops below 15% or ambient light drops below 10 lux.

---

## 3. How to Interface the Python Simulator with C++

To close the loop between the C++ controller and your Python simulator, ensure your training outputs match these C++ expectations:

### observation Vector Mapping (Inputs)
The C++ controller builds a standard 6-float observation vector to pass as inputs to the ONNX policy model:
- `observations[0]`: Local Position X (North - meters)
- `observations[1]`: Local Position Y (East - meters)
- `observations[2]`: Local Position Z (Down/Altitude - meters)
- `observations[3]`: Velocity X (m/s)
- `observations[4]`: Velocity Y (m/s)
- `observations[5]`: Velocity Z (m/s)

If you modify the input layers of your policy in `sim/train.py`, you must update the observation packaging in `edge/src/main.cpp` accordingly.

### controls Array Mapping (Outputs)
The policy evaluator outputs 4 normalized float values (scaled -1.0f to 1.0f) which are serialized via MAVLink and sent to the Pixhawk:
- `controls[0]`: Roll command
- `controls[1]`: Pitch command
- `controls[2]`: Yaw command
- `controls[3]`: Thrust command (base throttle scale)

---

## 4. Compilation & Verification

### Build Instructions:
To compile the C++ node from the project directory, run:
```bash
cd edge
mkdir build
cd build
cmake ..
cmake --build .
```
This generates the executable:
- Windows: `edge/build/Debug/secs_edge.exe`
- Linux: `edge/build/secs_edge`

### Verification Test run:
Execute the compiled binary from the project root (`secs/`):
```bash
./edge/build/Debug/secs_edge.exe
```
**Expected Output**:
```text
=================================================
  SECS Autopilot Brain - Onboard Runtime System  
=================================================
[MAVLink Bridge] Initialized on port 14540
[Policy Evaluator] Loading model weights from: models/secs_flight_policy.onnx
[Behavior Tree] Loading XML mission tree from: config/behavior_tree.xml
[SECS Main] Active worker loops online. Processing...
```
*(The C++ node will now wait on port 14540 for heartbeats and state telemetry from either your Python simulator or a physical Pixhawk PX4 SITL system).*
