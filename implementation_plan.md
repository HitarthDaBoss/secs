# synzcuor - Fully Autonomous, Signal-Free Autopilot Development Guide
## Technical Implementation Blueprint for Core Engineering Team

This document establishes the system architecture and implementation stages for the `synzcuor` autopilot system, optimized for onboard edge-compute supremacy under total RF and GPS blackout conditions.

---

## 1. Core Architectural Paradigm

The `synzcuor` autopilot is built on a distributed, air-gapped architecture that moves all state estimation, mapping, planning, and cognition to the airframe.

```mermaid
graph TD
    A[Sensors: Cameras, IMU, RealSense] -->|Raw Data| B(Pixhawk / PX4)
    B -->|Hardware Trigger / Synced IMU| C(Jetson Orin NX - 20W/15W)
    C -->|nvblox GPU Mapping| D(Local Occupancy Grid)
    C -->|YOLOv8/RT-DETR TensorRT| E(Object Detection)
    D & E -->|Blackboard State| F(C++ Behavior Trees)
    F -->|RRT* + Minimum Snap B-Splines| G(Local Trajectory Generation)
    G -->|Control Commands| B
    B -->|Actuator Outputs| H[Motors / ESCs]
```

### Onboard Edge-Compute
- **Compute Stack**: NVIDIA Jetson Orin NX (20W/15W power modes) as the primary Companion Computer.
- **Flight Controller**: Holybro Pixhawk 6C/6X running PX4 Autopilot for low-level attitude control and sensor aggregation.
- **Power & Thermals**: Powered via a dedicated stable 12V/5A (60W) BEC from the flight battery or directly from a regulated wide-input power module to prevent Jetson Orin NX brownouts under peak GPU/CPU compute loads, using a low-profile active heatsink to fit the Holybro X500 V2 frame footprint.

### Zero-RF/GPS Reliance
- The system operates without GPS, magnetometers, telemetry links, or active radio signals.
- **Fail-Safe Isolation**: Automatic hardware/software disconnects if RF signal jamming or microwave interference is detected.

### Thermal-Aware Resource Scheduling
- An onboard thermal monitoring thread runs continuously on the Jetson Orin NX.
- If internal temperatures exceed 80 degrees Celsius under concurrent peak processing loads (VIO tracking, nvblox mapping, and YOLO/RT-DETR inference), the scheduler dynamically downscales non-critical threads:
  - Downscales YOLO/RT-DETR target detection frequency to 10 FPS.
  - Reduces nvblox voxel resolution (e.g., from 5cm to 15cm grids) to reduce GPU memory bandwidth and thermal load.
  - Prioritizes CPU/GPU cores exclusively for the critical 100Hz flight-control, state estimation, and trajectory generation pipelines to prevent computational latency spikes and airframe loss.

---

## 2. Phase 1: Passive State Estimation & VIO

Establishes drift-resistant ego-motion tracking without external global reference frames.

```mermaid
sequenceDiagram
    participant PX4 as Pixhawk (PX4)
    participant Cam as Global Shutter Cameras
    participant Jetson as Jetson Orin NX (VIO)
    
    PX4->>Cam: Hardware trigger pulse (GPIO sync)
    Cam->>Jetson: Captures frame with exposure timestamp
    PX4->>Jetson: High-frequency IMU telemetry (100Hz+)
    Jetson->>Jetson: Compute visual-inertial state estimation
```

### Camera-IMU Synchronization
- **Hardware Triggering**: A hardware trigger line connects a Pixhawk GPIO pin to the camera external sync pins. The Pixhawk fires a pulse to trigger frame capture at exact IMU sampling intervals.
- **Timestamping**: Captured frames are stamped with microsecond-precision hardware timestamps, eliminating USB bus jitter and latency.
- **VIO Pipeline**: Visual-Inertial Odometry is computed on the Jetson using VINS-Fusion or OpenVINS, running at 30Hz for visual tracking and 100Hz for inertial propagation.

### Stabilization Loop
- **MAVLink ODOMETRY**: The Jetson companion computer streams low-latency state estimates to the Pixhawk at 30Hz to 50Hz, where they are fused with the Pixhawk's 200Hz internal IMU data in the EKF2 module.
- **Flight Control Loops**: PX4's internal attitude rate mixing loops must execute at 400Hz+ to guarantee physical flight stability during high-frequency aerodynamic disturbances and wind shear.

---

## 3. Phase 2: Onboard Perception & 3D Mapping

Translates stereoscopic depth streams into a local occupancy memory for real-time path planning.

```mermaid
graph LR
    A[RealSense Depth Stream] -->|CUDA Upload| B(nvblox TSDF Mapping)
    B -->|3D Occupancy Grid| C(Local RRT* Path Planner)
    C -->|Waypoints| D(Minimum Snap + B-Spline Generator)
    D -->|Continuous Trajectory| E[Local Flight Control]
```

### 3D Voxel Mapping
- **Hardware**: Intel RealSense D435i/D455 depth cameras.
- **Software**: **nvblox** (NVIDIA GPU-accelerated TSDF/Voxel mapping).
  - Integrates depth scans into a local 3D volumetric map using CUDA.
  - Generates Euclidean Distance Fields (ESDF) dynamically, allowing the planner to instantly query obstacle distances.

### Trajectory Planning & Avoidance
- **RRT\* Path Planner**: A local 3D RRT* planner samples paths in the free space of the ESDF map, outputting a collision-free waypoint sequence.
- **Trajectory Generator**: A **Minimum Snap Trajectory Generator** with **B-Splines** fits smooth, continuous, and dynamically feasible trajectories to the waypoints, obeying the drone's velocity and acceleration limits.
- **Reactive Obstacle Avoidance**: If the depth sensor detects an unexpected obstacle, nvblox updates the ESDF in sub-milliseconds, triggering an immediate B-spline local trajectory re-plan.

---

## 4. Phase 3: Cognitive Mission Planning

Transitions the drone from basic path following to autonomous, objective-driven behavior.

```mermaid
graph TD
    A[YOLOv8 / RT-DETR TensorRT] -->|Target Detections| B(Blackboard)
    B --> C{C++ Behavior Trees}
    C -->|Success| D[Execute Action: e.g., Hover/Track]
    C -->|Failure| E[Scan/Search Area]
```

### Object Detection Pipeline
- **Models**: Standard YOLOv8 Nano/Small or RT-DETR, compiled via TensorRT for maximum FP16/INT8 inference speed on the Jetson Orin NX's tensor cores.
- **Inference**: Target identification runs at >30 FPS.
- **Integration**: Detections populate a shared **Blackboard** database, supplying semantic labels (e.g., target, threat, landing pad) and 3D spatial coordinates.

### C++ Behavior Trees
- Orchestrated using **BehaviorTree.CPP**.
- Mission tasks are structured hierarchically:
  - `SearchArea` -> `TrackTarget` -> `Inspect` -> `ReturnHome`.
- Decisions are made completely offline based on blackboard changes, removing the need for GCS interaction.

---

## 5. Phase 4: Visual Backtracking & Fail-Safe Extraction

Secures the vehicle and mission data during complete communication or GPS loss.

```mermaid
graph TD
    A[Blackout/Jamming Detected] --> B(Extract Visual Backtracking Logs)
    B --> C[Retrieve Visual Keyframes & Trajectory]
    B --> D[Optical Flow / Lidar Fallback Monitoring]
    C --> E(V-SLAM Pose Graph Optimization)
    E --> F[Real-Time Loop Closure on Return Path]
    F --> G[Precise Landing at Launch Coordinate]
```

### Blackout State Detection
- Instant detection of control/telemetry link failure or active RF jamming signals.
- Triggers the `Visual-Inertial Return-to-Home (RTH)` behavior tree node.

### Visual Loop Closure RTH
- **Outbound Logging**: The system continuously logs visual keyframe descriptors (ORB or SuperPoint) and corresponding VIO poses during the outbound flight.
- **Return Flight**: The drone follows the recorded trajectory in reverse.
- **Drift Correction**: As it flies backward, a real-time Visual SLAM pose graph optimizer aligns incoming camera features with the outbound keyframes. Visual loop closures correct accumulated VIO drift (typically 1-5% of travel distance), bringing the drone to a precise touchdown at its exact launch coordinates.

### Autonomous Energy-Aware Return-to-Home
- The Jetson runs an onboard energy estimator that models remaining battery capacity against the calculated return flight energy cost.
- The estimator accounts for:
  - Real-time wind drift vector (derived from VIO and flight controller command mismatch).
  - Current vehicle payload weight.
  - Average power consumption per meter at the current wind-heading angle.
- If the estimated remaining energy drops to 125% of the calculated return trip cost, the Behavior Tree triggers an automatic mission abort and immediately commands a Return-to-Home.

### Degraded-Sensor Fallback
- The airframe integrates a downward-facing Optical Flow sensor with an active infrared LED and a micro-lidar altimeter connected directly to the Pixhawk.
- If camera tracking confidence drops below acceptable thresholds (due to dust, dynamic occlusions, or camera failures) or if ambient illumination falls below VIO requirements:
  - The Pixhawk immediately overrides all incoming Jetson commands.
  - The flight controller transitions to a deterministic inertial hover state using the optical flow sensor and lidar altimeter.
  - The vehicle initiates a controlled vertical descent to execute a safe landing.

---

## 6. Phase 5: Sim-to-Real Testing Flywheel

Validates software and hardware configurations through a continuous verification pipeline.

```mermaid
graph LR
    A[Code Changes] --> B(synz Sim Warp Physics)
    B -->|Validate Mapping & VIO| C(Software-in-the-Loop SIL)
    C -->|Stress Test Jamming/RF Blackout| D(Hardware-in-the-Loop HIL)
    D --> E(Field Test Validation: X500 V2)
    E -->|Raw Telemetry| F(System Identification Loop)
    F -->|Optimize Drag/Thrust/Latency| B
```

### Simulation & Digital Twin
- **synz Sim**: Built using custom CUDA-accelerated differentiable physics kernels via **NVIDIA Warp**, providing a photorealistic digital twin environment.
  - **Differentiable Physics**: Replaces standard rigid-body engines with a fully differentiable solver. This enables reinforcement learning flight control networks to backpropagate gradients directly through fluid-dynamic equations (rotor wash, wake turbulence, and micro-gusts), training flight models 10 times faster.
  - **Hardware-Accelerated Sensors**: Utilizes Isaac Sim's ray-traced depth sensor simulation to provide high-fidelity streams matching the physical camera specs.
  - **Direct GPU Integration**: Shares memory spaces natively with the Jetson Orin NX's nvblox and TensorRT components for sub-millisecond mapping and detection verification.
- **Jammer Simulation**: Simulates RF blackout conditions, sensor noise, and wind gusts to test VIO resilience.
- **Software-in-the-Loop (SIL)**: Runs the complete Jetson Orin NX autopilot stack in simulation to verify collision avoidance and Behavior Tree logic.

### System Identification (SysID) Feedback Loop
- An automated Python optimization pipeline is established to ingest raw telemetry from physical flight trials (raw IMU streams, motor PWMs, VIO drift rates, and actuator latency logs).
- The pipeline executes gradient-descent optimization to continually align the simulator's aerodynamic drag coefficients, thrust constants, and sensor latency models with real-world physical behavior, minimizing the sim-to-real gap.

### Physical Deployment
- **Hardware**: Holybro X500 V2 Developer Drone.
- **Flight Testing**: Validates hardware sync trigger, nvblox compute overhead, and visual return-to-home accuracy in physical, GPS-denied field trials.

---

## Verification Plan

### Automated Simulation Tests
- Run `synz Sim` regression suites for obstacle avoidance.
- Verify RTH landing accuracy in simulation under simulated 15-knot winds and sensor noise.

### Hardware Validation Tests
- Oscilloscope verification of the microsecond camera-IMU sync pulse.
- Benchmark YOLOv8 / RT-DETR TensorRT execution times on the Jetson Orin NX.
- Static bench tests of the blackout fail-safe and Behavior Tree transition logic.
