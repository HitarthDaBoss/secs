# synzcuor - Technical Product Requirements Document (PRD)
## Project Code: SECS (Simulation-to-Edge Co-Synthesis)
**Target Stakeholders**: Jeremy, Ouya, Andy, Hitarth  
**Date**: June 25, 2026

---

## 1. Executive Summary & Objective

The objective of this document is to define the technical requirements for synzcuor’s SECS platform. The platform is engineered to replace traditional heuristic-based flight controllers with a software-defined autopilot brain.

### 1.1 The SECS Paradigm
The Simulation-to-Edge Co-Synthesis (SECS) paradigm establishes a unified workflow where neural network policies are trained in a high-fidelity simulation environment and directly synthesized for deployment on edge hardware. This eliminates the "reality gap" by ensuring the simulated training environment and the physical edge deployment share a synchronized mathematical foundation.

### 1.2 Software-Defined Autopilot Brain
The system moves away from rigid control laws toward a software-defined architecture. This "autopilot brain" is capable of end-to-end processing of sensor data to produce motor commands, allowing for adaptive flight behaviors that are not possible with standard PID tuning.

### 1.3 Visual-Only GPS-Denied Navigation
The primary operational goal is the achievement of Visual-Only navigation in GPS-denied environments. The system must maintain localization and flight stability using only visual telemetry, removing reliance on external satellite signals.

---

## 2. Core System Architecture

The architecture is composed of three primary interconnected modules.

```mermaid
graph TD
    A[synz Sim: Differentiable Physics] -->|Gradient-Decent Trained Policies| B[synz Edge: C++ Runtime Policy]
    B -->|Physical Telemetry: IMU, PWM, VIO| C[SysID Feedback Loop]
    C -->|Gradient Alignment Optimization| A
```

### 2.1 synz Sim: Differentiable Physics Simulator
- **Purpose**: Serves as the primary training ground for neural flight policies.
- **Functionality**: Employs differentiable physics to allow gradients to flow from the environment back into the policy optimizer.
- **Accuracy**: Must model aerodynamic forces, motor torque, and gravity with high precision to support direct transfer to hardware.

### 2.2 synz Edge: Onboard Lightweight C++ Policy
- **Purpose**: The runtime environment executing the trained policy on the drone.
- **Implementation**: Developed in optimized C++ to minimize latency and memory overhead.
- **Execution**: Converts high-level mission objectives and sensor inputs into low-level actuator commands in real-time.

### 2.3 SysID Feedback Loop
- **Purpose**: Continuous refinement of the simulation model.
- **Mechanism**: Uses real-world flight data to perform System Identification (SysID).
- **Iteration**: Discrepancies between simulated predictions and actual telemetry are used to update simulator parameters, ensuring the simulator evolves alongside the physical hardware.

---

## 3. Detailed Functional Requirements

| Requirement ID | Feature | Specification |
| :--- | :--- | :--- |
| **FR-3.1** | Control Loop Frequency | The system must maintain a minimum control loop frequency of 100Hz to ensure flight stability. |
| **FR-3.2** | Visual Obstacle Avoidance | Real-time detection and path re-planning to avoid static and dynamic obstacles using visual sensors. |
| **FR-3.3** | Passive VIO | Implementation of Passive Visual-Inertial Odometry (VIO) for state estimation without active signal emission. |
| **FR-3.4** | API Compatibility | Full compatibility with ArduPilot and PX4 ecosystems via the MAVLink protocol. |

### 3.1 MAVLink Integration
- The SECS platform must act as a companion computer or a high-level controller that communicates with flight stacks (ArduPilot/PX4).
- It must support standard MAVLink message sets for telemetry, mission commands, and manual overrides.

---

## 4. Hardware and Infrastructure Specs

The SECS platform is designed for high-performance edge computing and specific sensor suites.

### 4.1 Compute Modules
- **NVIDIA AGX Orin**: Primary target for high-complexity missions requiring maximum FLOPs for visual processing.
- **NVIDIA Nano / Orin Nano**: Secondary target for lightweight, cost-effective deployments with optimized model architectures.

### 4.2 Sensors and Frames
- **Intel RealSense Depth Camera**: Required for spatial awareness and depth perception in visual navigation tasks.
- **Developer Drone Airframes**: Standardized quadcopter frames equipped with the necessary mounting and power distribution for the NVIDIA compute modules and RealSense cameras.

---

## 5. Software Development Standards & Testing

### 5.1 Custom Simulator Testing
All code changes and policy updates must undergo rigorous validation within the synz Sim environment. This includes:
- Stochastic testing of environmental variables (wind, lighting).
- Corner-case maneuver validation.
- Simulated hardware failure scenarios.

### 5.2 Real-World Telemetry Validation
Final validation requires a closed-loop feedback process:
- Physical flight data is captured via onboard logging.
- Telemetry is compared against simulator predictions.
- SysID updates are triggered if the error threshold exceeds defined parameters.

### 5.3 Coding Practices
- **Languages**: C++ for performance-critical edge logic; CUDA for GPU-accelerated vision and inference tasks.
- **Security**: Implementation of secure coding practices to prevent unauthorized access to flight control systems and telemetry data.
- **Optimization**: Memory management must be explicit to prevent leaks during long-endurance missions.
