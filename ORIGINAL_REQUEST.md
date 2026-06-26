# Original User Request

## Initial Request — 2026-06-26T16:47:47+07:00

Implement and document the C++ source files for the SECS companion computer node based on the definitions in the header files.

Working directory: c:\Users\Adminb\OneDrive\Documents\Projects\secs
Integrity mode: development

## Requirements

### R1. Complete C++ Implementations
Implement the C++ source files in `edge/src/` to match the interfaces declared in `edge/include/`:
- `mavlink_bridge.cpp`: Establish UDP socket communication (supporting Winsock2 on Windows, POSIX on Linux) and decode MAVLink messages (heartbeats and odometry).
- `policy_evaluator.cpp`: Simulate neural network policy runtime evaluations.
- `behavior_tree.cpp`: Parse behavior tree structures and execute nodes.
- `thermal_scheduler.cpp`: Run thread monitoring loops tracking temperature logs (sysfs).
- `fail_safes.cpp`: Execute battery capacity checks and sensor tracking quality alarms.
- `main.cpp`: Main control node, regulating loop frequency to 100Hz and trapping terminate signals cleanly.

### R2. Detailed Documentation & Spacing
- Every single line of code in the `.cpp` files must have comments explaining what it does (including variable declarations, arithmetic operations, function calls, and loop conditions).
- Use generous vertical spacing (empty lines) between functions and logical blocks to ensure high maintainability.

### R3. Cross-Platform Compatibility
- Ensure all socket operations and file read operations compile and run on both Windows (MSVC/Mingw) and Linux (GCC).

## Acceptance Criteria

### Compilation & Execution
- Build directory `edge/build` can be created, and `cmake ..` and `cmake --build .` execute successfully without warnings or errors.
- The compiled `secs_edge` executable runs and prints out telemetry states periodically.
- Every method declared in the headers is fully implemented in the source files.
- Heavy documentation on every line of code in the `.cpp` files.
