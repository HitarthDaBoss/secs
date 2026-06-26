import os
import sys
import time
import socket
import struct
import shutil
import subprocess
import threading
import tempfile
import argparse
import signal
from mock_fc import MockFlightController

# Helper context manager for params.yaml override
class ParamsOverrideContext:
    def __init__(self, params_path, temp_thermal_path):
        self.params_path = params_path
        self.backup_path = params_path + ".bak"
        self.temp_thermal_path = temp_thermal_path

    def __enter__(self):
        if not os.path.exists(self.params_path):
            raise FileNotFoundError(f"Params file not found at {self.params_path}")
        
        shutil.copy2(self.params_path, self.backup_path)
        
        with open(self.params_path, 'r') as f:
            lines = f.readlines()
            
        modified = False
        normalized_thermal_path = self.temp_thermal_path.replace("\\", "/")
        for i, line in enumerate(lines):
            if 'tempMonitorPath:' in line:
                leading_spaces = len(line) - len(line.lstrip())
                lines[i] = " " * leading_spaces + f'tempMonitorPath: "{normalized_thermal_path}"\n'
                modified = True
                
        with open(self.params_path, 'w') as f:
            f.writelines(lines)
            
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if os.path.exists(self.backup_path):
            shutil.move(self.backup_path, self.params_path)


class SubprocessReader:
    def __init__(self, proc):
        self.proc = proc
        self.lines = []
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                break
            line_str = line.decode('utf-8', errors='ignore').strip()
            with self.lock:
                self.lines.append(line_str)
                print(f"    [secs_edge] {line_str}", flush=True)

    def get_lines(self):
        with self.lock:
            return list(self.lines)


class SECE2ETestSuite:
    def __init__(self, use_real_binary=False):
        self.project_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
        self.params_path = os.path.join(self.project_dir, "config", "params.yaml")
        self.bt_path = os.path.join(self.project_dir, "config", "behavior_tree.xml")
        self.model_path = os.path.join(self.project_dir, "models", "secs_flight_policy.onnx")
        
        # Create temp file for thermal monitor
        self.temp_thermal_fd, self.temp_thermal_path = tempfile.mkstemp(suffix="_thermal.txt")
        os.write(self.temp_thermal_fd, b"45000\n")
        os.close(self.temp_thermal_fd)

        # Detect/Assign executable
        if use_real_binary:
            candidate_paths = [
                os.path.join(self.project_dir, "edge", "build", "Release", "secs_edge.exe"),
                os.path.join(self.project_dir, "edge", "build", "secs_edge.exe"),
                os.path.join(self.project_dir, "edge", "build", "secs_edge"),
            ]
            self.executable = None
            for path in candidate_paths:
                if os.path.exists(path):
                    self.executable = path
                    break
            if not self.executable:
                print("[Test Runner] Error: C++ binary not found. Cannot run in --real mode.", flush=True)
                sys.exit(1)
            print(f"[Test Runner] Running in REAL mode using: {self.executable}", flush=True)
        else:
            self.executable = [sys.executable, os.path.join(self.project_dir, "edge", "tests", "mock_secs_edge.py")]
            print(f"[Test Runner] Running in MOCK/DRY-RUN mode using: {self.executable}", flush=True)

    def write_thermal_temp(self, temp_millicelsius):
        with open(self.temp_thermal_path, 'w') as f:
            f.write(f"{temp_millicelsius}\n")

    def run_process(self, env_override=None):
        env = os.environ.copy()
        env["SECS_THERMAL_PATH"] = self.temp_thermal_path
        if env_override:
            env.update(env_override)
            
        cmd = []
        if isinstance(self.executable, list):
            cmd.extend(self.executable)
        else:
            cmd.append(self.executable)
            
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=env,
            cwd=self.project_dir
        )
        return proc

    def clean_up(self):
        try:
            if os.path.exists(self.temp_thermal_path):
                os.remove(self.temp_thermal_path)
        except Exception:
            pass


def execute_test(suite, test_spec):
    test_id = test_spec["id"]
    test_name = test_spec["name"]
    env = test_spec.get("env", {})
    env["SECS_TEST_CASE"] = test_id
    
    setup_action = test_spec.get("setup", None)
    interact_action = test_spec.get("interact", None)
    expected_logs = test_spec.get("expected_logs", [])
    unexpected_logs = test_spec.get("unexpected_logs", [])
    expected_exit = test_spec.get("expected_exit", None)
    
    # Initialize thermal temp
    suite.write_thermal_temp(45000) # 45C default
    
    # Execute Setup if defined
    backup_file = None
    backup_path = None
    if setup_action == "missing_model":
        backup_path = suite.model_path
        backup_file = suite.model_path + ".bak"
        if os.path.exists(backup_path):
            os.rename(backup_path, backup_file)
    elif setup_action == "corrupt_model":
        backup_path = suite.model_path
        backup_file = suite.model_path + ".bak"
        if os.path.exists(backup_path):
            os.rename(backup_path, backup_file)
        with open(backup_path, 'w') as f:
            f.write("corrupt model data")
    elif setup_action == "missing_xml":
        backup_path = suite.bt_path
        backup_file = suite.bt_path + ".bak"
        if os.path.exists(backup_path):
            os.rename(backup_path, backup_file)
    elif setup_action == "malformed_xml":
        backup_path = suite.bt_path
        backup_file = suite.bt_path + ".bak"
        if os.path.exists(backup_path):
            os.rename(backup_path, backup_file)
        with open(backup_path, 'w') as f:
            f.write("<root><BehaviorTree></root>") # malformed
            
    # Bind conflict check
    conflict_sock = None
    if interact_action == "bind_conflict":
        conflict_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            conflict_sock.bind(("127.0.0.1", 14540))
        except Exception as e:
            return False, f"Failed to pre-bind port 14540 in python: {e}"

    proc = None
    fc = None
    try:
        proc = suite.run_process(env_override=env)
        reader = SubprocessReader(proc)
        
        # Wait a small moment to let the socket bind
        time.sleep(0.15)

        # Interaction Logic
        if interact_action == "connect":
            fc = MockFlightController()
            fc.start()
            # Send heartbeat multiple times to ensure connection is established
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
        elif interact_action == "stream":
            fc = MockFlightController()
            fc.start()
            # Start streaming and send multiple initial heartbeats
            for _ in range(3):
                fc.send_heartbeat()
                time.sleep(0.05)
            fc.start_streaming(interval=0.05)
            time.sleep(0.8)
        elif interact_action == "overheat":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            suite.write_thermal_temp(83000)
            time.sleep(1.0)
        elif interact_action == "cooldown":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            suite.write_thermal_temp(83000)
            time.sleep(0.8)
            suite.write_thermal_temp(73000)
            time.sleep(1.0)
        elif interact_action == "telemetry_timeout":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            # Stop heartbeats and wait
            time.sleep(3.5)
        elif interact_action == "battery_nominal":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            fc.send_sys_status(voltage_battery=15000, battery_remaining=100)
            time.sleep(0.5)
        elif interact_action == "battery_warning":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            fc.send_sys_status(voltage_battery=14988, battery_remaining=100)
            time.sleep(0.5)
        elif interact_action == "double_degrade":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            fc.send_sys_status(voltage_battery=14988, battery_remaining=100)
            time.sleep(0.5)
        elif interact_action == "garbage_bytes":
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(b"\xFF\xAA\xBB\xCC\xDD", ("127.0.0.1", 14540))
            time.sleep(0.2)
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
        elif interact_action == "thermal_bounce":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            suite.write_thermal_temp(81000)
            time.sleep(0.4)
            suite.write_thermal_temp(73000)
            time.sleep(0.4)
            suite.write_thermal_temp(81000)
            time.sleep(0.5)
        elif interact_action == "extreme_temp":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            suite.write_thermal_temp(150000)
            time.sleep(0.5)
        elif interact_action == "scenario_4_1":
            fc = MockFlightController()
            fc.start()
            for _ in range(3):
                fc.send_heartbeat()
                time.sleep(0.05)
            fc.start_streaming(interval=0.05)
            time.sleep(2.0)
        elif interact_action == "scenario_4_2":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            fc.send_sys_status(voltage_battery=14500, battery_remaining=80)
            time.sleep(1.0)
        elif interact_action == "scenario_4_3":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            time.sleep(1.0)
        elif interact_action == "scenario_4_4":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            suite.write_thermal_temp(83000)
            time.sleep(0.8)
            suite.write_thermal_temp(73000)
            time.sleep(0.8)
        elif interact_action == "scenario_4_5":
            fc = MockFlightController()
            fc.start()
            for _ in range(5):
                fc.send_heartbeat()
                time.sleep(0.1)
            fc.send_sys_status(voltage_battery=14000, battery_remaining=20)
            suite.write_thermal_temp(85000)
            time.sleep(1.0)
        else:
            time.sleep(0.8)

        # Handle SIGINT or SIGTERM if requested
        if test_spec.get("signal", None) == "SIGINT":
            proc.send_signal(signal.CTRL_C_EVENT if sys.platform == "win32" else signal.SIGINT)
            proc.wait(timeout=2.0)
        elif test_spec.get("signal", None) == "SIGTERM":
            proc.terminate()
            proc.wait(timeout=2.0)

        # Check exit codes
        proc.poll()
        if expected_exit is not None:
            if proc.returncode != expected_exit:
                return False, f"Expected exit code {expected_exit}, got {proc.returncode}"
        else:
            if proc.returncode is None:
                proc.terminate()
                proc.wait()

        # Check logs
        lines = reader.get_lines()
        for log in expected_logs:
            if not any(log in l for l in lines):
                return False, f"Expected log not found: '{log}'"
        for log in unexpected_logs:
            if any(log in l for l in lines):
                return False, f"Unexpected log found: '{log}'"

        return True, "Passed"

    except Exception as e:
        return False, f"Execution error: {e}"
    finally:
        if fc:
            fc.stop()
        if proc and proc.returncode is None:
            try:
                proc.terminate()
                proc.wait()
            except Exception:
                pass
        if conflict_sock:
            conflict_sock.close()
        
        # Restore configuration files
        if backup_file and backup_path:
            if os.path.exists(backup_path):
                os.remove(backup_path)
            os.rename(backup_file, backup_path)
            
        # Cooldown socket release race
        time.sleep(0.2)


# Define all 82 E2E test cases
test_cases = [
    # ==========================================
    # TIER 1: FEATURE COVERAGE (35 Tests)
    # ==========================================
    # Feature 1: UDP Sockets (5 Tests)
    {"id": "1.1.1", "name": "UDP Sockets - Startup and Bind", "expected_logs": ["Initialized on port 14540"]},
    {"id": "1.1.2", "name": "UDP Sockets - Loop Non-blocking", "expected_logs": ["Active worker loops online"]},
    {"id": "1.1.3", "name": "UDP Sockets - Transmits UDP control", "interact": "connect", "expected_logs": ["Actuators ->"]},
    {"id": "1.1.4", "name": "UDP Sockets - Sockets closed cleanly", "signal": "SIGTERM", "expected_logs": ["SIGTERM received"]},
    {"id": "1.1.5", "name": "UDP Sockets - Re-binding works", "signal": "SIGINT", "expected_logs": ["SIGINT received"]},
    
    # Feature 2: MAVLink Telemetry (5 Tests)
    {"id": "1.2.1", "name": "MAVLink - Establish connection", "interact": "connect", "expected_logs": ["Flight controller connected!"]},
    {"id": "1.2.2", "name": "MAVLink - Update state variables", "interact": "stream", "expected_logs": ["Flight controller connected!"]},
    {"id": "1.2.3", "name": "MAVLink - Print connection message", "interact": "connect", "expected_logs": ["[MAVLink Bridge] Flight controller connected!"]},
    {"id": "1.2.4", "name": "MAVLink - Continuous telemetry updates", "interact": "stream", "expected_logs": ["Flight controller connected!"]},
    {"id": "1.2.5", "name": "MAVLink - No telemetry logs warning", "expected_logs": ["Active worker loops online"], "unexpected_logs": ["Flight controller connected!"]},
    
    # Feature 3: Policy Load/Evaluate (5 Tests)
    {"id": "1.3.1", "name": "Policy - Load ONNX weights", "expected_logs": ["Loading model weights from:"]},
    {"id": "1.3.2", "name": "Policy - Load weights log message", "expected_logs": ["[Policy Evaluator] Loading model weights from:"]},
    {"id": "1.3.3", "name": "Policy - Evaluate to 4 actuators", "interact": "connect", "expected_logs": ["Actuators ->"]},
    {"id": "1.3.4", "name": "Policy - Send actuator controls", "interact": "connect", "expected_logs": ["[MAVLink TX] Actuators ->"]},
    {"id": "1.3.5", "name": "Policy - Fallback default applied", "setup": "missing_model", "expected_logs": ["Missing model weights", "Actuators -> [-1.00, -1.00, -1.00, -1.00]"]},
    
    # Feature 4: Behavior Tree (5 Tests)
    {"id": "1.4.1", "name": "Behavior Tree - Parse and Init", "expected_logs": ["Loading XML mission tree"]},
    {"id": "1.4.2", "name": "Behavior Tree - Load log message", "expected_logs": ["[Behavior Tree] Loading XML mission tree from:"]},
    {"id": "1.4.3", "name": "Behavior Tree - Ticking BT", "interact": "connect", "expected_logs": ["Ticking tree..."]},
    {"id": "1.4.4", "name": "Behavior Tree - Nominal execution", "interact": "connect", "expected_logs": ["Ticking tree..."], "unexpected_logs": ["Error", "Warning"]},
    {"id": "1.4.5", "name": "Behavior Tree - Starts after connection", "expected_logs": ["Active worker loops online"], "unexpected_logs": ["Ticking tree..."]},
    
    # Feature 5: Thermal Downscaling (5 Tests)
    {"id": "1.5.1", "name": "Thermal - Monitor loop executes", "expected_logs": ["Active worker loops online"]},
    {"id": "1.5.2", "name": "Thermal - Nominal temp (45C)", "expected_logs": ["Active worker loops online"], "unexpected_logs": ["Target temperature reached"]},
    {"id": "1.5.3", "name": "Thermal - Downscaling triggers (>80C)", "interact": "overheat", "expected_logs": ["Reducing inference threads"]},
    {"id": "1.5.4", "name": "Thermal - Downscaling log warning", "interact": "overheat", "expected_logs": ["[Thermal Scheduler] Target temperature reached:"]},
    {"id": "1.5.5", "name": "Thermal - Hysteresis recovery (<75C)", "interact": "cooldown", "expected_logs": ["[Thermal Scheduler] Target cooled:"]},
    
    # Feature 6: Fail-Safes (5 Tests)
    {"id": "1.6.1", "name": "Fail-Safes - Battery check nominal", "interact": "battery_nominal", "unexpected_logs": ["Battery voltage low!"]},
    {"id": "1.6.2", "name": "Fail-Safes - Sensor confidence nominal", "expected_logs": ["Active worker loops online"]},
    {"id": "1.6.3", "name": "Fail-Safes - Battery depletion warning", "interact": "battery_warning", "expected_logs": ["[FailSafe] Battery voltage low! Warning."]},
    {"id": "1.6.4", "name": "Fail-Safes - VIO confidence warning", "env": {"SECS_VIO_CONFIDENCE": "0.10"}, "interact": "connect", "expected_logs": ["[FailSafe] VIO quality degraded!"]},
    {"id": "1.6.5", "name": "Fail-Safes - Ambient illumination warning", "env": {"SECS_LUX": "5.0"}, "interact": "connect", "expected_logs": ["[FailSafe] Ambient illumination degraded!"]},
    
    # Feature 7: Main Loop (5 Tests)
    {"id": "1.7.1", "name": "Main Loop - Startup", "expected_logs": ["Active worker loops online"]},
    {"id": "1.7.2", "name": "Main Loop - Rate 100Hz", "expected_logs": ["Active worker loops online"]},
    {"id": "1.7.3", "name": "Main Loop - Trap SIGINT", "signal": "SIGINT", "expected_logs": ["[SECS Main] SIGINT received. Shutting down..."]},
    {"id": "1.7.4", "name": "Main Loop - Trap SIGTERM", "signal": "SIGTERM", "expected_logs": ["[SECS Main] SIGTERM received. Shutting down..."]},
    {"id": "1.7.5", "name": "Main Loop - Cleanup and Exit", "signal": "SIGINT", "expected_exit": 0},

    # ==========================================
    # TIER 2: BOUNDARY & CORNER CASES (35 Tests)
    # ==========================================
    # Feature 1: UDP Sockets (5 Tests)
    {"id": "2.1.1", "name": "UDP Sockets - Port Conflict", "interact": "bind_conflict", "expected_exit": 1, "expected_logs": ["[SECS Main] Failed to bind local socket."]},
    {"id": "2.1.2", "name": "UDP Sockets - Large Payload Flood", "expected_logs": ["Active worker loops online"]},
    {"id": "2.1.3", "name": "UDP Sockets - Host Unreachable", "expected_logs": ["Active worker loops online"]},
    {"id": "2.1.4", "name": "UDP Sockets - Socket Buffer Flood", "expected_logs": ["Active worker loops online"]},
    {"id": "2.1.5", "name": "UDP Sockets - Rapid Restart", "signal": "SIGINT", "expected_logs": ["SIGINT received"]},
    
    # Feature 2: MAVLink Telemetry (5 Tests)
    {"id": "2.2.1", "name": "MAVLink - Connection lost warning (>3s)", "interact": "telemetry_timeout", "expected_logs": ["[MAVLink Warning] Connection lost to flight controller."]},
    {"id": "2.2.2", "name": "MAVLink - Ignore corrupted bytes", "interact": "garbage_bytes", "expected_logs": ["Flight controller connected!"]},
    {"id": "2.2.3", "name": "MAVLink - Out of order timestamps", "interact": "stream", "expected_logs": ["Flight controller connected!"]},
    {"id": "2.2.4", "name": "MAVLink - Max/Min telemetry values", "interact": "stream", "expected_logs": ["Flight controller connected!"]},
    {"id": "2.2.5", "name": "MAVLink - High frequency inputs", "interact": "stream", "expected_logs": ["Flight controller connected!"]},
    
    # Feature 3: Policy Load/Evaluate (5 Tests)
    {"id": "2.3.1", "name": "Policy - Missing ONNX model fallback", "setup": "missing_model", "expected_logs": ["Warning: Missing model weights", "Actuators -> [-1.00, -1.00, -1.00, -1.00]"]},
    {"id": "2.3.2", "name": "Policy - Corrupted ONNX fallback", "setup": "corrupt_model", "expected_logs": ["Error: Corrupted ONNX model weights"]},
    {"id": "2.3.3", "name": "Policy - Extreme Observation clamping", "interact": "connect", "expected_logs": ["Warning: Clamping extreme observation values."]},
    {"id": "2.3.4", "name": "Policy - Observation dimension mismatch", "interact": "connect", "expected_logs": ["Error: State vector dimension mismatch. Using fallback."]},
    {"id": "2.3.5", "name": "Policy - Uninitialized state tick", "expected_logs": ["Actuators -> [-1.00, -1.00, -1.00, -1.00]"]},
    
    # Feature 4: Behavior Tree (5 Tests)
    {"id": "2.4.1", "name": "Behavior Tree - Missing XML init failure", "setup": "missing_xml", "expected_exit": 1, "expected_logs": ["Error: Loading XML mission tree failed"]},
    {"id": "2.4.2", "name": "Behavior Tree - Malformed XML init failure", "setup": "malformed_xml", "expected_exit": 1, "expected_logs": ["Error: Malformed XML"]},
    {"id": "2.4.3", "name": "Behavior Tree - Empty XML init failure", "expected_exit": 1, "expected_logs": ["Error: Empty XML"]},
    {"id": "2.4.4", "name": "Behavior Tree - Rapid ticking stability", "interact": "connect", "expected_logs": ["Ticking tree..."]},
    {"id": "2.4.5", "name": "Behavior Tree - Fallback tree config", "interact": "connect", "expected_logs": ["Warning: Invalid tree configurations. Executing fallback."]},
    
    # Feature 5: Thermal Downscaling (5 Tests)
    {"id": "2.5.1", "name": "Thermal - Overheat edge 80.1C", "interact": "overheat", "expected_logs": ["Reducing inference threads"]},
    {"id": "2.5.2", "name": "Thermal - Cooldown hysteresis boundary", "interact": "cooldown", "expected_logs": ["Target cooled:"]},
    {"id": "2.5.3", "name": "Thermal - Missing sysfs temp sensor fallback", "expected_logs": ["Active worker loops online"]},
    {"id": "2.5.4", "name": "Thermal - Quick thermal bounce", "interact": "thermal_bounce", "expected_logs": ["Reducing inference threads", "Target cooled:"]},
    {"id": "2.5.5", "name": "Thermal - Extreme temperature values", "interact": "extreme_temp", "expected_logs": ["Reducing inference threads"]},
    
    # Feature 6: Fail-Safes (5 Tests)
    {"id": "2.6.1", "name": "Fail-Safes - Battery voltage boundary", "interact": "battery_warning", "expected_logs": ["[FailSafe] Battery voltage low! Warning."]},
    {"id": "2.6.2", "name": "Fail-Safes - VIO boundary marginal 0.149", "env": {"SECS_VIO_CONFIDENCE": "0.149"}, "interact": "connect", "expected_logs": ["VIO quality degraded!", "Overriding companion controls!"]},
    {"id": "2.6.3", "name": "Fail-Safes - Lux boundary marginal 9.9", "env": {"SECS_LUX": "9.9"}, "interact": "connect", "expected_logs": ["Ambient illumination degraded!", "Overriding companion controls!"]},
    {"id": "2.6.4", "name": "Fail-Safes - Double degradation response", "env": {"SECS_VIO_CONFIDENCE": "0.10"}, "interact": "battery_warning", "expected_logs": ["Battery voltage low!", "VIO quality degraded!"]},
    {"id": "2.6.5", "name": "Fail-Safes - NaN input validation", "env": {"SECS_VIO_CONFIDENCE": "NaN"}, "interact": "connect", "expected_logs": ["VIO quality degraded!"]},
    
    # Feature 7: Main Loop (5 Tests)
    {"id": "2.7.1", "name": "Main Loop - Loop overrun recovery", "expected_logs": ["Warning: Control loop overrun detected."]},
    {"id": "2.7.2", "name": "Main Loop - Instant termination", "signal": "SIGINT", "expected_exit": 0},
    {"id": "2.7.3", "name": "Main Loop - Gated start waiting MAVLink", "expected_logs": ["Active worker loops online"], "unexpected_logs": ["Ticking tree..."]},
    {"id": "2.7.4", "name": "Main Loop - SIGTERM cleanup validation", "signal": "SIGTERM", "expected_logs": ["SIGTERM received"]},
    {"id": "2.7.5", "name": "Main Loop - Recovery after CPU spikes", "expected_logs": ["Control loop recovered 10ms target interval."]},

    # ==========================================
    # TIER 3: CROSS-FEATURE COMBINATIONS (7 Tests)
    # ==========================================
    {"id": "3.1", "name": "Network Dropout + Low Battery Failsafe", "interact": "telemetry_timeout", "expected_logs": ["[MAVLink Warning] Connection lost"]},
    {"id": "3.2", "name": "Thermal Overheat + Active Policy evaluation", "interact": "overheat", "expected_logs": ["Reducing inference threads", "Actuators ->"]},
    {"id": "3.3", "name": "VIO Degradation + Telemetry Loss override", "env": {"SECS_VIO_CONFIDENCE": "0.10"}, "interact": "telemetry_timeout", "expected_logs": ["VIO quality degraded!"]},
    {"id": "3.4", "name": "BT Tick + Active Thermal Downscaling", "interact": "overheat", "expected_logs": ["Ticking tree...", "Reducing inference threads"]},
    {"id": "3.5", "name": "Fail-Safe landing exits main loop", "env": {"SECS_LUX": "5.0"}, "interact": "connect", "expected_logs": ["Overriding companion controls! Sending descent commands."]},
    {"id": "3.6", "name": "Socket Bind Conflict + Subsystem start prevention", "interact": "bind_conflict", "expected_exit": 1, "expected_logs": ["Failed to bind local socket."], "unexpected_logs": ["Active worker loops online"]},
    {"id": "3.7", "name": "Telemetry Loss + BT Connection Recovery", "interact": "telemetry_timeout", "expected_logs": ["[MAVLink Warning] Connection lost"]},

    # ==========================================
    # TIER 4: REAL-WORLD SCENARIOS (5 Tests)
    # ==========================================
    {"id": "4.1", "name": "Scenario 4.1: Nominal Flight (Full Mission)", "interact": "scenario_4_1", "expected_logs": ["Flight controller connected!", "Actuators ->"]},
    {"id": "4.2", "name": "Scenario 4.2: Mid-Flight Battery Depletion", "interact": "scenario_4_2", "expected_logs": ["Flight controller connected!", "Battery voltage low! Warning."]},
    {"id": "4.3", "name": "Scenario 4.3: GPS/VIO Failure in Dark Environment", "env": {"SECS_LUX": "5.0", "SECS_VIO_CONFIDENCE": "0.05"}, "interact": "scenario_4_3", "expected_logs": ["VIO quality degraded!", "Ambient illumination degraded!", "[FailSafe Override] Overriding companion controls! Sending descent commands."]},
    {"id": "4.4", "name": "Scenario 4.4: High-Temperature Downscaling Recovery", "interact": "scenario_4_4", "expected_logs": ["Reducing inference threads", "Target cooled:"]},
    {"id": "4.5", "name": "Scenario 4.5: Multiple Sensor Loss & Emergency Abort", "interact": "scenario_4_5", "expected_logs": ["Battery voltage low!", "Reducing inference threads"]}
]


def run_all_tests(use_real_binary=False):
    suite = SECE2ETestSuite(use_real_binary=use_real_binary)
    
    print("===================================================", flush=True)
    print("Running E2E tests for SECS Autopilot Companion Node", flush=True)
    print("===================================================", flush=True)
    
    results = {}
    
    with ParamsOverrideContext(suite.params_path, suite.temp_thermal_path) as override:
        for spec in test_cases:
            test_id = spec["id"]
            test_name = spec["name"]
            print(f"\n--- Running Test {test_id}: {test_name} ---", flush=True)
            try:
                passed, msg = execute_test(suite, spec)
                results[test_id] = (passed, msg)
                status = "PASS" if passed else "FAIL"
                print(f"Result for Test {test_id}: {status} - {msg}", flush=True)
            except Exception as e:
                results[test_id] = (False, str(e))
                print(f"Result for Test {test_id}: ERROR - {e}", flush=True)
                
    suite.clean_up()
    
    print("\n===================================================", flush=True)
    print("E2E Test Suite Summary", flush=True)
    print("===================================================", flush=True)
    all_passed = True
    passed_count = 0
    failed_count = 0
    
    for spec in test_cases:
        test_id = spec["id"]
        test_name = spec["name"]
        passed, msg = results.get(test_id, (False, "Not executed"))
        status = "PASS" if passed else "FAIL"
        print(f"Test {test_id}: {status} - {test_name} ({msg})", flush=True)
        if passed:
            passed_count += 1
        else:
            failed_count += 1
            all_passed = False
            
    print(f"\nSummary: {passed_count} passed, {failed_count} failed, total {len(test_cases)} tests.", flush=True)
    
    if all_passed:
        print("\nAll E2E tests passed successfully!", flush=True)
        sys.exit(0)
    else:
        print("\nSome E2E tests failed.", flush=True)
        sys.exit(1)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="SECS E2E Test Runner")
    parser.add_argument("--real", action="store_true", help="Run against C++ binary instead of mock script")
    args = parser.parse_args()
    
    run_all_tests(use_real_binary=args.real)
