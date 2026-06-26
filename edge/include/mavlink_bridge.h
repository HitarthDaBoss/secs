#pragma once

#include <string>
#include <mutex>
#include <thread>
#include <atomic>
#include <cstdint>



// Forward declarations of internal MAVLink message structures.
// Prevents exposing raw MAVLink types directly in this header file,
// which minimizes build dependencies and compile times.
struct __mavlink_message;
typedef __mavlink_message mavlink_message_t;



namespace secs {

#ifdef _WIN32
using SocketType = uintptr_t;
#else
using SocketType = int;
#endif

/**
 * @brief Thread-safe telemetry snapshot representing the state of the drone.
 * 
 * Filled dynamically by the MAVLink receiver thread from PX4 EKF2 outputs.
 */
struct TelemetryState {

    // Unix epoch timestamp in microseconds.
    uint64_t timestampUs = 0;


    // North coordinate in local local origin frame (meters).
    float positionX = 0.0f;


    // East coordinate in local local origin frame (meters).
    float positionY = 0.0f;


    // Down coordinate in local local origin frame (meters, negative is altitude).
    float positionZ = 0.0f;


    // Unit quaternion attitude representation: W component.
    float qw = 1.0f;


    // Unit quaternion attitude representation: X component.
    float qx = 0.0f;


    // Unit quaternion attitude representation: Y component.
    float qy = 0.0f;


    // Unit quaternion attitude representation: Z component.
    float qz = 0.0f;


    // Ground speed component heading North (meters/second).
    float velocityX = 0.0f;


    // Ground speed component heading East (meters/second).
    float velocityY = 0.0f;


    // Ground speed component heading Down (meters/second).
    float velocityZ = 0.0f;


    // Rotational velocity around body X-axis (radians/second).
    float rollSpeed = 0.0f;


    // Rotational velocity around body Y-axis (radians/second).
    float pitchSpeed = 0.0f;


    // Rotational velocity around body Z-axis (radians/second).
    float yawSpeed = 0.0f;


    // Current voltage reading of the power distribution board (Volts).
    float batteryVoltage = 0.0f;


    // Remaining battery percentage capacity scale: 0.0 (empty) to 1.0 (full).
    float batteryRemainingPct = 0.0f;


    // Motor activation state: true if safety is off and motors are running.
    bool isArmed = false;


    // Current active flight mode index from the PX4 state machine.
    uint8_t flightMode = 0;

};



/**
 * @brief Manages the socket link and deserialization of MAVLink frames.
 */
class MavlinkBridge {
public:

    // Constructor: clears default descriptors and tracking states.
    MavlinkBridge();


    // Destructor: ensures background threads are joined and sockets closed.
    ~MavlinkBridge();


    /**
     * @brief Creates and binds a socket for UDP communication.
     * 
     * @param targetIp Target IP address of the flight controller receiver.
     * @param localPort local port number to bind for telemetry (e.g. 14540).
     * @param targetPort remote target port to transmit commands to (e.g. 14557).
     * @return true if socket binds successfully, false otherwise.
     */
    bool init(const std::string& targetIp, int localPort, int targetPort);


    /**
     * @brief Spawns asynchronous loops in background threads.
     */
    void start();


    /**
     * @brief Signals loops to exit, joins threads, and closes sockets.
     */
    void stop();


    /**
     * @brief Thread-safe getter to copy telemetry parameters.
     * @return Copy of the current state structure.
     */
    TelemetryState getTelemetryState();


    /**
     * @brief Serializes and transmits actuator target control frames.
     * @param controls Array containing 4 floats between -1.0f and 1.0f.
     */
    void sendActuatorControls(const float controls[4]);


    /**
     * @brief Packs and sends a system heartbeat to PX4 to maintain link.
     */
    void sendHeartbeat();


    /**
     * @brief Returns connection health status.
     * @return true if valid heartbeats were received in the last 3 seconds.
     */
    bool isConnected() const { return m_isConnected; }


private:

    // Reads raw socket bytes continuously. Runs in background thread.
    void rxThreadLoop();


    // Transmits periodic heartbeat frames. Runs in background thread.
    void txThreadLoop();


    // Unpacks messages and updates the telemetry states.
    void handleMessage(const mavlink_message_t& message);


    // Target IP address of the Pixhawk receiver.
    std::string m_targetIp;


    // Local UDP port to bind to.
    int m_localPort;


    // Target UDP port to send commands to.
    int m_targetPort;


    // File descriptor/handle of the open socket.
    SocketType m_socketFd;


    // Multi-threaded state execution flag.
    std::atomic<bool> m_running;


    // Handle to the background receiver thread.
    std::thread m_rxThread;


    // Handle to the background heartbeat transmitter thread.
    std::thread m_txThread;


    // Mutex guarding read/write access to the state struct.
    std::mutex m_stateMutex;


    // Stores latest telemetry data from the flight controller.
    TelemetryState m_latestState;


    // Track connection health.
    std::atomic<bool> m_isConnected;


    // Timestamp of the last received heartbeat in milliseconds.
    uint64_t m_lastHeartbeatRxTimeMs;

};

} // namespace secs