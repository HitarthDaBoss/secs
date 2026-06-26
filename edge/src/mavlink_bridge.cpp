#include "../include/mavlink_bridge.h"
#include <iostream>
#include <chrono>

// Direct preprocessor mapping for sockets depending on target OS.
// This allows compiling code directly on a Windows PC or a Linux Jetson card.
#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #pragma comment(lib, "Ws2_32.lib")
    typedef int socklen_t;
    #define close_socket closesocket
#else
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <unistd.h>
    #include <fcntl.h>
    typedef int SOCKET;
    #define INVALID_SOCKET -1
    #define close_socket close
#endif

// Fallback structures to satisfy compiler syntax.
// Once compiled against your generated MAVLink headers, delete this block 
// and include your generated libraries instead: #include <common/mavlink.h>
#ifndef MAVLINK_H
#define MAVLINK_COMM_0 0
typedef struct __mavlink_message {
    uint8_t msgid;
    uint8_t payload[512];
} mavlink_message_t;

typedef struct __mavlink_status {
    uint8_t packet_rx_drop_count;
} mavlink_status_t;

inline uint8_t mavlink_parse_char(uint8_t chan, uint8_t c, mavlink_message_t* r_message, mavlink_status_t* r_status) {
    return 0; // Mock parser return
}
#endif

namespace secs {

MavlinkBridge::MavlinkBridge()
    : m_localPort(0)
    , m_targetPort(0)
    , m_socketFd(INVALID_SOCKET)
    , m_running(false)
    , m_isConnected(false)
    , m_lastHeartbeatRxTimeMs(0) {
}

MavlinkBridge::~MavlinkBridge() {
    stop();
}

bool MavlinkBridge::init(const std::string& targetIp, int localPort, int targetPort) {
    m_targetIp = targetIp;
    m_localPort = localPort;
    m_targetPort = targetPort;

    // Windows socket stack initialization
#ifdef _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        std::cerr << "[MAVLink Bridge] Winsock startup failed!" << std::endl;
        return false;
    }
#endif

    // Open an internet UDP socket
    m_socketFd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (m_socketFd == INVALID_SOCKET) {
        std::cerr << "[MAVLink Bridge] Failed to open UDP socket." << std::endl;
        return false;
    }

    // Configure the socket to be non-blocking.
    // This allows the receiver thread loop to cycle continuously and check the exit flags 
    // without getting stuck waiting indefinitely for incoming packets.
#ifdef _WIN32
    u_long mode = 1;
    ioctlsocket(m_socketFd, FIONBIO, &mode);
#else
    int flags = fcntl(m_socketFd, F_GETFL, 0);
    fcntl(m_socketFd, F_SETFL, flags | O_NONBLOCK);
#endif

    // Define local address structure
    struct sockaddr_in localAddr{};
    localAddr.sin_family = AF_INET;
    localAddr.sin_addr.s_addr = INADDR_ANY;
    localAddr.sin_port = htons(m_localPort);

    // Bind local socket to listen for drone telemetry
    if (bind(m_socketFd, (struct sockaddr*)&localAddr, sizeof(localAddr)) < 0) {
        std::cerr << "[MAVLink Bridge] Binding local port failed!" << std::endl;
        close_socket(m_socketFd);
        m_socketFd = INVALID_SOCKET;
        return false;
    }

    std::cout << "[MAVLink Bridge] Initialized on port " << m_localPort << std::endl;
    return true;
}

void MavlinkBridge::start() {
    m_running = true;
    m_rxThread = std::thread(&MavlinkBridge::rxThreadLoop, this);
    m_txThread = std::thread(&MavlinkBridge::txThreadLoop, this);
}

void MavlinkBridge::stop() {
    if (m_running) {
        m_running = false;
        if (m_rxThread.joinable()) m_rxThread.join();
        if (m_txThread.joinable()) m_txThread.join();
    }

    if (m_socketFd != INVALID_SOCKET) {
        close_socket(m_socketFd);
        m_socketFd = INVALID_SOCKET;
#ifdef _WIN32
        WSACleanup();
#endif
    }
}

TelemetryState MavlinkBridge::getTelemetryState() {
    // Locks local scope so variables cannot be written to by rxThreadLoop 
    // at the same time they are read by the main loop.
    std::lock_guard<std::mutex> lock(m_stateMutex);
    return m_latestState;
}

void MavlinkBridge::sendActuatorControls(const float controls[4]) {
    // In production, pack commands using the official mavlink helper macros.
    // Example layout of sending raw outputs to PX4 actuator inputs:
    // mavlink_msg_set_actuator_control_target_pack(sysId, compId, &msg, timestamp, group, controls);
    
    std::cout << "[MAVLink TX] Actuators -> "
              << "R: " << controls[0] << " | "
              << "P: " << controls[1] << " | "
              << "Y: " << controls[2] << " | "
              << "T: " << controls[3] << std::endl;
}

void MavlinkBridge::sendHeartbeat() {
    // Pack and transmit companion heartbeat over socket to drone IP
}

void MavlinkBridge::rxThreadLoop() {
    uint8_t buffer[2048];
    struct sockaddr_in fromAddr{};
    socklen_t fromLen = sizeof(fromAddr);
    mavlink_message_t msg;
    mavlink_status_t status;

    while (m_running) {
        // Read raw data buffer from socket (non-blocking)
        int bytesReceived = recvfrom(m_socketFd, reinterpret_cast<char*>(buffer), sizeof(buffer), 0,
                                     (struct sockaddr*)&fromAddr, &fromLen);

        if (bytesReceived > 0) {
            for (int i = 0; i < bytesReceived; ++i) {
                // Parse individual bytes sequentially
                if (mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status)) {
                    handleMessage(msg);
                }
            }
        } else {
            // Keep CPU load low if no data is available
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // Connection loss tracker
        auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        if (m_isConnected && (now - m_lastHeartbeatRxTimeMs > 3000)) {
            m_isConnected = false;
            std::cerr << "[MAVLink Warning] Connection lost to flight controller." << std::endl;
        }
    }
}

void MavlinkBridge::txThreadLoop() {
    while (m_running) {
        sendHeartbeat();
        std::this_thread::sleep_for(std::chrono::seconds(1)); // Send heartbeat at 1Hz
    }
}

void MavlinkBridge::handleMessage(const mavlink_message_t& message) {
    auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    switch (message.msgid) {
        case 0: // Mock Heartbeat ID
            m_lastHeartbeatRxTimeMs = now;
            if (!m_isConnected) {
                m_isConnected = true;
                std::cout << "[MAVLink Bridge] Flight controller connected!" << std::endl;
            }
            break;

        case 31: // Mock Odometry ID
            {
                std::lock_guard<std::mutex> lock(m_stateMutex);
                m_latestState.timestampUs = now * 1000;
                // Parse and map positions and orientations here
            }
            break;
    }
}

} // namespace secs