#pragma once

#include <atomic>
#include <thread>

namespace secs {

/**
 * @brief Thread-safe thermal observer for NVIDIA Jetson compute module.
 * 
 * Monitors thermal zones and triggers thread limits to prioritize flight execution.
 */
class ThermalScheduler {
public:

    // Constructor: clears default limits and status flags.
    ThermalScheduler();


    // Destructor: ensures background monitoring thread is joined.
    ~ThermalScheduler();


    /**
     * @brief Spawns background thread to monitor temperatures.
     * @param limitCelsius Temperature threshold in Celsius to trigger downscale.
     */
    void startMonitoring(float limitCelsius);


    /**
     * @brief Signals thread to stop and joins it.
     */
    void stopMonitoring();


    /**
     * @brief Query current scheduler state.
     * @return true if target temperature exceeded and downscaling is active.
     */
    bool shouldDownscale() const { return m_downscaleActive; }


private:

    // Main background thread monitoring loop.
    void monitorLoop();


    // Reads local Linux system file representing zone temperatures.
    float readJetsonTemperature();


    // Max temperature threshold.
    float m_limitCelsius;


    // Loop control execution flag.
    std::atomic<bool> m_running;


    // Indicates if thread downscaling is currently active.
    std::atomic<bool> m_downscaleActive;


    // Handle to background thread.
    std::thread m_monitorThread;

};

} // namespace secs