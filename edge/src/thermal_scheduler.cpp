#include "thermal_scheduler.h" // Include the thermal_scheduler header for class declaration

#include <iostream>            // Include iostream for error and log output streams

#include <fstream>             // Include fstream to read the system temperature file

#include <chrono>              // Include chrono for thread sleeping time durations



namespace secs {               // Open the secs namespace to define class methods





ThermalScheduler::ThermalScheduler() // Constructor for ThermalScheduler

    : m_limitCelsius(80.0f)          // Initialize limit temperature to default 80.0 Celsius

    , m_running(false)               // Initialize loop execution flag to false

    , m_downscaleActive(false)       // Initialize downscale active flag to false

{                                    // Open the constructor body

}                                    // Close the constructor body





ThermalScheduler::~ThermalScheduler() // Destructor for ThermalScheduler

{                                     // Open the destructor body

    stopMonitoring();                 // Call stopMonitoring to ensure background thread joins safely

}                                     // Close the destructor body





void ThermalScheduler::startMonitoring(float limitCelsius) // Starts the background thermal monitoring thread

{                                                          // Open startMonitoring function body

    m_limitCelsius = limitCelsius;                         // Set the user-defined temperature limit in Celsius

    

    m_running = true;                                      // Set the thread running execution flag to true

    

    m_monitorThread = std::thread(&ThermalScheduler::monitorLoop, this); // Spawn monitoring thread to run monitorLoop

}                                                          // Close startMonitoring function body





void ThermalScheduler::stopMonitoring() // Stops the monitoring thread and joins it safely

{                                       // Open stopMonitoring function body

    if (m_running) {                    // Check if the monitoring thread loop is currently running

        

        m_running = false;              // Set the running flag to false to signal loop exit

        

        if (m_monitorThread.joinable()) { // Check if the monitor thread handle is joinable

            

            m_monitorThread.join();     // Join the background monitor thread with the main thread

            

        }                               // Close joinable condition check

        

    }                                   // Close running condition check

}                                       // Close stopMonitoring function body





float ThermalScheduler::readJetsonTemperature() // Reads standard Linux sysfs thermal zone temperature

{                                               // Open readJetsonTemperature function body

    float temp = 45.0f;                         // Initialize local variable with the fallback temperature 45.0C

    

    std::ifstream file("/sys/devices/virtual/thermal/thermal_zone0/temp"); // Attempt to open Linux sysfs temp file

    

    if (file.is_open()) {                       // Check if the stream successfully opened the target file

        

        int rawTemp = 0;                        // Declare integer to hold the raw millidegrees reading

        

        if (file >> rawTemp) {                  // Read the raw integer temperature value from file

            

            temp = rawTemp / 1000.0f;           // Convert the raw millidegrees value to degrees Celsius

            

        }                                       // Close raw value read check

        

        file.close();                           // Explicitly close the file input stream

        

    }                                           // Close file is_open check

    

    return temp;                                // Return the read temperature or the fallback value

}                                               // Close readJetsonTemperature function body





void ThermalScheduler::monitorLoop() // Main thread loop for background thermal monitoring

{                                    // Open monitorLoop function body

    while (m_running) {              // Loop continuously while the m_running flag is true

        

        float currentTemp = readJetsonTemperature(); // Retrieve the current system temperature

        

        if (currentTemp > m_limitCelsius && !m_downscaleActive) { // Check if temperature exceeds limit and downscale is not active

            

            m_downscaleActive = true;                            // Activate downscaling to reduce processing threads

            

            std::cerr << "[Thermal Scheduler] Target temperature reached: " // Print warning message to standard error

                      << currentTemp << "C. Reducing inference threads." << std::endl; // Print remainder of the warning message

                      

        }                                                        // Close activation condition check

        

        else if (currentTemp < (m_limitCelsius - 5.0f) && m_downscaleActive) { // Check if cooled down below limit minus 5.0C hysteresis

            

            m_downscaleActive = false;                                        // Deactivate downscaling to restore full performance

            

            std::cout << "[Thermal Scheduler] Target cooled: "                // Print recovery message to standard output

                      << currentTemp << "C. Restoring full processing." << std::endl; // Print remainder of the recovery message

                      

        }                                                                     // Close deactivation condition check

        

        std::this_thread::sleep_for(std::chrono::seconds(1)); // Sleep the thread for 1 second before next reading

        

    }                                                        // Close the while loop

}                                                            // Close monitorLoop function body



} // namespace secs            // Close the secs namespace