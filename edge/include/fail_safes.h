#pragma once

#include <vector>

namespace secs {

/**
 * @brief Assesses telemetry safety margins and executes emergency flight paths.
 */
class FailSafeManager {
public:

    // Constructor.
    FailSafeManager();


    // Destructor.
    ~FailSafeManager();


    /**
     * @brief Evaluates available voltage against RTH power requirements.
     * 
     * @param currentVoltage Battery voltage (Volts).
     * @param calculatedRthCost Estimated return flight cost (0.0 to 1.0).
     * @return true if battery has sufficient safety buffer, false otherwise.
     */
    bool checkEnergyMargin(float currentVoltage, float calculatedRthCost);


    /**
     * @brief Checks camera tracking quality and environmental lighting.
     * 
     * @param vioConfidence VIO tracking confidence score (0.0 to 1.0).
     * @param ambientLux Ambient lighting rating.
     * @return true if sensors are within nominal tracking limits, false otherwise.
     */
    bool verifySensorConfidence(float vioConfidence, float ambientLux);


    /**
     * @brief Bypasses normal controls and executes local landing logic.
     */
    void executeOpticalFlowLanding();

};

} // namespace secs