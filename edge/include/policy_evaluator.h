#pragma once

#include <string>
#include <vector>

namespace secs {

/**
 * @brief Manages loading and local GPU execution of the neural flight policy.
 * 
 * Takes observation vectors (drone states) and evaluates them via TensorRT.
 */
class PolicyEvaluator {
public:

    // Constructor: clears default paths and sets load flag to false.
    PolicyEvaluator();


    // Destructor: ensures GPU buffers are deallocated.
    ~PolicyEvaluator();


    /**
     * @brief Loads and compiles the ONNX policy file.
     * 
     * @param modelPath Full file path to the policy file.
     * @return true if loaded and engine generated successfully, false otherwise.
     */
    bool loadPolicy(const std::string& modelPath);


    /**
     * @brief Computes 4 motor commands from input telemetry observations.
     * 
     * @param observations Input vector containing local coordinates and speeds.
     * @param motorOutputs Array to hold computed outputs.
     */
    void evaluate(const std::vector<float>& observations, float motorOutputs[4]);


private:

    // String storing model file path.
    std::string m_modelPath;


    // Flag tracking if model has been successfully compiled and initialized.
    bool m_isLoaded;

};

} // namespace secs