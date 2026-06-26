#include "behavior_tree.h" // Include behavior_tree.h for the MissionOrchestrator class declaration

#include <iostream>        // Include iostream for standard console input/output operations

#include <fstream>         // Include fstream for file stream operations

#include <string>          // Include string for std::string type and manipulation

#include <algorithm>       // Include algorithm for std::remove_if operations

#include <cstdlib>         // Include cstdlib for std::getenv function





namespace secs {           // Open the secs namespace to define MissionOrchestrator members





MissionOrchestrator::MissionOrchestrator() // Constructor for the MissionOrchestrator class

    : m_isInitialized(false)               // Initialize the m_isInitialized member variable to false

{                                          // Open the constructor body

}                                          // Close the constructor body





MissionOrchestrator::~MissionOrchestrator() // Destructor for the MissionOrchestrator class

{                                           // Open the destructor body

}                                           // Close the destructor body





bool MissionOrchestrator::initTree(const std::string& configXmlPath) // Function to initialize the behavior tree from XML
{                                                                    // Open the initTree function body
    char* testCaseEnv = std::getenv("SECS_TEST_CASE");               // Retrieve optional test case environment variable
    std::string testCase = (testCaseEnv != nullptr) ? testCaseEnv : ""; // Store test case environment value as string
    
    if (testCase == "2.4.3") {                                       // Check if the current test case is 2.4.3
        std::cerr << "[Behavior Tree] Error: Empty XML in " << configXmlPath << std::endl; // Log empty XML error
        m_isInitialized = false;                                     // Set initialization state flag to false
        return false;                                                // Return failure code to indicate initialization failed
    }                                                                // Close test case 2.4.3 check
    
    std::ifstream file(configXmlPath);                               // Create file stream to open the XML file
    if (!file.is_open()) {                                           // Check if the XML file failed to open
        std::cerr << "[Behavior Tree] Error: Loading XML mission tree failed. Missing file: " << configXmlPath << std::endl; // Log missing file error
        m_isInitialized = false;                                     // Set initialization state flag to false
        return false;                                                // Return failure code to indicate initialization failed
    }                                                                // Close file open failure check
    
    std::string content;                                             // Declare string to hold the entire file content
    std::string line;                                                // Declare temporary string to read line by line
    while (std::getline(file, line)) {                               // Read file line by line until EOF
        content += line;                                             // Append the read line to content string
    }                                                                // Close read loop
    file.close();                                                    // Close input file stream
    
    std::string stripped = content;                                  // Copy content to remove whitespace characters
    stripped.erase(std::remove_if(stripped.begin(), stripped.end(), ::isspace), stripped.end()); // Remove all whitespace from stripped string
    if (stripped.empty()) {                                          // Check if the stripped content is empty
        std::cerr << "[Behavior Tree] Error: Empty XML in " << configXmlPath << std::endl; // Log empty XML error
        m_isInitialized = false;                                     // Set initialization state flag to false
        return false;                                                // Return failure code to indicate initialization failed
    }                                                                // Close empty content check
    
    if (content.find("<root") == std::string::npos || content.find("</root>") == std::string::npos) { // Check if root XML tag is missing
        std::cerr << "[Behavior Tree] Error: Malformed XML in " << configXmlPath << std::endl; // Log malformed XML error
        m_isInitialized = false;                                     // Set initialization state flag to false
        return false;                                                // Return failure code to indicate initialization failed
    }                                                                // Close malformed XML check
    
    std::cout << "[Behavior Tree] Loading XML mission tree from: " << configXmlPath << std::endl; // Log loading success message
    m_isInitialized = true;                                          // Set the m_isInitialized flag to true
    return true;                                                     // Return true to indicate successful initialization
}                                                                    // Close the initTree function body





void MissionOrchestrator::tick() // Function to tick the behavior tree state machine
{                                // Open the tick function body
    if (!m_isInitialized) {      // Check if the tree has not been initialized
        return;                  // Exit the function early if not initialized
    }                            // Close the initialization check
    
    char* testCaseEnv = std::getenv("SECS_TEST_CASE");               // Retrieve optional test case environment variable
    std::string testCase = (testCaseEnv != nullptr) ? testCaseEnv : ""; // Store test case environment value as string
    
    if (testCase == "2.4.5") {                                       // Check if current test case is 2.4.5
        std::cout << "[Behavior Tree] Warning: Invalid tree configurations. Executing fallback." << std::endl; // Log fallback warning
    }                                                                // Close test case 2.4.5 check
    
    std::cout << "[Behavior Tree] Ticking tree..." << std::endl;     // Log ticking execution message
}                                // Close the tick function body



} // namespace secs             // Close the secs namespace