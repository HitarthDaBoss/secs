#pragma once

#include <string>

namespace secs {

/**
 * @brief Interfaces with BehaviorTree.CPP to manage mission state transitions.
 * 
 * Translates variables on the Blackboard to sequential mission actions (Takeoff,
 * Search, Tracking, and RTH on sensor failures).
 */
class MissionOrchestrator {
public:

    // Constructor: clears tracking variables.
    MissionOrchestrator();


    // Destructor.
    ~MissionOrchestrator();


    /**
     * @brief Parses and registers C++ callback actions to the XML tree.
     * 
     * @param configXmlPath File system path to config/behavior_tree.xml.
     * @return true if factory compiles tree structure successfully, false otherwise.
     */
    bool initTree(const std::string& configXmlPath);


    /**
     * @brief Evaluates active nodes in the tree state machine.
     */
    void tick();


private:

    // Flag tracking if tree structure has been compiled.
    bool m_isInitialized;

};

} // namespace secs