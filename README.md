
# Autonomous Drone Swarm with Fault Tolerance

This project implements an autonomous drone swarm simulation using **C++** and **MAVSDK**. It features multi-agent coordination, precise formation flying using Offboard control, and a dynamic **Fault Tolerance** mechanism where a spare drone automatically launches to replace a failed unit during the mission.

The simulation is designed to run on **ArduPilot SITL** (ArduCopter).

## Key Features

*   **Multi-Agent Offboard Control:** Simultaneous control of 3 drones using continuous setpoints via MAVSDK's Offboard plugin.
*   **Fault Tolerance Logic:** Automatic detection of a "failed" follower drone and immediate deployment of a spare drone to fill the formation gap.
*   **Robust Altitude Handling:** Uses Ground Altitude + Relative Offset (AMSL) calculations to prevent coordinate frame errors common in SITL.
*   **Formation Algorithms:** Mathematical calculation of target coordinates (Haversine/Offset) for precise relative positioning.

##  Prerequisites

Ensure you have the following installed on your Linux (Ubuntu) environment:

*   **C++ Compiler** (GCC supporting C++17)
*   **CMake** (v3.10+)
*   **MAVSDK** (v1.4.16 or compatible)
*   **ArduPilot SITL** (configured for ArduCopter)
*   **MAVProxy**

##  Building the Project

1.  Clone the repository:
    ```bash
    git clone https://github.com/arslanaselim/Swarm-Logic.git
    cd Swarm-Logic
    ```

2.  Create a build directory and compile:
    ```bash
    mkdir build && cd build
    cmake ..
    make
    ```

##  How to Run

### 1. Start the Simulation
Use the provided bash script to launch 3 instances of ArduCopter. This script sets up the drones at specific GPS coordinates in Canberra and opens the necessary UDP ports.

```bash
# From the project root directory
chmod +x start_swarm.sh
./start_swarm.sh
```
*Wait until the consoles show "APM: EKF3 active" or GPS lock is confirmed.*

### 2. Run the Mission
Execute the compiled C++ program:

```bash
./build/swarm_logic
```

##  Mission Scenario (Phases)

The software executes the following state machine automatically:

1.  **Initialization:** Connects to 3 drones via UDP (14540, 14541, 14542) and records ground altitude.
2.  **Phase 1 (Takeoff):** Drone 1 (Leader) and Drone 2 (Follower) takeoff to **10m AGL**.
3.  **Phase 2 (Formation):** Drone 2 positions itself **5 meters East** of the Leader.
4.  **Phase 3 (Advance):** The formation moves **40 meters North**.
5.  **Phase 4 (Failure Simulation):** Drone 2 simulates a critical failure, shuts down, and lands.
6.  **Phase 5 (Replacement):** Drone 3 (Spare), previously waiting on the ground, takes off and flies to the exact position where Drone 2 should have been.
7.  **Phase 6 (Maneuver):** The new formation (Drone 1 & Drone 3) moves **15 meters East**.
8.  **Landing:** All active drones perform a synchronized landing.

##  Technical Architecture

*   **Communication:** Uses UDP to communicate with the SITL instances.
*   **Control Loop:** Utilizing `v.offboard->set_position_global(msg)` to send position setpoints at high frequency.
*   **Coordinate Math:**
    *   Instead of simple relative movements, the project calculates new Latitude/Longitude targets based on bearing and distance to ensure realistic geographic movement.
    *   Altitude is managed using `AMSL` (Above Mean Sea Level) to ensure stability during formation changes.
