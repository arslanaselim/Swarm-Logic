#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/telemetry/telemetry.h>
#include <mavsdk/plugins/offboard/offboard.h>
#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include <cmath>
#include <vector>

using namespace mavsdk;
using std::chrono::seconds;
using std::chrono::milliseconds;
using std::this_thread::sleep_for;

// --- SETTINGS ---
const float FLIGHT_ALTITUDE = 10.0f;    // 10 meters altitude above ground
const float FORWARD_STEP = 40.0f;       // Forward movement (40 meters) - Increased
const float SIDE_STEP = 15.0f;          // Sideways movement (15 meters) - Increased
const float FORMATION_GAP = 5.0f;       // Formation gap (5 meters)

// Position Struct
struct Position {
    double lat;
    double lon;
    float alt_amsl; // Absolute altitude above mean sea level
};

// Drone Struct
struct Vehicle {
    std::shared_ptr<System> system;
    std::shared_ptr<Action> action;
    std::shared_ptr<Telemetry> telemetry;
    std::shared_ptr<Offboard> offboard;
    int id;
    float ground_alt_amsl = 0.0f; // Ground altitude at takeoff
    std::atomic<bool> active{true};
};

// --- HELPER FUNCTIONS ---

// Calculate new coordinate (Offset)
Position calculate_target(double start_lat, double start_lon, float start_alt, float distance_m, float bearing_deg) {
    const double R = 6371000.0; // Earth Radius
    double brng = bearing_deg * M_PI / 180.0;
    double lat1 = start_lat * M_PI / 180.0;
    double lon1 = start_lon * M_PI / 180.0;

    double lat2 = asin(sin(lat1) * cos(distance_m / R) + cos(lat1) * sin(distance_m / R) * cos(brng));
    double lon2 = lon1 + atan2(sin(brng) * sin(distance_m / R) * cos(lat1), cos(distance_m / R) - sin(lat1) * sin(lat2));

    Position p;
    p.lat = lat2 * 180.0 / M_PI;
    p.lon = lon2 * 180.0 / M_PI;
    p.alt_amsl = start_alt;
    return p;
}

// Drone Setup (Wait for GPS and record Ground Altitude)
bool setup_vehicle(Vehicle& v) {
    std::cout << "[Drone " << v.id << "] Waiting for GPS...\n";

    // Wait until GPS and Home position are available
    while (!v.telemetry->health().is_global_position_ok || !v.telemetry->health().is_home_position_ok) {
        sleep_for(milliseconds(500));
    }

    // CRITICAL: Recording ground altitude (AMSL).
    v.ground_alt_amsl = v.telemetry->position().absolute_altitude_m;

    std::cout << "[Drone " << v.id << "] Ready. Ground (AMSL): " << v.ground_alt_amsl << "m\n";
    return true;
}

// Send Offboard Command (Go to Location)
void send_offboard_position(Vehicle& v, double lat, double lon, float alt_amsl) {
    if (!v.active) return;

    Offboard::PositionGlobalYaw msg{};
    msg.lat_deg = lat;
    msg.lon_deg = lon;
    msg.alt_m = alt_amsl; // Absolute altitude
    msg.yaw_deg = 0.0f;   // Face North
    msg.altitude_type = Offboard::PositionGlobalYaw::AltitudeType::Amsl;

    v.offboard->set_position_global(msg);
}

// Takeoff and Switch to Offboard Mode
bool takeoff_and_hover(Vehicle& v) {
    if (!v.active) return false;

    // 1. Arm
    std::cout << "[Drone " << v.id << "] Arming...\n";
    v.action->arm();
    sleep_for(seconds(1));

    // 2. Standard Takeoff (Action)
    // This is best for safely lifting the drone off the ground.
    std::cout << "[Drone " << v.id << "] Taking off...\n";
    v.action->takeoff();

    // 3. Wait for Ascent
    while (v.telemetry->position().relative_altitude_m < 2.0f) {
        sleep_for(milliseconds(200));
    }

    // 4. Start Offboard
    // Sending a target (Setpoint) first so it doesn't get confused when switching to Offboard mode.
    // Target: 10m above current location (AMSL)
    double cur_lat = v.telemetry->position().latitude_deg;
    double cur_lon = v.telemetry->position().longitude_deg;
    float target_alt = v.ground_alt_amsl + FLIGHT_ALTITUDE;

    send_offboard_position(v, cur_lat, cur_lon, target_alt);

    Offboard::Result res = v.offboard->start();
    if (res != Offboard::Result::Success) {
        std::cerr << "[Drone " << v.id << "] Offboard Failed to Start: " << res << "\n";
        // Sometimes it can't switch immediately, try again
        sleep_for(seconds(1));
        v.offboard->start();
    } else {
        std::cout << "[Drone " << v.id << "] Offboard Active. Holding at 10m.\n";
    }

    // Wait for altitude to stabilize
    sleep_for(seconds(4));
    return true;
}

int main() {
    Mavsdk mavsdk;

    // Connecting to ports from Bash Script (UDP)
    std::cout << "Connecting to Swarm (UDP)...\n";
    mavsdk.add_any_connection("udp://:14540"); // Drone 1
    mavsdk.add_any_connection("udp://:14541"); // Drone 2
    mavsdk.add_any_connection("udp://:14542"); // Drone 3

    // Find and sort drones
    std::cout << "Waiting for drones...\n";
    std::vector<Vehicle> vehicles(3);
    int found_count = 0;

    while (found_count < 3) {
        auto systems = mavsdk.systems();
        for (auto& sys : systems) {
            int sys_id = sys->get_system_id();
            if (sys_id >= 1 && sys_id <= 3 && vehicles[sys_id-1].system == nullptr) {
                int idx = sys_id - 1;
                vehicles[idx].system = sys;
                vehicles[idx].action = std::make_shared<Action>(sys);
                vehicles[idx].telemetry = std::make_shared<Telemetry>(sys);
                vehicles[idx].offboard = std::make_shared<Offboard>(sys);
                vehicles[idx].id = sys_id;

                setup_vehicle(vehicles[idx]);
                found_count++;
            }
        }
        sleep_for(seconds(1));
    }

    std::cout << "\n=== MISSION START ===\n";
    sleep_for(seconds(2));

    // --- PHASE 1: Leader and Follower Takeoff ---
    std::thread t1(takeoff_and_hover, std::ref(vehicles[0]));
    std::thread t2(takeoff_and_hover, std::ref(vehicles[1]));
    t1.join();
    t2.join();

    // --- PHASE 2: Formation (Drone 2, 5m East of Drone 1) ---
    std::cout << "\n>>> PHASE 2: Side-by-Side Formation (5m) <<<\n";

    // Get Drone 1 position
    Telemetry::Position p1 = vehicles[0].telemetry->position();
    float target_h = vehicles[0].ground_alt_amsl + FLIGHT_ALTITUDE;

    // Drone 2 Target: 5m East of Drone 1 (90 degrees)
    Position p2_t = calculate_target(p1.latitude_deg, p1.longitude_deg, target_h, FORMATION_GAP, 90.0f);

    send_offboard_position(vehicles[1], p2_t.lat, p2_t.lon, p2_t.alt_amsl);
    sleep_for(seconds(6));

    // --- PHASE 3: Forward Movement (Drone 1 and 2) ---
    std::cout << "\n>>> PHASE 3: Forward Movement (" << FORWARD_STEP << "m North) <<<\n";

    // Drone 1 Forward (0 degrees)
    Position p1_fwd = calculate_target(p1.latitude_deg, p1.longitude_deg, target_h, FORWARD_STEP, 0.0f);
    send_offboard_position(vehicles[0], p1_fwd.lat, p1_fwd.lon, p1_fwd.alt_amsl);

    // Move Drone 2 forward by the same amount (or 5m right of Leader's target)
    Position p2_fwd = calculate_target(p1_fwd.lat, p1_fwd.lon, target_h, FORMATION_GAP, 90.0f);

    // Let Drone 2 follow with slight delay (for realism)
    sleep_for(milliseconds(500));
    send_offboard_position(vehicles[1], p2_fwd.lat, p2_fwd.lon, p2_fwd.alt_amsl);

    sleep_for(seconds(12)); // Wait for long movement

    // --- PHASE 4: Drone 2 Failure ---
    std::cout << "\n>>> PHASE 4: Drone 2 Failing/Shutting Down... <<<\n";

    vehicles[1].active = false;
    vehicles[1].offboard->stop();
    vehicles[1].action->land();

    sleep_for(seconds(5));

    // --- PHASE 5: Drone 3 Engages ---
    std::cout << "\n>>> PHASE 5: Drone 3 Taking Off to Fill Gap <<<\n";

    // Drone 3 Takeoff
    takeoff_and_hover(vehicles[2]);

    // Drone 3 Target: 5m side of Drone 1 (p1_fwd)
    // Drone 1 should be at "p1_fwd". Let's get current position:
    Telemetry::Position p1_curr = vehicles[0].telemetry->position();
    Position p3_t = calculate_target(p1_curr.latitude_deg, p1_curr.longitude_deg, target_h, FORMATION_GAP, 90.0f);

    std::cout << "Drone 3 Entering Formation...\n";
    send_offboard_position(vehicles[2], p3_t.lat, p3_t.lon, p3_t.alt_amsl);
    sleep_for(seconds(10));

    // --- PHASE 6: Leader Moves Right ---
    std::cout << "\n>>> PHASE 6: Leader Moving Right (" << SIDE_STEP << "m East) <<<\n";

    // Drone 1 Right (90 degrees)
    Position p1_right = calculate_target(p1_curr.latitude_deg, p1_curr.longitude_deg, target_h, SIDE_STEP, 90.0f);
    send_offboard_position(vehicles[0], p1_right.lat, p1_right.lon, p1_right.alt_amsl);

    sleep_for(milliseconds(500));

    // Drone 3 Follow (5m side of new leader)
    Position p3_right = calculate_target(p1_right.lat, p1_right.lon, target_h, FORMATION_GAP, 90.0f);
    send_offboard_position(vehicles[2], p3_right.lat, p3_right.lon, p3_right.alt_amsl);

    sleep_for(seconds(8));

    // --- FINISH ---
    std::cout << "\n=== MISSION COMPLETE. LANDING ===\n";

    vehicles[0].offboard->stop();
    vehicles[2].offboard->stop();

    vehicles[0].action->land();
    vehicles[2].action->land();

    sleep_for(seconds(5));
    return 0;
}