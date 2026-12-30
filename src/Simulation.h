#pragma once

#include "CrgRoadModel.h"

#include <array>
#include <deque>
#include <string>
#include <vector>

enum class SimObjectType {
    Car = 0,
    Bike = 1,
    Ball = 2
};

enum class DriveMode {
    AutoCruise = 0,   // Follow road centerline/lane automatically
    StraightLine = 1, // Maintain initial world heading (VI-Motorcycle Straight Line Analysis style)
    Manual = 2        // WASD / Arrow keys
};

struct TelemetrySample {
    double time = 0.0;
    double frontGroundZ = 0.0;
    double rearGroundZ = 0.0;
    double chassisZ = 0.0;
    double pitchDeg = 0.0;
    double rollDeg = 0.0;
    double speed = 0.0;
    double u = 0.0;
    double v = 0.0;
};

struct ManualControlInput {
    bool forward = false;
    bool backward = false;
    bool left = false;
    bool right = false;
    bool brake = false;
};

struct SimObject {
    int id = 0;
    std::string name;
    SimObjectType type = SimObjectType::Car;

    // Color tint (RGB)
    float colorR = 0.90f;
    float colorG = 0.25f;
    float colorB = 0.20f;

    // Scale factor
    double scale = 1.0;

    // World pose (meters, radians)
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;       // Sprung chassis reference Z
    double yaw = 0.0;     // Heading angle (0 = +X, pi/2 = +Y, pi = -X)
    double pitch = 0.0;   // Positive = nose UP
    double roll = 0.0;    // Positive = left UP / leaning right

    // Kinematics & suspension dynamics
    double speed = 0.0;       // Forward speed (m/s)
    double vx = 0.0;          // World velocity X (used by Ball)
    double vy = 0.0;          // World velocity Y (used by Ball)
    double steerAngle = 0.0;  // Front wheel steering angle (rad)
    double wheelSpin = 0.0;   // Wheel rotation angle (rad)
    double yawRate = 0.0;

    double heaveVel = 0.0;
    double pitchVel = 0.0;
    double rollVel = 0.0;

    // Ball rolling orientation (axis-angle incremental visual)
    double ballRotMat[9] = {1,0,0, 0,1,0, 0,0,1};

    // CRG coordinates & domain diagnostics
    double u = 0.0;
    double v = 0.0;
    double roadPhi = 0.0;
    double roadCurv = 0.0;
    bool inCoreU = true;
    bool inCoreV = true;
    double headingDeltaDeg = 0.0;

    // Control settings
    DriveMode driveMode = DriveMode::AutoCruise;
    double targetSpeed = 6.0; // m/s
    double targetLaneV = 0.0; // meters

    // Initial spawn pose for reset
    bool spawnedByWorldPose = false;
    double spawnU = 0.0;
    double spawnV = 0.0;
    double spawnX = 0.0;
    double spawnY = 0.0;
    double spawnYaw = 0.0;

    // OpenCRG C-API contact points (one for center + up to 4 for wheels)
    int cpCenter = -1;
    std::array<int, 4> cpWheel = {-1, -1, -1, -1};

    // Wheel contact telemetry (Car uses 4: FL, FR, RL, RR; Bike uses 2: Front, Rear)
    int wheelCount = 4;
    std::array<double, 4> wheelWorldX = {0, 0, 0, 0};
    std::array<double, 4> wheelWorldY = {0, 0, 0, 0};
    std::array<double, 4> wheelGroundZ = {0, 0, 0, 0};
    std::array<double, 4> wheelCompression = {0, 0, 0, 0};
    std::array<bool, 4> wheelValid = {false, false, false, false};

    double roadGroundZ = 0.0;
    std::deque<TelemetrySample> telemetry;
};

class Simulation {
public:
    Simulation();
    ~Simulation();

    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;

    void setRoadModel(const CrgRoadModel* road);
    void releaseAllContactPoints();

    int spawnObject(SimObjectType type, double u, double v, DriveMode driveMode = DriveMode::AutoCruise);
    int spawnObjectAtWorldPose(SimObjectType type, double worldX, double worldY, double yawRad,
                               DriveMode driveMode = DriveMode::StraightLine);
    bool removeObject(int id);
    void clearObjects();

    SimObject* findObject(int id);
    const SimObject* findObject(int id) const;
    const std::vector<SimObject>& objects() const { return m_objects; }

    int activeObjectId() const { return m_activeId; }
    void setActiveObjectId(int id);
    SimObject* activeObject();
    const SimObject* activeObject() const;

    void resetObject(int id);
    void resetAllObjects();

    void step(double frameDt, const ManualControlInput& input);

    bool isPaused() const { return m_paused; }
    void setPaused(bool paused) { m_paused = paused; }
    double timeScale() const { return m_timeScale; }
    void setTimeScale(double s) { m_timeScale = s; }
    bool loopAtEnd() const { return m_loopAtEnd; }
    void setLoopAtEnd(bool loop) { m_loopAtEnd = loop; }
    double simTime() const { return m_simTime; }

private:
    void placeObjectOnRoad(SimObject& obj, double u, double v);
    void placeObjectAtWorldPose(SimObject& obj, double worldX, double worldY, double yawRad);
    void finalizeObjectPlacement(SimObject& obj);
    void updateDomainDiagnostics(SimObject& obj);
    void stepSingleObject(SimObject& obj, double dt, const ManualControlInput* input);
    void stepVehicle(SimObject& obj, double dt, const ManualControlInput* input);
    void stepBall(SimObject& obj, double dt, const ManualControlInput* input);
    void recordTelemetry(SimObject& obj);

    const CrgRoadModel* m_road = nullptr;
    std::vector<SimObject> m_objects;
    int m_nextId = 1;
    int m_activeId = -1;

    bool m_paused = false;
    double m_timeScale = 1.0;
    bool m_loopAtEnd = true;
    double m_simTime = 0.0;
    double m_telemetryAccum = 0.0;
};
