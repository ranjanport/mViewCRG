#include "Simulation.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

double wrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

void setIdentityMat3(double m[9]) {
    m[0] = 1; m[1] = 0; m[2] = 0;
    m[3] = 0; m[4] = 1; m[5] = 0;
    m[6] = 0; m[7] = 0; m[8] = 1;
}

void rotateMat3AxisAngle(double m[9], double ax, double ay, double az, double angle) {
    double len = std::sqrt(ax * ax + ay * ay + az * az);
    if (len < 1e-12 || std::abs(angle) < 1e-12) return;
    ax /= len; ay /= len; az /= len;
    double c = std::cos(angle);
    double s = std::sin(angle);
    double t = 1.0 - c;

    double r[9] = {
        t*ax*ax + c,      t*ax*ay - s*az,  t*ax*az + s*ay,
        t*ax*ay + s*az,   t*ay*ay + c,     t*ay*az - s*ax,
        t*ax*az - s*ay,   t*ay*az + s*ax,  t*az*az + c
    };

    double out[9];
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            out[row * 3 + col] =
                r[row * 3 + 0] * m[0 * 3 + col] +
                r[row * 3 + 1] * m[1 * 3 + col] +
                r[row * 3 + 2] * m[2 * 3 + col];
        }
    }
    for (int i = 0; i < 9; ++i) m[i] = out[i];
}

struct PaletteColor {
    float r, g, b;
};

const PaletteColor kObjectPalette[] = {
    {0.92f, 0.24f, 0.20f}, // Crimson red
    {0.18f, 0.62f, 0.95f}, // Azure blue
    {0.96f, 0.65f, 0.14f}, // Amber orange
    {0.22f, 0.80f, 0.45f}, // Emerald green
    {0.78f, 0.36f, 0.92f}, // Violet
    {0.95f, 0.90f, 0.25f}, // Racing yellow
};
} // namespace

Simulation::Simulation() = default;

Simulation::~Simulation() {
    clearObjects();
}

void Simulation::setRoadModel(const CrgRoadModel* road) {
    clearObjects();
    m_road = road;
    m_simTime = 0.0;
    m_telemetryAccum = 0.0;
}

void Simulation::releaseAllContactPoints() {
    if (!m_road) return;
    for (auto& obj : m_objects) {
        m_road->deleteSimContactPoint(obj.cpCenter);
        obj.cpCenter = -1;
        for (int i = 0; i < 4; ++i) {
            m_road->deleteSimContactPoint(obj.cpWheel[i]);
            obj.cpWheel[i] = -1;
        }
    }
}

int Simulation::spawnObject(SimObjectType type, double u, double v, DriveMode driveMode) {
    if (!m_road || !m_road->isLoaded()) return -1;

    SimObject obj;
    obj.id = m_nextId++;
    obj.type = type;
    obj.driveMode = driveMode;

    const auto& info = m_road->info();
    u = std::clamp(u, info.uMin, info.uMax);
    v = std::clamp(v, info.vMin, info.vMax);
    obj.spawnedByWorldPose = false;
    obj.spawnU = u;
    obj.spawnV = v;
    obj.targetLaneV = v;

    const PaletteColor& pal = kObjectPalette[(obj.id - 1) % (sizeof(kObjectPalette) / sizeof(kObjectPalette[0]))];
    obj.colorR = pal.r;
    obj.colorG = pal.g;
    obj.colorB = pal.b;

    if (type == SimObjectType::Car) {
        obj.name = "Small Car #" + std::to_string(obj.id);
        obj.wheelCount = 4;
        obj.targetSpeed = 6.0;
    } else if (type == SimObjectType::Bike) {
        obj.name = "Bike #" + std::to_string(obj.id);
        obj.wheelCount = 2;
        obj.targetSpeed = 7.0;
    } else {
        obj.name = "Probe Ball #" + std::to_string(obj.id);
        obj.wheelCount = 1;
        obj.targetSpeed = 5.0;
    }

    obj.cpCenter = m_road->createSimContactPoint();
    for (int i = 0; i < obj.wheelCount; ++i) {
        obj.cpWheel[i] = m_road->createSimContactPoint();
    }

    placeObjectOnRoad(obj, u, v);
    obj.spawnX = obj.x;
    obj.spawnY = obj.y;
    obj.spawnYaw = obj.yaw;
    recordTelemetry(obj);

    m_objects.push_back(std::move(obj));
    m_activeId = m_objects.back().id;
    return m_activeId;
}

int Simulation::spawnObjectAtWorldPose(SimObjectType type, double worldX, double worldY, double yawRad,
                                         DriveMode driveMode) {
    if (!m_road || !m_road->isLoaded()) return -1;

    SimObject obj;
    obj.id = m_nextId++;
    obj.type = type;
    obj.driveMode = driveMode;

    const auto& info = m_road->info();
    obj.spawnedByWorldPose = true;
    obj.spawnX = worldX;
    obj.spawnY = worldY;
    obj.spawnYaw = wrapAngle(yawRad);
    obj.targetLaneV = std::clamp(0.0, info.vMin, info.vMax);

    const PaletteColor& pal = kObjectPalette[(obj.id - 1) % (sizeof(kObjectPalette) / sizeof(kObjectPalette[0]))];
    obj.colorR = pal.r;
    obj.colorG = pal.g;
    obj.colorB = pal.b;

    if (type == SimObjectType::Car) {
        obj.name = "Small Car #" + std::to_string(obj.id) + " (World)";
        obj.wheelCount = 4;
        obj.targetSpeed = 6.0;
    } else if (type == SimObjectType::Bike) {
        obj.name = "Bike #" + std::to_string(obj.id) + " (World)";
        obj.wheelCount = 2;
        obj.targetSpeed = 7.0;
    } else {
        obj.name = "Probe Ball #" + std::to_string(obj.id) + " (World)";
        obj.wheelCount = 1;
        obj.targetSpeed = 5.0;
    }

    obj.cpCenter = m_road->createSimContactPoint();
    for (int i = 0; i < obj.wheelCount; ++i) {
        obj.cpWheel[i] = m_road->createSimContactPoint();
    }

    placeObjectAtWorldPose(obj, worldX, worldY, yawRad);
    obj.spawnU = obj.u;
    obj.spawnV = obj.v;
    recordTelemetry(obj);

    m_objects.push_back(std::move(obj));
    m_activeId = m_objects.back().id;
    return m_activeId;
}

bool Simulation::removeObject(int id) {
    for (size_t i = 0; i < m_objects.size(); ++i) {
        if (m_objects[i].id == id) {
            if (m_road) {
                m_road->deleteSimContactPoint(m_objects[i].cpCenter);
                for (int w = 0; w < 4; ++w) {
                    m_road->deleteSimContactPoint(m_objects[i].cpWheel[w]);
                }
            }
            m_objects.erase(m_objects.begin() + static_cast<ptrdiff_t>(i));
            if (m_activeId == id) {
                m_activeId = m_objects.empty() ? -1 : m_objects.front().id;
            }
            return true;
        }
    }
    return false;
}

void Simulation::clearObjects() {
    if (m_road) {
        for (auto& obj : m_objects) {
            m_road->deleteSimContactPoint(obj.cpCenter);
            for (int w = 0; w < 4; ++w) {
                m_road->deleteSimContactPoint(obj.cpWheel[w]);
            }
        }
    }
    m_objects.clear();
    m_activeId = -1;
}

SimObject* Simulation::findObject(int id) {
    for (auto& obj : m_objects) {
        if (obj.id == id) return &obj;
    }
    return nullptr;
}

const SimObject* Simulation::findObject(int id) const {
    for (const auto& obj : m_objects) {
        if (obj.id == id) return &obj;
    }
    return nullptr;
}

void Simulation::setActiveObjectId(int id) {
    if (findObject(id)) {
        m_activeId = id;
    }
}

SimObject* Simulation::activeObject() {
    return findObject(m_activeId);
}

const SimObject* Simulation::activeObject() const {
    return findObject(m_activeId);
}

void Simulation::placeObjectOnRoad(SimObject& obj, double u, double v) {
    if (!m_road || !m_road->isLoaded()) return;

    const auto& info = m_road->info();
    u = std::clamp(u, info.uMin, info.uMax);
    v = std::clamp(v, info.vMin, info.vMax);

    double x = 0.0, y = 0.0, z = 0.0, phi = 0.0, curv = 0.0;
    m_road->evalUV2XY(obj.cpCenter, u, v, x, y);
    m_road->evalUV2Z(obj.cpCenter, u, v, z);
    m_road->evalUV2PK(obj.cpCenter, u, v, phi, curv);

    obj.u = u;
    obj.v = v;
    obj.x = x;
    obj.y = y;
    obj.yaw = wrapAngle(phi);
    obj.roadPhi = phi;
    obj.roadCurv = curv;
    obj.roadGroundZ = std::isfinite(z) ? z : 0.0;

    obj.speed = (obj.driveMode == DriveMode::Manual) ? 0.0 : std::min(obj.targetSpeed, 2.0);
    finalizeObjectPlacement(obj);
}

void Simulation::placeObjectAtWorldPose(SimObject& obj, double worldX, double worldY, double yawRad) {
    if (!m_road || !m_road->isLoaded()) return;

    obj.x = worldX;
    obj.y = worldY;
    obj.yaw = wrapAngle(yawRad);

    double u = 0.0, v = 0.0;
    if (m_road->evalXY2UV(obj.cpCenter, worldX, worldY, u, v)) {
        obj.u = u;
        obj.v = v;
    }
    double phi = 0.0, curv = 0.0;
    if (m_road->evalUV2PK(obj.cpCenter, obj.u, obj.v, phi, curv) ||
        m_road->evalXY2PK(obj.cpCenter, worldX, worldY, phi, curv)) {
        obj.roadPhi = phi;
        obj.roadCurv = curv;
    }
    double z = 0.0;
    if (m_road->evalXY2Z(obj.cpCenter, worldX, worldY, z) && std::isfinite(z)) {
        obj.roadGroundZ = z;
    } else {
        obj.roadGroundZ = m_road->info().startZ;
    }

    obj.speed = (obj.driveMode == DriveMode::Manual) ? 0.0 : std::min(obj.targetSpeed, 2.0);
    finalizeObjectPlacement(obj);
}

void Simulation::finalizeObjectPlacement(SimObject& obj) {
    const auto& info = m_road->info();

    obj.vx = obj.speed * std::cos(obj.yaw);
    obj.vy = obj.speed * std::sin(obj.yaw);
    obj.steerAngle = 0.0;
    obj.yawRate = 0.0;
    obj.heaveVel = 0.0;
    obj.pitchVel = 0.0;
    obj.rollVel = 0.0;
    setIdentityMat3(obj.ballRotMat);

    double restHeight = 0.28 * obj.scale;
    if (obj.type == SimObjectType::Bike) restHeight = 0.34 * obj.scale;
    else if (obj.type == SimObjectType::Ball) restHeight = 0.30 * obj.scale;

    obj.z = obj.roadGroundZ + restHeight;
    obj.pitch = 0.0;
    obj.roll = 0.0;

    // Initialize wheel ground contacts immediately
    const bool isBike = (obj.type == SimObjectType::Bike);
    double halfL = (isBike ? 0.675 : 0.825) * obj.scale;
    double halfW = (isBike ? 0.0 : 0.525) * obj.scale;
    const double lxCar[4] = {+halfL, +halfL, -halfL, -halfL};
    const double lyCar[4] = {+halfW, -halfW, +halfW, -halfW};
    const double lxBike[2] = {+halfL, -halfL};
    const double lyBike[2] = {0.0, 0.0};

    double cYaw = std::cos(obj.yaw);
    double sYaw = std::sin(obj.yaw);
    for (int i = 0; i < obj.wheelCount; ++i) {
        if (obj.type == SimObjectType::Ball) {
            obj.wheelWorldX[i] = obj.x;
            obj.wheelWorldY[i] = obj.y;
            obj.wheelGroundZ[i] = obj.roadGroundZ;
            obj.wheelValid[i] =
                (info.uIsClosed || (obj.u >= info.uMin - 1e-3 && obj.u <= info.uMax + 1e-3)) &&
                (obj.v >= info.vMin - 1e-3 && obj.v <= info.vMax + 1e-3);
            obj.wheelCompression[i] = 0.0;
        } else {
            double lx = isBike ? lxBike[i] : lxCar[i];
            double ly = isBike ? lyBike[i] : lyCar[i];
            double wx = obj.x + cYaw * lx - sYaw * ly;
            double wy = obj.y + sYaw * lx + cYaw * ly;
            double wz = obj.roadGroundZ;
            double wu = 0.0, wv = 0.0;
            bool uvOk = m_road->evalXY2UV(obj.cpWheel[i], wx, wy, wu, wv);
            bool inCore = uvOk &&
                          (info.uIsClosed || (wu >= info.uMin - 1e-3 && wu <= info.uMax + 1e-3)) &&
                          (wv >= info.vMin - 1e-3 && wv <= info.vMax + 1e-3);
            bool ok = m_road->evalXY2Z(obj.cpWheel[i], wx, wy, wz);
            obj.wheelWorldX[i] = wx;
            obj.wheelWorldY[i] = wy;
            obj.wheelGroundZ[i] = ok ? wz : obj.roadGroundZ;
            obj.wheelValid[i] = ok && inCore;
            obj.wheelCompression[i] = 0.0;
        }
    }

    if (obj.type == SimObjectType::Car) {
        double zF = 0.5 * (obj.wheelGroundZ[0] + obj.wheelGroundZ[1]);
        double zR = 0.5 * (obj.wheelGroundZ[2] + obj.wheelGroundZ[3]);
        double zL = 0.5 * (obj.wheelGroundZ[0] + obj.wheelGroundZ[2]);
        double zRgt = 0.5 * (obj.wheelGroundZ[1] + obj.wheelGroundZ[3]);
        obj.pitch = std::atan2(zF - zR, 2.0 * halfL);
        obj.roll = std::atan2(zL - zRgt, 2.0 * halfW);
        obj.z = 0.25 * (obj.wheelGroundZ[0] + obj.wheelGroundZ[1] + obj.wheelGroundZ[2] + obj.wheelGroundZ[3]) + restHeight;
    } else if (obj.type == SimObjectType::Bike) {
        obj.pitch = std::atan2(obj.wheelGroundZ[0] - obj.wheelGroundZ[1], 2.0 * halfL);
        obj.z = 0.5 * (obj.wheelGroundZ[0] + obj.wheelGroundZ[1]) + restHeight;
    }

    updateDomainDiagnostics(obj);
}

void Simulation::updateDomainDiagnostics(SimObject& obj) {
    if (!m_road || !m_road->isLoaded()) return;
    const auto& info = m_road->info();
    obj.inCoreU = info.uIsClosed || (obj.u >= info.uMin - 1e-3 && obj.u <= info.uMax + 1e-3);
    obj.inCoreV = (obj.v >= info.vMin - 1e-3 && obj.v <= info.vMax + 1e-3);
    obj.headingDeltaDeg = wrapAngle(obj.yaw - obj.roadPhi) * (180.0 / kPi);
}

void Simulation::resetObject(int id) {
    if (SimObject* obj = findObject(id)) {
        obj->telemetry.clear();
        if (obj->spawnedByWorldPose) {
            placeObjectAtWorldPose(*obj, obj->spawnX, obj->spawnY, obj->spawnYaw);
        } else {
            placeObjectOnRoad(*obj, obj->spawnU, obj->spawnV);
        }
        recordTelemetry(*obj);
    }
}

void Simulation::resetAllObjects() {
    m_simTime = 0.0;
    for (auto& obj : m_objects) {
        obj.telemetry.clear();
        if (obj.spawnedByWorldPose) {
            placeObjectAtWorldPose(obj, obj.spawnX, obj.spawnY, obj.spawnYaw);
        } else {
            placeObjectOnRoad(obj, obj.spawnU, obj.spawnV);
        }
        recordTelemetry(obj);
    }
}

void Simulation::step(double frameDt, const ManualControlInput& input) {
    if (!m_road || !m_road->isLoaded() || m_paused) return;

    double dtTotal = std::clamp(frameDt, 0.0, 0.05) * std::clamp(m_timeScale, 0.05, 4.0);
    if (dtTotal <= 0.0) return;

    const double fixedDt = 1.0 / 120.0;
    int substeps = std::max(1, static_cast<int>(std::ceil(dtTotal / fixedDt)));
    double dt = dtTotal / substeps;

    for (int s = 0; s < substeps; ++s) {
        m_simTime += dt;
        m_telemetryAccum += dt;
        bool sampleTel = (m_telemetryAccum >= (1.0 / 60.0));
        if (sampleTel) {
            m_telemetryAccum = 0.0;
        }

        for (auto& obj : m_objects) {
            const ManualControlInput* ctrl = (obj.id == m_activeId) ? &input : nullptr;
            stepSingleObject(obj, dt, ctrl);
            if (sampleTel) {
                recordTelemetry(obj);
            }
        }
    }
}

void Simulation::stepSingleObject(SimObject& obj, double dt, const ManualControlInput* input) {
    if (obj.type == SimObjectType::Ball) {
        stepBall(obj, dt, input);
    } else {
        stepVehicle(obj, dt, input);
    }
}

void Simulation::stepVehicle(SimObject& obj, double dt, const ManualControlInput* input) {
    const auto& info = m_road->info();

    const bool isBike = (obj.type == SimObjectType::Bike);
    const double halfL = (isBike ? 0.675 : 0.825) * obj.scale;
    const double halfW = (isBike ? 0.0 : 0.525) * obj.scale;
    const double wheelbase = 2.0 * halfL;
    const double wheelRadius = (isBike ? 0.28 : 0.24) * obj.scale;
    const double restHeight = (isBike ? 0.34 : 0.28) * obj.scale;
    const double maxSteer = isBike ? 0.52 : 0.58; // ~30-33 deg

    // Query current (u, v) and road heading/curvature
    double curU = obj.u, curV = obj.v;
    if (m_road->evalXY2UV(obj.cpCenter, obj.x, obj.y, curU, curV)) {
        obj.u = curU;
        obj.v = curV;
    }
    double phi = obj.roadPhi, curv = 0.0;
    if (m_road->evalUV2PK(obj.cpCenter, obj.u, obj.v, phi, curv)) {
        obj.roadPhi = phi;
        obj.roadCurv = curv;
    }

    // Track end handling (only for AutoCruise along the track)
    if (!info.uIsClosed && obj.driveMode == DriveMode::AutoCruise && obj.u >= info.uMax - 0.35) {
        if (m_loopAtEnd) {
            placeObjectOnRoad(obj, info.uMin + 0.35, obj.targetLaneV);
            return;
        }
    }

    // Steering & longitudinal acceleration command
    double steerTarget = 0.0;
    double accelCmd = 0.0;

    if (obj.driveMode == DriveMode::AutoCruise) {
        double lookahead = std::clamp(1.2 + 0.32 * std::abs(obj.speed), 1.0, 7.5) * obj.scale;
        double uTarget = obj.u + lookahead;
        if (info.uIsClosed && info.uCloseMax > info.uCloseMin) {
            double span = info.uCloseMax - info.uCloseMin;
            while (uTarget > info.uCloseMax) uTarget -= span;
            while (uTarget < info.uCloseMin) uTarget += span;
        } else {
            uTarget = std::min(uTarget, info.uMax);
        }

        double vTarget = std::clamp(obj.targetLaneV, info.vMin, info.vMax);
        double tx = obj.x, ty = obj.y;
        m_road->evalUV2XY(obj.cpCenter, uTarget, vTarget, tx, ty);

        double dx = tx - obj.x;
        double dy = ty - obj.y;
        double dist = std::hypot(dx, dy);
        if (dist > 1e-4) {
            double alpha = wrapAngle(std::atan2(dy, dx) - obj.yaw);
            steerTarget = std::atan2(2.0 * wheelbase * std::sin(alpha), dist);
            steerTarget = std::clamp(steerTarget, -maxSteer, maxSteer);
        }

        double desiredSpeed = obj.targetSpeed;
        if (!info.uIsClosed && !m_loopAtEnd && obj.u >= info.uMax - 2.0) {
            double rem = std::max(0.0, info.uMax - 0.25 - obj.u);
            desiredSpeed = std::min(desiredSpeed, std::sqrt(2.0 * 4.0 * rem));
        }

        double speedErr = desiredSpeed - obj.speed;
        accelCmd = std::clamp(speedErr * 3.0, -10.0, 8.0);
    } else if (obj.driveMode == DriveMode::StraightLine) {
        // Hold initial world heading without lane following (VI-Motorcycle Straight Line Analysis style)
        steerTarget = 0.0;
        double speedErr = obj.targetSpeed - obj.speed;
        accelCmd = std::clamp(speedErr * 3.0, -10.0, 8.0);
    } else if (input) {
        double steerDir = 0.0;
        if (input->left) steerDir += 1.0;
        if (input->right) steerDir -= 1.0;
        steerTarget = steerDir * maxSteer;

        if (input->brake) {
            accelCmd = (obj.speed > 0.05) ? -14.0 : (obj.speed < -0.05 ? 14.0 : 0.0);
            if (std::abs(obj.speed) <= 0.15) obj.speed = 0.0;
        } else if (input->forward) {
            accelCmd = 7.5;
        } else if (input->backward) {
            accelCmd = (obj.speed > 0.2) ? -11.0 : -4.5;
        } else {
            // Rolling resistance / engine braking
            accelCmd = -0.35 * obj.speed;
        }
    } else {
        accelCmd = -0.35 * obj.speed;
    }

    // Smooth steering actuator
    double steerRate = 4.5;
    double steerDiff = steerTarget - obj.steerAngle;
    double maxSteerStep = steerRate * dt;
    if (std::abs(steerDiff) <= maxSteerStep) obj.steerAngle = steerTarget;
    else obj.steerAngle += (steerDiff > 0.0 ? maxSteerStep : -maxSteerStep);

    // Road slope & banking gravity influence (especially felt in manual mode)
    double slopeAccel = -kGravity * std::sin(obj.pitch);
    if (obj.driveMode != DriveMode::Manual) {
        slopeAccel *= 0.25;
    }
    double drag = -0.015 * obj.speed * std::abs(obj.speed);
    obj.speed += (accelCmd + slopeAccel + drag) * dt;
    obj.speed = std::clamp(obj.speed, -12.0, 35.0);

    // Bicycle kinematic update
    obj.yawRate = (obj.speed / wheelbase) * std::tan(obj.steerAngle);
    double midYaw = obj.yaw + 0.5 * obj.yawRate * dt;
    obj.x += obj.speed * std::cos(midYaw) * dt;
    obj.y += obj.speed * std::sin(midYaw) * dt;
    obj.yaw = wrapAngle(obj.yaw + obj.yawRate * dt);
    obj.wheelSpin += (obj.speed / wheelRadius) * dt;

    // Refresh (u, v) at updated position
    if (m_road->evalXY2UV(obj.cpCenter, obj.x, obj.y, curU, curV)) {
        obj.u = curU;
        obj.v = curV;
    }
    if (m_road->evalUV2PK(obj.cpCenter, obj.u, obj.v, phi, curv)) {
        obj.roadPhi = phi;
        obj.roadCurv = curv;
    }

    // Query each wheel contact point via OpenCRG C-API
    const double lxCar[4] = {+halfL, +halfL, -halfL, -halfL};
    const double lyCar[4] = {+halfW, -halfW, +halfW, -halfW};
    const double lxBike[2] = {+halfL, -halfL};
    const double lyBike[2] = {0.0, 0.0};

    double cYaw = std::cos(obj.yaw);
    double sYaw = std::sin(obj.yaw);

    double groundSum = 0.0;
    int zCount = 0;

    for (int i = 0; i < obj.wheelCount; ++i) {
        double lx = isBike ? lxBike[i] : lxCar[i];
        double ly = isBike ? lyBike[i] : lyCar[i];
        double wx = obj.x + cYaw * lx - sYaw * ly;
        double wy = obj.y + sYaw * lx + cYaw * ly;
        double wz = obj.roadGroundZ;
        double wu = 0.0, wv = 0.0;
        bool uvOk = m_road->evalXY2UV(obj.cpWheel[i], wx, wy, wu, wv);
        bool inCore = uvOk &&
                      (info.uIsClosed || (wu >= info.uMin - 1e-3 && wu <= info.uMax + 1e-3)) &&
                      (wv >= info.vMin - 1e-3 && wv <= info.vMax + 1e-3);
        bool ok = m_road->evalXY2Z(obj.cpWheel[i], wx, wy, wz);
        obj.wheelWorldX[i] = wx;
        obj.wheelWorldY[i] = wy;
        obj.wheelValid[i] = ok && inCore;
        if (ok) {
            obj.wheelGroundZ[i] = wz;
            groundSum += wz;
            ++zCount;
        }
    }

    if (zCount > 0) {
        obj.roadGroundZ = groundSum / zCount;
    } else {
        double cz = obj.roadGroundZ;
        if (m_road->evalXY2Z(obj.cpCenter, obj.x, obj.y, cz)) {
            obj.roadGroundZ = cz;
        }
    }

    // Spring-damper suspension dynamics
    const double omega = 16.0; // rad/s (~2.5 Hz)
    const double zeta = 0.45;
    const double kSpring = omega * omega;
    const double cDamper = 2.0 * zeta * omega;

    double heaveForceSum = 0.0;
    double pitchMomentSum = 0.0;
    double rollMomentSum = 0.0;
    double sumX2 = 0.0;
    double sumY2 = 0.0;

    for (int i = 0; i < obj.wheelCount; ++i) {
        double lx = isBike ? lxBike[i] : lxCar[i];
        double ly = isBike ? lyBike[i] : lyCar[i];

        double zAttach = obj.z + lx * std::sin(obj.pitch) + ly * std::sin(obj.roll);
        double targetAttach = obj.wheelGroundZ[i] + restHeight;
        double deflection = targetAttach - zAttach; // positive when ground pushes chassis up
        double vAttach = obj.heaveVel + lx * obj.pitchVel + ly * obj.rollVel;

        double fWheel = kSpring * deflection - cDamper * vAttach;
        obj.wheelCompression[i] = deflection;

        heaveForceSum += fWheel;
        pitchMomentSum += fWheel * lx;
        rollMomentSum += fWheel * ly;
        sumX2 += lx * lx;
        sumY2 += ly * ly;
    }

    double heaveAccel = heaveForceSum / obj.wheelCount;
    double pitchAccel = (sumX2 > 1e-6) ? (pitchMomentSum / sumX2) : 0.0;

    obj.heaveVel += heaveAccel * dt;
    obj.z += obj.heaveVel * dt;

    obj.pitchVel += pitchAccel * dt;
    obj.pitch += obj.pitchVel * dt;

    if (!isBike && sumY2 > 1e-6) {
        double aLat = obj.speed * obj.yawRate;
        double bodyRollTorque = -aLat * 0.45;
        double rollAccel = (rollMomentSum / sumY2) + bodyRollTorque;
        obj.rollVel += rollAccel * dt;
        obj.roll += obj.rollVel * dt;
    } else if (isBike) {
        double aLat = obj.speed * obj.yawRate;
        double targetLean = std::clamp(std::atan2(aLat, kGravity), -0.65, 0.65);
        targetLean = -targetLean;
        double leanAccel = 36.0 * (targetLean - obj.roll) - 9.0 * obj.rollVel;
        obj.rollVel += leanAccel * dt;
        obj.roll += obj.rollVel * dt;
    }

    // Clamp suspension excursions for safety
    double maxTravel = 0.25 * obj.scale;
    obj.z = std::clamp(obj.z, obj.roadGroundZ + restHeight - maxTravel, obj.roadGroundZ + restHeight + maxTravel);
    obj.pitch = std::clamp(obj.pitch, -0.75, 0.75);
    obj.roll = std::clamp(obj.roll, -0.80, 0.80);

    updateDomainDiagnostics(obj);
}

void Simulation::stepBall(SimObject& obj, double dt, const ManualControlInput* input) {
    const auto& info = m_road->info();
    const double radius = 0.30 * obj.scale;

    double curU = obj.u, curV = obj.v;
    if (m_road->evalXY2UV(obj.cpCenter, obj.x, obj.y, curU, curV)) {
        obj.u = curU;
        obj.v = curV;
    }
    double phi = obj.roadPhi, curv = 0.0;
    if (m_road->evalUV2PK(obj.cpCenter, obj.u, obj.v, phi, curv)) {
        obj.roadPhi = phi;
        obj.roadCurv = curv;
    }

    if (!info.uIsClosed && obj.driveMode == DriveMode::AutoCruise && obj.u >= info.uMax - 0.35 && m_loopAtEnd) {
        placeObjectOnRoad(obj, info.uMin + 0.35, obj.targetLaneV);
        return;
    }

    // Estimate local surface slope gradient around ball center
    double eps = 0.15 * obj.scale;
    double zC = obj.roadGroundZ;
    double zXp = zC, zXm = zC, zYp = zC, zYm = zC;
    m_road->evalXY2Z(obj.cpCenter, obj.x, obj.y, zC);
    m_road->evalXY2Z(obj.cpWheel[0], obj.x + eps, obj.y, zXp);
    m_road->evalXY2Z(obj.cpWheel[0], obj.x - eps, obj.y, zXm);
    m_road->evalXY2Z(obj.cpWheel[0], obj.x, obj.y + eps, zYp);
    m_road->evalXY2Z(obj.cpWheel[0], obj.x, obj.y - eps, zYm);

    double dzdx = (zXp - zXm) / (2.0 * eps);
    double dzdy = (zYp - zYm) / (2.0 * eps);

    // Gravity acceleration along slope
    double ax = -kGravity * dzdx;
    double ay = -kGravity * dzdy;

    if (obj.driveMode == DriveMode::AutoCruise) {
        double lookahead = std::clamp(1.5 + 0.3 * std::hypot(obj.vx, obj.vy), 1.2, 6.0) * obj.scale;
        double uTarget = obj.u + lookahead;
        if (info.uIsClosed && info.uCloseMax > info.uCloseMin) {
            double span = info.uCloseMax - info.uCloseMin;
            while (uTarget > info.uCloseMax) uTarget -= span;
            while (uTarget < info.uCloseMin) uTarget += span;
        } else {
            uTarget = std::min(uTarget, info.uMax);
        }
        double vTarget = std::clamp(obj.targetLaneV, info.vMin, info.vMax);
        double tx = obj.x, ty = obj.y;
        m_road->evalUV2XY(obj.cpCenter, uTarget, vTarget, tx, ty);

        double dx = tx - obj.x;
        double dy = ty - obj.y;
        double dist = std::hypot(dx, dy);
        if (dist > 1e-4) {
            double desiredVx = obj.targetSpeed * (dx / dist);
            double desiredVy = obj.targetSpeed * (dy / dist);
            ax += 3.5 * (desiredVx - obj.vx);
            ay += 3.5 * (desiredVy - obj.vy);
            obj.yaw = std::atan2(dy, dx);
        }
    } else if (obj.driveMode == DriveMode::StraightLine) {
        double desiredVx = obj.targetSpeed * std::cos(obj.yaw);
        double desiredVy = obj.targetSpeed * std::sin(obj.yaw);
        ax += 3.5 * (desiredVx - obj.vx);
        ay += 3.5 * (desiredVy - obj.vy);
    } else if (input) {
        double thrust = 8.0;
        double fwdX = std::cos(obj.roadPhi);
        double fwdY = std::sin(obj.roadPhi);
        double leftX = -fwdY;
        double leftY = fwdX;
        if (input->forward)  { ax += thrust * fwdX; ay += thrust * fwdY; }
        if (input->backward) { ax -= thrust * fwdX; ay -= thrust * fwdY; }
        if (input->left)     { ax += thrust * leftX; ay += thrust * leftY; }
        if (input->right)    { ax -= thrust * leftX; ay -= thrust * leftY; }
        if (input->brake)    { ax -= 6.0 * obj.vx; ay -= 6.0 * obj.vy; }
        ax -= 0.35 * obj.vx;
        ay -= 0.35 * obj.vy;
    } else {
        ax -= 0.25 * obj.vx;
        ay -= 0.25 * obj.vy;
    }

    obj.vx += ax * dt;
    obj.vy += ay * dt;
    obj.speed = std::hypot(obj.vx, obj.vy);
    if (obj.speed > 30.0) {
        obj.vx *= 30.0 / obj.speed;
        obj.vy *= 30.0 / obj.speed;
        obj.speed = 30.0;
    }

    double dx = obj.vx * dt;
    double dy = obj.vy * dt;
    obj.x += dx;
    obj.y += dy;

    double distMoved = std::hypot(dx, dy);
    if (distMoved > 1e-7) {
        rotateMat3AxisAngle(obj.ballRotMat, -dy, dx, 0.0, distMoved / radius);
        if (obj.driveMode == DriveMode::Manual) {
            obj.yaw = std::atan2(obj.vy, obj.vx);
        }
    }

    if (m_road->evalXY2UV(obj.cpCenter, obj.x, obj.y, curU, curV)) {
        obj.u = curU;
        obj.v = curV;
    }
    if (m_road->evalUV2PK(obj.cpCenter, obj.u, obj.v, phi, curv)) {
        obj.roadPhi = phi;
        obj.roadCurv = curv;
    }

    m_road->evalXY2Z(obj.cpCenter, obj.x, obj.y, zC);
    obj.roadGroundZ = zC;
    obj.wheelWorldX[0] = obj.x;
    obj.wheelWorldY[0] = obj.y;
    obj.wheelGroundZ[0] = zC;
    obj.wheelValid[0] =
        (info.uIsClosed || (obj.u >= info.uMin - 1e-3 && obj.u <= info.uMax + 1e-3)) &&
        (obj.v >= info.vMin - 1e-3 && obj.v <= info.vMax + 1e-3);

    // Gentle vertical bounce follow
    double targetZ = zC + radius;
    double fZ = 220.0 * (targetZ - obj.z) - 22.0 * obj.heaveVel;
    obj.heaveVel += fZ * dt;
    obj.z += obj.heaveVel * dt;
    if (obj.z < targetZ - 0.03 * obj.scale) {
        obj.z = targetZ;
        if (obj.heaveVel < 0.0) obj.heaveVel = -0.3 * obj.heaveVel;
    }
    obj.pitch = std::atan(-dzdx);
    obj.roll = std::atan(-dzdy);

    updateDomainDiagnostics(obj);
}

void Simulation::recordTelemetry(SimObject& obj) {
    TelemetrySample s;
    s.time = m_simTime;
    s.frontGroundZ = obj.wheelGroundZ[0];
    s.rearGroundZ = (obj.type == SimObjectType::Car)
                        ? 0.5 * (obj.wheelGroundZ[2] + obj.wheelGroundZ[3])
                        : (obj.type == SimObjectType::Bike ? obj.wheelGroundZ[1] : obj.wheelGroundZ[0]);
    s.chassisZ = obj.z;
    s.pitchDeg = obj.pitch * (180.0 / kPi);
    s.rollDeg = obj.roll * (180.0 / kPi);
    s.speed = obj.speed;
    s.u = obj.u;
    s.v = obj.v;

    obj.telemetry.push_back(s);
    while (obj.telemetry.size() > 300) {
        obj.telemetry.pop_front();
    }
}
