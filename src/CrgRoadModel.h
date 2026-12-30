#pragma once

#include <cstdint>
#include <string>
#include <vector>

enum class ModsApplyMode {
    FileModsOnly = 0,        // Apply crgDataSetModifiersApply only if $ROAD_CRG_MODS exists in file
    RawNoMods = 1,           // Do not call crgDataSetModifiersApply (raw unmodified CRG)
    ForceOpenCrgDefaults = 2 // Always call crgDataSetModifiersApply (matches crgSimple demo)
};

struct RoadVertex {
    float px, py, pz;   // Position relative to scene origin
    float nx, ny, nz;   // Surface normal (world space)
    float u, v;         // CRG road coordinates
    float zRel;         // z - z_refline(u)
    float valid;        // 1.0f if valid sample, 0.0f if NaN/invalid
};

struct LineVertex {
    float px, py, pz;
    float r, g, b, a;
};

struct RoadChunk {
    uint32_t indexStart = 0;
    uint32_t indexCount = 0;
    float minX = 0.0f, minY = 0.0f, minZ = 0.0f;
    float maxX = 0.0f, maxY = 0.0f, maxZ = 0.0f;
};

struct CrgRoadInfo {
    std::string filePath;
    std::string fileName;
    ModsApplyMode modsMode = ModsApplyMode::FileModsOnly;
    bool hasFileModsBlock = false;
    bool modsApplied = false;
    std::string fileModsText;

    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;
    double uInc = 0.0;
    double vInc = 0.0;
    int uIsClosed = 0;
    double uCloseMin = 0.0;
    double uCloseMax = 0.0;

    // Start and end reference line pose in world coordinates
    double startX = 0.0, startY = 0.0, startZ = 0.0, startPhi = 0.0;
    double endX = 0.0, endY = 0.0, endZ = 0.0, endPhi = 0.0;

    // World bounding box
    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;
    double minZ = 0.0, maxZ = 0.0;

    // Origin subtracted for float32 GPU precision (0,0,0 for local coordinates)
    double originX = 0.0;
    double originY = 0.0;
    double originZ = 0.0;

    // Relative roughness range (z - zRef)
    double zRelMin = -0.05;
    double zRelMax = 0.05;

    uint32_t nativeNu = 0;
    uint32_t nativeNv = 0;
    uint64_t nativePointCount = 0;

    uint32_t meshNu = 0;
    uint32_t meshNv = 0;
    double meshDu = 0.0;
    double meshDv = 0.0;
    double meshUMin = 0.0;
    double meshUMax = 0.0;
    uint32_t triangleCount = 0;
};

struct CrgRoadMesh {
    std::vector<RoadVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<RoadChunk> chunks;
    std::vector<LineVertex> refLine;
    std::vector<LineVertex> borderLines;
    uint32_t nu = 0;
    uint32_t nv = 0;
};

struct CrgCompareStats {
    bool valid = false;
    std::string label;
    double startDeltaDist = 0.0;
    double endDeltaDist = 0.0;
    double startDeltaPhiDeg = 0.0;
    double maxAbsDeltaZ = 0.0;
    double rmsDeltaZ = 0.0;
    double maxAbsDeltaXY = 0.0;
    double otherStartX = 0.0, otherStartY = 0.0, otherStartPhi = 0.0;
    double otherEndX = 0.0, otherEndY = 0.0, otherEndPhi = 0.0;
};

class CrgRoadModel {
public:
    CrgRoadModel();
    ~CrgRoadModel();

    CrgRoadModel(const CrgRoadModel&) = delete;
    CrgRoadModel& operator=(const CrgRoadModel&) = delete;

    bool loadFromFile(const std::string& filePath, std::string& outError,
                      ModsApplyMode modsMode = ModsApplyMode::FileModsOnly);
    bool reloadModsMode(ModsApplyMode modsMode, std::string& outError);
    void unload();

    bool isLoaded() const { return m_dataSetId > 0 && m_cpId >= 0; }
    int dataSetId() const { return m_dataSetId; }
    const CrgRoadInfo& info() const { return m_info; }
    const CrgRoadMesh& mesh() const { return m_mesh; }

    // Ghost / Comparison overlay support (rendered in primary's scene origin frame)
    bool loadCompareFromFile(const std::string& filePath, ModsApplyMode modsMode, std::string& outError);
    bool buildRawGhostFromCurrent(std::string& outError);
    void clearCompare();
    bool hasCompare() const { return m_hasCompare; }
    const CrgRoadMesh& compareMesh() const { return m_compareMesh; }
    const CrgCompareStats& compareStats() const { return m_compareStats; }

    // Build / rebuild surface mesh with a vertex budget and optional U window
    bool rebuildMesh(uint32_t maxVertices = 360000,
                     bool useCustomUWindow = false,
                     double windowUMin = 0.0,
                     double windowUMax = 0.0);

    // Contact point management for simulation objects
    int createSimContactPoint() const;
    void deleteSimContactPoint(int cpId) const;

    // OpenCRG C-API query wrappers (world coordinates)
    bool evalUV2XY(int cpId, double u, double v, double& x, double& y) const;
    bool evalUV2Z(int cpId, double u, double v, double& z) const;
    bool evalUV2PK(int cpId, double u, double v, double& phi, double& curv) const;
    bool evalXY2UV(int cpId, double x, double y, double& u, double& v) const;
    bool evalXY2Z(int cpId, double x, double y, double& z) const;
    bool evalXY2PK(int cpId, double x, double y, double& phi, double& curv) const;

    // Convenience queries using internal contact point
    bool queryUV2XY(double u, double v, double& x, double& y) const;
    bool queryUV2Z(double u, double v, double& z) const;
    bool queryUV2PK(double u, double v, double& phi, double& curv) const;
    bool queryXY2Z(double x, double y, double& z) const;
    bool queryXY2UV(double x, double y, double& u, double& v) const;

    // Raycast against rendered mesh triangles (returns world coords & u,v)
    bool pickSurface(double rayOriginX, double rayOriginY, double rayOriginZ,
                     double rayDirX, double rayDirY, double rayDirZ,
                     double zExaggeration,
                     double& outX, double& outY, double& outZ,
                     double& outU, double& outV) const;

    // Capture recent OpenCRG log lines
    static std::vector<std::string> takeLogMessages();

private:
    static void inspectHeaderMods(const std::string& filePath, bool& hasModsBlock, std::string& modsText);
    static bool buildMeshForDataSet(int cpId, const CrgRoadInfo& info,
                                    double originX, double originY, double originZ,
                                    uint32_t maxVertices,
                                    bool useCustomUWindow, double windowUMin, double windowUMax,
                                    CrgRoadMesh& outMesh, CrgRoadInfo* ioStatsInfo);

    int m_dataSetId = 0;
    int m_cpId = -1;
    CrgRoadInfo m_info;
    CrgRoadMesh m_mesh;

    bool m_hasCompare = false;
    CrgRoadMesh m_compareMesh;
    CrgCompareStats m_compareStats;

    static int crgMessageCallback(int level, char* message);
};
