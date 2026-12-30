#include "CrgRoadModel.h"

extern "C" {
#include "crgBaseLib.h"
}

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <mutex>
#include <sstream>

namespace {
constexpr double kPi = 3.14159265358979323846;

std::mutex g_logMutex;
std::vector<std::string> g_logMessages;

std::string extractFileName(const std::string& path) {
    size_t pos = path.find_last_of("/\\");
    if (pos == std::string::npos) {
        return path;
    }
    return path.substr(pos + 1);
}

std::string trimCopy(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string toUpperCopy(const std::string& s) {
    std::string out = s;
    for (char& ch : out) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return out;
}

double wrapAngleDeg(double deg) {
    while (deg > 180.0) deg -= 360.0;
    while (deg < -180.0) deg += 360.0;
    return deg;
}

bool intersectRayAABB(double ox, double oy, double oz,
                      double dx, double dy, double dz,
                      double minX, double minY, double minZ,
                      double maxX, double maxY, double maxZ,
                      double maxT) {
    double tmin = 0.0;
    double tmax = maxT;

    auto slab = [&](double o, double d, double bmin, double bmax) -> bool {
        if (std::abs(d) < 1e-12) {
            return o >= bmin && o <= bmax;
        }
        double invD = 1.0 / d;
        double t1 = (bmin - o) * invD;
        double t2 = (bmax - o) * invD;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        return tmin <= tmax;
    };

    return slab(ox, dx, minX, maxX) &&
           slab(oy, dy, minY, maxY) &&
           slab(oz, dz, minZ, maxZ);
}
} // namespace

int CrgRoadModel::crgMessageCallback(int level, char* message) {
    if (!message) return 0;
    const char* prefix = "INFO";
    switch (level) {
        case dCrgMsgLevelFatal:  prefix = "FATAL"; break;
        case dCrgMsgLevelWarn:   prefix = "WARN"; break;
        case dCrgMsgLevelNotice: prefix = "NOTICE"; break;
        case dCrgMsgLevelInfo:   prefix = "INFO"; break;
        case dCrgMsgLevelDebug:  prefix = "DEBUG"; break;
        default: break;
    }
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_logMessages.size() > 256) {
        g_logMessages.erase(g_logMessages.begin(), g_logMessages.begin() + 64);
    }
    std::string line = std::string("[CRG ") + prefix + "] " + message;
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
        line.pop_back();
    }
    g_logMessages.push_back(std::move(line));
    return 0;
}

std::vector<std::string> CrgRoadModel::takeLogMessages() {
    std::lock_guard<std::mutex> lock(g_logMutex);
    std::vector<std::string> out;
    out.swap(g_logMessages);
    return out;
}

void CrgRoadModel::inspectHeaderMods(const std::string& filePath, bool& hasModsBlock, std::string& modsText) {
    hasModsBlock = false;
    modsText.clear();

    std::ifstream in(filePath, std::ios::binary);
    if (!in) return;

    std::string line;
    bool inMods = false;
    int lineCount = 0;
    std::ostringstream oss;

    while (std::getline(in, line) && lineCount < 400) {
        ++lineCount;
        if (line.rfind("$$$$$$$$", 0) == 0) break;

        // Strip inline comments starting with '!'
        size_t bang = line.find('!');
        std::string clean = (bang != std::string::npos) ? line.substr(0, bang) : line;
        clean = trimCopy(clean);
        if (clean.empty()) continue;

        std::string upper = toUpperCopy(clean);
        if (upper[0] == '$') {
            if (upper == "$ROAD_CRG_MODS") {
                hasModsBlock = true;
                inMods = true;
            } else if (upper == "$") {
                inMods = false;
            } else if (upper.rfind("$!", 0) != 0) {
                inMods = false;
            }
            continue;
        }

        if (inMods) {
            oss << clean << "\n";
        }
    }

    modsText = trimCopy(oss.str());
}

CrgRoadModel::CrgRoadModel() {
    crgMsgSetCallback(CrgRoadModel::crgMessageCallback);
    crgMsgSetLevel(dCrgMsgLevelWarn);
    crgMsgSetMaxWarnMsgs(50);
    crgLoaderSuppressFileNotFoundFatalMsg(true);
}

CrgRoadModel::~CrgRoadModel() {
    unload();
}

void CrgRoadModel::unload() {
    clearCompare();
    if (m_cpId >= 0) {
        crgContactPointDelete(m_cpId);
        m_cpId = -1;
    }
    if (m_dataSetId > 0) {
        crgContactPointDeleteAll(m_dataSetId);
        crgDataSetRelease(m_dataSetId);
        m_dataSetId = 0;
    }
    m_info = CrgRoadInfo{};
    m_mesh = CrgRoadMesh{};
}

void CrgRoadModel::clearCompare() {
    m_hasCompare = false;
    m_compareMesh = CrgRoadMesh{};
    m_compareStats = CrgCompareStats{};
}

bool CrgRoadModel::loadFromFile(const std::string& filePath, std::string& outError, ModsApplyMode modsMode) {
    unload();

    bool hasModsBlock = false;
    std::string modsText;
    inspectHeaderMods(filePath, hasModsBlock, modsText);

    int dsId = crgLoaderReadFile(filePath.c_str());
    if (dsId <= 0) {
        outError = "Failed to load CRG file: " + filePath;
        return false;
    }

    if (!crgCheck(dsId)) {
        crgDataSetRelease(dsId);
        outError = "CRG validation failed (crgCheck returned false) for: " + filePath;
        return false;
    }

    bool applied = false;
    if (modsMode == ModsApplyMode::ForceOpenCrgDefaults ||
        (modsMode == ModsApplyMode::FileModsOnly && hasModsBlock)) {
        crgDataSetModifiersApply(dsId);
        applied = true;
    }

    int cpId = crgContactPointCreate(dsId);
    if (cpId < 0) {
        crgDataSetRelease(dsId);
        outError = "Failed to create OpenCRG contact point.";
        return false;
    }

    crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeU, dCrgBorderModeExKeep);
    crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeV, dCrgBorderModeExKeep);

    m_dataSetId = dsId;
    m_cpId = cpId;
    m_info = CrgRoadInfo{};
    m_info.filePath = filePath;
    m_info.fileName = extractFileName(filePath);
    m_info.modsMode = modsMode;
    m_info.hasFileModsBlock = hasModsBlock;
    m_info.modsApplied = applied;
    m_info.fileModsText = modsText;

    crgDataSetGetURange(dsId, &m_info.uMin, &m_info.uMax);
    crgDataSetGetVRange(dsId, &m_info.vMin, &m_info.vMax);
    crgDataSetGetIncrements(dsId, &m_info.uInc, &m_info.vInc);
    crgDataSetGetUtilityDataClosedTrack(dsId, &m_info.uIsClosed, &m_info.uCloseMin, &m_info.uCloseMax);

    if (m_info.uIsClosed) {
        crgContactPointOptionSetInt(cpId, dCrgCpOptionRefLineContinue, dCrgRefLineCloseTrack);
    }

    double kDummy = 0.0;
    double vRef = std::clamp(0.0, m_info.vMin, m_info.vMax);
    crgEvaluv2xy(cpId, m_info.uMin, vRef, &m_info.startX, &m_info.startY);
    crgEvaluv2z(cpId, m_info.uMin, vRef, &m_info.startZ);
    crgEvaluv2pk(cpId, m_info.uMin, vRef, &m_info.startPhi, &kDummy);

    crgEvaluv2xy(cpId, m_info.uMax, vRef, &m_info.endX, &m_info.endY);
    crgEvaluv2z(cpId, m_info.uMax, vRef, &m_info.endZ);
    crgEvaluv2pk(cpId, m_info.uMax, vRef, &m_info.endPhi, &kDummy);

    double uSpan = std::max(1e-4, m_info.uMax - m_info.uMin);
    double vSpan = std::max(1e-4, m_info.vMax - m_info.vMin);
    double effUInc = (m_info.uInc > 1e-9) ? m_info.uInc : (uSpan / 200.0);
    double effVInc = (m_info.vInc > 1e-9) ? m_info.vInc : (vSpan / 24.0);

    m_info.nativeNu = static_cast<uint32_t>(std::max(2.0, std::floor(uSpan / effUInc + 0.5) + 1.0));
    m_info.nativeNv = static_cast<uint32_t>(std::max(2.0, std::floor(vSpan / effVInc + 0.5) + 1.0));
    m_info.nativePointCount = static_cast<uint64_t>(m_info.nativeNu) * static_cast<uint64_t>(m_info.nativeNv);

    double minX = std::numeric_limits<double>::max();
    double maxX = -std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxY = -std::numeric_limits<double>::max();
    double minZ = std::numeric_limits<double>::max();
    double maxZ = -std::numeric_limits<double>::max();

    const uint32_t scanU = std::min<uint32_t>(m_info.nativeNu, 300);
    const uint32_t scanV = std::min<uint32_t>(m_info.nativeNv, 15);
    bool anyValid = false;

    for (uint32_t iu = 0; iu < scanU; ++iu) {
        double fu = (scanU > 1) ? static_cast<double>(iu) / (scanU - 1) : 0.0;
        double u = m_info.uMin + fu * uSpan;
        for (uint32_t iv = 0; iv < scanV; ++iv) {
            double fv = (scanV > 1) ? static_cast<double>(iv) / (scanV - 1) : 0.5;
            double v = m_info.vMin + fv * vSpan;
            double x = 0.0, y = 0.0, z = 0.0;
            if (crgEvaluv2xy(m_cpId, u, v, &x, &y) && crgEvaluv2z(m_cpId, u, v, &z)) {
                if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                    minX = std::min(minX, x);
                    maxX = std::max(maxX, x);
                    minY = std::min(minY, y);
                    maxY = std::max(maxY, y);
                    minZ = std::min(minZ, z);
                    maxZ = std::max(maxZ, z);
                    anyValid = true;
                }
            }
        }
    }

    if (!anyValid) {
        minX = maxX = minY = maxY = minZ = maxZ = 0.0;
    }

    m_info.minX = minX;
    m_info.maxX = maxX;
    m_info.minY = minY;
    m_info.maxY = maxY;
    m_info.minZ = minZ;
    m_info.maxZ = maxZ;

    // Preserve true world (0,0,0) for local coordinates; only recenter for huge UTM coords
    double maxAbsXY = std::max({std::abs(minX), std::abs(maxX), std::abs(minY), std::abs(maxY)});
    double maxAbsZ = std::max(std::abs(minZ), std::abs(maxZ));
    if (maxAbsXY < 50000.0 && maxAbsZ < 5000.0) {
        m_info.originX = 0.0;
        m_info.originY = 0.0;
        m_info.originZ = 0.0;
    } else {
        m_info.originX = 0.5 * (minX + maxX);
        m_info.originY = 0.5 * (minY + maxY);
        m_info.originZ = minZ;
    }

    if (!rebuildMesh(360000, false, 0.0, 0.0)) {
        outError = "Failed to build 3D mesh from CRG surface.";
        unload();
        return false;
    }

    return true;
}

bool CrgRoadModel::reloadModsMode(ModsApplyMode modsMode, std::string& outError) {
    if (m_info.filePath.empty()) return false;
    std::string path = m_info.filePath;
    return loadFromFile(path, outError, modsMode);
}

bool CrgRoadModel::buildMeshForDataSet(int cpId, const CrgRoadInfo& info,
                                       double originX, double originY, double originZ,
                                       uint32_t maxVertices,
                                       bool useCustomUWindow, double windowUMin, double windowUMax,
                                       CrgRoadMesh& outMesh, CrgRoadInfo* ioStatsInfo) {
    if (cpId < 0) return false;

    double u0 = info.uMin;
    double u1 = info.uMax;
    if (useCustomUWindow) {
        u0 = std::max(info.uMin, windowUMin);
        u1 = std::min(info.uMax, windowUMax);
        if (u1 - u0 < 0.1) {
            u0 = info.uMin;
            u1 = std::min(info.uMax, info.uMin + 10.0);
        }
    }

    double uSpan = std::max(1e-4, u1 - u0);
    double vSpan = std::max(1e-4, info.vMax - info.vMin);
    double effUInc = (info.uInc > 1e-9) ? info.uInc : (uSpan / 200.0);
    double effVInc = (info.vInc > 1e-9) ? info.vInc : (vSpan / 24.0);

    uint64_t localNativeNu = static_cast<uint64_t>(std::max(2.0, std::floor(uSpan / effUInc + 0.5) + 1.0));
    uint64_t localNativeNv = static_cast<uint64_t>(std::max(2.0, std::floor(vSpan / effVInc + 0.5) + 1.0));
    if (info.vInc <= 1e-9) {
        localNativeNv = 33;
    }

    uint32_t nu = 2;
    uint32_t nv = 2;

    if (localNativeNu * localNativeNv <= maxVertices) {
        nu = static_cast<uint32_t>(localNativeNu);
        nv = static_cast<uint32_t>(localNativeNv);
    } else {
        uint32_t targetNv = static_cast<uint32_t>(std::min<uint64_t>(localNativeNv, 65));
        targetNv = std::max<uint32_t>(targetNv, 17);
        uint32_t targetNu = std::max<uint32_t>(2, maxVertices / targetNv);
        if (targetNu > localNativeNu) {
            targetNu = static_cast<uint32_t>(localNativeNu);
            targetNv = std::max<uint32_t>(2, std::min<uint64_t>(localNativeNv, maxVertices / targetNu));
        }
        nu = targetNu;
        nv = targetNv;
    }

    outMesh.vertices.clear();
    outMesh.indices.clear();
    outMesh.chunks.clear();
    outMesh.refLine.clear();
    outMesh.borderLines.clear();
    outMesh.nu = nu;
    outMesh.nv = nv;

    outMesh.vertices.resize(static_cast<size_t>(nu) * static_cast<size_t>(nv));

    double meshMinX = std::numeric_limits<double>::max();
    double meshMaxX = -std::numeric_limits<double>::max();
    double meshMinY = std::numeric_limits<double>::max();
    double meshMaxY = -std::numeric_limits<double>::max();
    double meshMinZ = std::numeric_limits<double>::max();
    double meshMaxZ = -std::numeric_limits<double>::max();
    double zRelMin = std::numeric_limits<double>::max();
    double zRelMax = -std::numeric_limits<double>::max();

    const double vRefSample = std::clamp(0.0, info.vMin, info.vMax);

    for (uint32_t iu = 0; iu < nu; ++iu) {
        double fu = (nu > 1) ? static_cast<double>(iu) / (nu - 1) : 0.0;
        double u = u0 + fu * uSpan;
        if (iu == nu - 1) u = u1;

        double zRef = 0.0;
        bool zRefOk = (crgEvaluv2z(cpId, u, vRefSample, &zRef) != 0) && std::isfinite(zRef);

        double rx = 0.0, ry = 0.0;
        if (zRefOk && crgEvaluv2xy(cpId, u, vRefSample, &rx, &ry) && std::isfinite(rx) && std::isfinite(ry)) {
            LineVertex lv{};
            lv.px = static_cast<float>(rx - originX);
            lv.py = static_cast<float>(ry - originY);
            lv.pz = static_cast<float>(zRef - originZ);
            lv.r = 1.0f; lv.g = 0.82f; lv.b = 0.15f; lv.a = 1.0f;
            outMesh.refLine.push_back(lv);
        }

        for (uint32_t iv = 0; iv < nv; ++iv) {
            double fv = (nv > 1) ? static_cast<double>(iv) / (nv - 1) : 0.5;
            double v = info.vMin + fv * vSpan;
            if (iv == nv - 1) v = info.vMax;

            double x = 0.0, y = 0.0, z = 0.0;
            bool ok = (crgEvaluv2xy(cpId, u, v, &x, &y) != 0) &&
                      (crgEvaluv2z(cpId, u, v, &z) != 0) &&
                      std::isfinite(x) && std::isfinite(y) && std::isfinite(z);

            RoadVertex& vert = outMesh.vertices[static_cast<size_t>(iu) * nv + iv];
            vert.u = static_cast<float>(u);
            vert.v = static_cast<float>(v);
            vert.nx = 0.0f;
            vert.ny = 0.0f;
            vert.nz = 1.0f;

            if (ok) {
                vert.px = static_cast<float>(x - originX);
                vert.py = static_cast<float>(y - originY);
                vert.pz = static_cast<float>(z - originZ);
                double zr = zRefOk ? (z - zRef) : 0.0;
                vert.zRel = static_cast<float>(zr);
                vert.valid = 1.0f;

                meshMinX = std::min(meshMinX, x);
                meshMaxX = std::max(meshMaxX, x);
                meshMinY = std::min(meshMinY, y);
                meshMaxY = std::max(meshMaxY, y);
                meshMinZ = std::min(meshMinZ, z);
                meshMaxZ = std::max(meshMaxZ, z);
                zRelMin = std::min(zRelMin, zr);
                zRelMax = std::max(zRelMax, zr);
            } else {
                vert.px = 0.0f;
                vert.py = 0.0f;
                vert.pz = 0.0f;
                vert.zRel = 0.0f;
                vert.valid = 0.0f;
            }
        }
    }

    if (ioStatsInfo) {
        if (!useCustomUWindow && meshMinX <= meshMaxX) {
            ioStatsInfo->minX = meshMinX;
            ioStatsInfo->maxX = meshMaxX;
            ioStatsInfo->minY = meshMinY;
            ioStatsInfo->maxY = meshMaxY;
            ioStatsInfo->minZ = meshMinZ;
            ioStatsInfo->maxZ = meshMaxZ;
        }
        if (zRelMin <= zRelMax) {
            if (zRelMax - zRelMin < 1e-4) {
                zRelMin -= 0.01;
                zRelMax += 0.01;
            }
            ioStatsInfo->zRelMin = zRelMin;
            ioStatsInfo->zRelMax = zRelMax;
        }
    }

    // Normals via central differences
    for (uint32_t iu = 0; iu < nu; ++iu) {
        uint32_t iuPrev = (iu > 0) ? iu - 1 : 0;
        uint32_t iuNext = (iu + 1 < nu) ? iu + 1 : nu - 1;
        for (uint32_t iv = 0; iv < nv; ++iv) {
            RoadVertex& center = outMesh.vertices[static_cast<size_t>(iu) * nv + iv];
            if (center.valid < 0.5f) continue;

            uint32_t ivPrev = (iv > 0) ? iv - 1 : 0;
            uint32_t ivNext = (iv + 1 < nv) ? iv + 1 : nv - 1;

            const RoadVertex& uA = outMesh.vertices[static_cast<size_t>(iuPrev) * nv + iv];
            const RoadVertex& uB = outMesh.vertices[static_cast<size_t>(iuNext) * nv + iv];
            const RoadVertex& vA = outMesh.vertices[static_cast<size_t>(iu) * nv + ivPrev];
            const RoadVertex& vB = outMesh.vertices[static_cast<size_t>(iu) * nv + ivNext];

            const RoadVertex& pU0 = (uA.valid > 0.5f) ? uA : center;
            const RoadVertex& pU1 = (uB.valid > 0.5f) ? uB : center;
            const RoadVertex& pV0 = (vA.valid > 0.5f) ? vA : center;
            const RoadVertex& pV1 = (vB.valid > 0.5f) ? vB : center;

            float tux = pU1.px - pU0.px;
            float tuy = pU1.py - pU0.py;
            float tuz = pU1.pz - pU0.pz;

            float tvx = pV1.px - pV0.px;
            float tvy = pV1.py - pV0.py;
            float tvz = pV1.pz - pV0.pz;

            float nx = tuy * tvz - tuz * tvy;
            float ny = tuz * tvx - tux * tvz;
            float nz = tux * tvy - tuy * tvx;
            float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1e-8f) {
                if (nz < 0.0f) {
                    nx = -nx; ny = -ny; nz = -nz;
                }
                center.nx = nx / len;
                center.ny = ny / len;
                center.nz = nz / len;
            }
        }
    }

    // Build chunked triangle indices
    outMesh.indices.reserve(static_cast<size_t>(nu - 1) * static_cast<size_t>(nv - 1) * 6);
    constexpr uint32_t kRowsPerChunk = 24;
    for (uint32_t chunkStart = 0; chunkStart + 1 < nu; chunkStart += kRowsPerChunk) {
        uint32_t chunkEnd = std::min(chunkStart + kRowsPerChunk, nu - 1);
        RoadChunk chunk;
        chunk.indexStart = static_cast<uint32_t>(outMesh.indices.size());
        chunk.minX = chunk.minY = chunk.minZ = std::numeric_limits<float>::max();
        chunk.maxX = chunk.maxY = chunk.maxZ = -std::numeric_limits<float>::max();

        for (uint32_t iu = chunkStart; iu < chunkEnd; ++iu) {
            for (uint32_t iv = 0; iv + 1 < nv; ++iv) {
                uint32_t i00 = iu * nv + iv;
                uint32_t i10 = (iu + 1) * nv + iv;
                uint32_t i01 = iu * nv + (iv + 1);
                uint32_t i11 = (iu + 1) * nv + (iv + 1);

                const RoadVertex& v00 = outMesh.vertices[i00];
                const RoadVertex& v10 = outMesh.vertices[i10];
                const RoadVertex& v01 = outMesh.vertices[i01];
                const RoadVertex& v11 = outMesh.vertices[i11];

                if (v00.valid > 0.5f && v10.valid > 0.5f &&
                    v01.valid > 0.5f && v11.valid > 0.5f) {
                    outMesh.indices.push_back(i00);
                    outMesh.indices.push_back(i10);
                    outMesh.indices.push_back(i11);

                    outMesh.indices.push_back(i00);
                    outMesh.indices.push_back(i11);
                    outMesh.indices.push_back(i01);

                    for (const RoadVertex* vp : {&v00, &v10, &v01, &v11}) {
                        chunk.minX = std::min(chunk.minX, vp->px);
                        chunk.maxX = std::max(chunk.maxX, vp->px);
                        chunk.minY = std::min(chunk.minY, vp->py);
                        chunk.maxY = std::max(chunk.maxY, vp->py);
                        chunk.minZ = std::min(chunk.minZ, vp->pz);
                        chunk.maxZ = std::max(chunk.maxZ, vp->pz);
                    }
                }
            }
        }

        chunk.indexCount = static_cast<uint32_t>(outMesh.indices.size()) - chunk.indexStart;
        if (chunk.indexCount > 0) {
            outMesh.chunks.push_back(chunk);
        }
    }

    auto pushBorderSegment = [&](uint32_t iu, float r, float g, float b) {
        for (uint32_t iv = 0; iv + 1 < nv; ++iv) {
            const RoadVertex& a = outMesh.vertices[static_cast<size_t>(iu) * nv + iv];
            const RoadVertex& bV = outMesh.vertices[static_cast<size_t>(iu) * nv + iv + 1];
            if (a.valid > 0.5f && bV.valid > 0.5f) {
                outMesh.borderLines.push_back({a.px, a.py, a.pz, r, g, b, 1.0f});
                outMesh.borderLines.push_back({bV.px, bV.py, bV.pz, r, g, b, 1.0f});
            }
        }
    };
    pushBorderSegment(0, 0.2f, 0.95f, 0.4f);       // Start = green
    pushBorderSegment(nu - 1, 0.95f, 0.25f, 0.25f); // End = red

    if (ioStatsInfo) {
        ioStatsInfo->meshNu = nu;
        ioStatsInfo->meshNv = nv;
        ioStatsInfo->meshDu = (nu > 1) ? uSpan / (nu - 1) : 0.0;
        ioStatsInfo->meshDv = (nv > 1) ? vSpan / (nv - 1) : 0.0;
        ioStatsInfo->meshUMin = u0;
        ioStatsInfo->meshUMax = u1;
        ioStatsInfo->triangleCount = static_cast<uint32_t>(outMesh.indices.size() / 3);
    }

    return true;
}

bool CrgRoadModel::rebuildMesh(uint32_t maxVertices,
                               bool useCustomUWindow,
                               double windowUMin,
                               double windowUMax) {
    if (!isLoaded()) return false;
    return buildMeshForDataSet(m_cpId, m_info,
                               m_info.originX, m_info.originY, m_info.originZ,
                               maxVertices, useCustomUWindow, windowUMin, windowUMax,
                               m_mesh, &m_info);
}

bool CrgRoadModel::loadCompareFromFile(const std::string& filePath, ModsApplyMode modsMode, std::string& outError) {
    if (!isLoaded()) {
        outError = "Load a primary CRG file first.";
        return false;
    }

    bool hasModsBlock = false;
    std::string modsText;
    inspectHeaderMods(filePath, hasModsBlock, modsText);

    int dsId = crgLoaderReadFile(filePath.c_str());
    if (dsId <= 0) {
        outError = "Failed to load comparison CRG file: " + filePath;
        return false;
    }
    if (!crgCheck(dsId)) {
        crgDataSetRelease(dsId);
        outError = "Comparison CRG validation failed.";
        return false;
    }

    if (modsMode == ModsApplyMode::ForceOpenCrgDefaults ||
        (modsMode == ModsApplyMode::FileModsOnly && hasModsBlock)) {
        crgDataSetModifiersApply(dsId);
    }

    int cpId = crgContactPointCreate(dsId);
    if (cpId < 0) {
        crgDataSetRelease(dsId);
        outError = "Failed to create contact point for comparison CRG.";
        return false;
    }
    crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeU, dCrgBorderModeExKeep);
    crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeV, dCrgBorderModeExKeep);

    CrgRoadInfo cmpInfo;
    cmpInfo.filePath = filePath;
    cmpInfo.fileName = extractFileName(filePath);
    crgDataSetGetURange(dsId, &cmpInfo.uMin, &cmpInfo.uMax);
    crgDataSetGetVRange(dsId, &cmpInfo.vMin, &cmpInfo.vMax);
    crgDataSetGetIncrements(dsId, &cmpInfo.uInc, &cmpInfo.vInc);

    CrgRoadMesh tmpMesh;
    bool ok = buildMeshForDataSet(cpId, cmpInfo,
                                  m_info.originX, m_info.originY, m_info.originZ,
                                  120000, false, 0.0, 0.0,
                                  tmpMesh, nullptr);

    CrgCompareStats stats;
    if (ok) {
        stats.valid = true;
        stats.label = cmpInfo.fileName +
                      (modsMode == ModsApplyMode::RawNoMods ? " [Raw/No Mods]" : " [Mods Applied]");

        double vRefOther = std::clamp(0.0, cmpInfo.vMin, cmpInfo.vMax);
        double kDummy = 0.0;
        double sz0 = 0.0, ez0 = 0.0, ephi = 0.0;
        crgEvaluv2xy(cpId, cmpInfo.uMin, vRefOther, &stats.otherStartX, &stats.otherStartY);
        crgEvaluv2z(cpId, cmpInfo.uMin, vRefOther, &sz0);
        crgEvaluv2pk(cpId, cmpInfo.uMin, vRefOther, &stats.otherStartPhi, &kDummy);

        crgEvaluv2xy(cpId, cmpInfo.uMax, vRefOther, &stats.otherEndX, &stats.otherEndY);
        crgEvaluv2z(cpId, cmpInfo.uMax, vRefOther, &ez0);
        crgEvaluv2pk(cpId, cmpInfo.uMax, vRefOther, &stats.otherEndPhi, &ephi);

        stats.startDeltaDist = std::hypot(m_info.startX - stats.otherStartX, m_info.startY - stats.otherStartY);
        stats.endDeltaDist = std::hypot(m_info.endX - stats.otherEndX, m_info.endY - stats.otherEndY);
        stats.startDeltaPhiDeg = wrapAngleDeg((m_info.startPhi - stats.otherStartPhi) * (180.0 / kPi));

        // Sample (u, v) correspondence over overlapping domain
        double uLo = std::max(m_info.uMin, cmpInfo.uMin);
        double uHi = std::min(m_info.uMax, cmpInfo.uMax);
        double vLo = std::max(m_info.vMin, cmpInfo.vMin);
        double vHi = std::min(m_info.vMax, cmpInfo.vMax);

        if (uHi > uLo && vHi >= vLo) {
            constexpr int nU = 60;
            constexpr int nV = 9;
            double sumZ2 = 0.0;
            int count = 0;
            for (int iu = 0; iu < nU; ++iu) {
                double u = uLo + (uHi - uLo) * (static_cast<double>(iu) / (nU - 1));
                for (int iv = 0; iv < nV; ++iv) {
                    double v = (nV > 1) ? (vLo + (vHi - vLo) * (static_cast<double>(iv) / (nV - 1))) : vLo;
                    double x1 = 0, y1 = 0, z1 = 0;
                    double x2 = 0, y2 = 0, z2 = 0;
                    if (evalUV2XY(m_cpId, u, v, x1, y1) && evalUV2Z(m_cpId, u, v, z1) &&
                        crgEvaluv2xy(cpId, u, v, &x2, &y2) && crgEvaluv2z(cpId, u, v, &z2) &&
                        std::isfinite(z1) && std::isfinite(z2)) {
                        double dz = std::abs(z1 - z2);
                        double dxy = std::hypot(x1 - x2, y1 - y2);
                        stats.maxAbsDeltaZ = std::max(stats.maxAbsDeltaZ, dz);
                        stats.maxAbsDeltaXY = std::max(stats.maxAbsDeltaXY, dxy);
                        sumZ2 += dz * dz;
                        ++count;
                    }
                }
            }
            if (count > 0) {
                stats.rmsDeltaZ = std::sqrt(sumZ2 / count);
            }
        }
    }

    crgContactPointDelete(cpId);
    crgDataSetRelease(dsId);

    if (!ok) {
        outError = "Failed to build mesh for comparison CRG.";
        return false;
    }

    m_compareMesh = std::move(tmpMesh);
    m_compareStats = std::move(stats);
    m_hasCompare = true;
    return true;
}

bool CrgRoadModel::buildRawGhostFromCurrent(std::string& outError) {
    if (!isLoaded()) {
        outError = "No CRG file loaded.";
        return false;
    }
    return loadCompareFromFile(m_info.filePath, ModsApplyMode::RawNoMods, outError);
}

int CrgRoadModel::createSimContactPoint() const {
    if (!isLoaded()) return -1;
    int cpId = crgContactPointCreate(m_dataSetId);
    if (cpId >= 0) {
        crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeU, dCrgBorderModeExKeep);
        crgContactPointOptionSetInt(cpId, dCrgCpOptionBorderModeV, dCrgBorderModeExKeep);
        if (m_info.uIsClosed) {
            crgContactPointOptionSetInt(cpId, dCrgCpOptionRefLineContinue, dCrgRefLineCloseTrack);
        }
    }
    return cpId;
}

void CrgRoadModel::deleteSimContactPoint(int cpId) const {
    if (cpId >= 0) {
        crgContactPointDelete(cpId);
    }
}

bool CrgRoadModel::evalUV2XY(int cpId, double u, double v, double& x, double& y) const {
    if (cpId < 0) return false;
    return crgEvaluv2xy(cpId, u, v, &x, &y) != 0;
}

bool CrgRoadModel::evalUV2Z(int cpId, double u, double v, double& z) const {
    if (cpId < 0) return false;
    int ok = crgEvaluv2z(cpId, u, v, &z);
    return ok != 0 && std::isfinite(z);
}

bool CrgRoadModel::evalUV2PK(int cpId, double u, double v, double& phi, double& curv) const {
    if (cpId < 0) return false;
    return crgEvaluv2pk(cpId, u, v, &phi, &curv) != 0;
}

bool CrgRoadModel::evalXY2UV(int cpId, double x, double y, double& u, double& v) const {
    if (cpId < 0) return false;
    return crgEvalxy2uv(cpId, x, y, &u, &v) != 0;
}

bool CrgRoadModel::evalXY2Z(int cpId, double x, double y, double& z) const {
    if (cpId < 0) return false;
    int ok = crgEvalxy2z(cpId, x, y, &z);
    return ok != 0 && std::isfinite(z);
}

bool CrgRoadModel::evalXY2PK(int cpId, double x, double y, double& phi, double& curv) const {
    if (cpId < 0) return false;
    return crgEvalxy2pk(cpId, x, y, &phi, &curv) != 0;
}

bool CrgRoadModel::queryUV2XY(double u, double v, double& x, double& y) const {
    return evalUV2XY(m_cpId, u, v, x, y);
}

bool CrgRoadModel::queryUV2Z(double u, double v, double& z) const {
    return evalUV2Z(m_cpId, u, v, z);
}

bool CrgRoadModel::queryUV2PK(double u, double v, double& phi, double& curv) const {
    return evalUV2PK(m_cpId, u, v, phi, curv);
}

bool CrgRoadModel::queryXY2Z(double x, double y, double& z) const {
    return evalXY2Z(m_cpId, x, y, z);
}

bool CrgRoadModel::queryXY2UV(double x, double y, double& u, double& v) const {
    return evalXY2UV(m_cpId, x, y, u, v);
}

bool CrgRoadModel::pickSurface(double rayOriginX, double rayOriginY, double rayOriginZ,
                               double rayDirX, double rayDirY, double rayDirZ,
                               double zExaggeration,
                               double& outX, double& outY, double& outZ,
                               double& outU, double& outV) const {
    if (!isLoaded() || m_mesh.indices.empty()) return false;

    double bestT = std::numeric_limits<double>::max();
    bool hit = false;
    double bestU = 0.0, bestV = 0.0;
    double bestPx = 0.0, bestPy = 0.0, bestPz = 0.0;

    const auto& verts = m_mesh.vertices;
    const auto& idx = m_mesh.indices;

    for (const auto& chunk : m_mesh.chunks) {
        double cMinZ = chunk.minZ * zExaggeration - 1e-4;
        double cMaxZ = chunk.maxZ * zExaggeration + 1e-4;
        if (!intersectRayAABB(rayOriginX, rayOriginY, rayOriginZ,
                              rayDirX, rayDirY, rayDirZ,
                              chunk.minX - 1e-4, chunk.minY - 1e-4, cMinZ,
                              chunk.maxX + 1e-4, chunk.maxY + 1e-4, cMaxZ,
                              bestT)) {
            continue;
        }

        const size_t endK = static_cast<size_t>(chunk.indexStart) + chunk.indexCount;
        for (size_t k = chunk.indexStart; k + 2 < endK; k += 3) {
            const RoadVertex& v0 = verts[idx[k]];
            const RoadVertex& v1 = verts[idx[k + 1]];
            const RoadVertex& v2 = verts[idx[k + 2]];

            double p0x = v0.px, p0y = v0.py, p0z = v0.pz * zExaggeration;
            double p1x = v1.px, p1y = v1.py, p1z = v1.pz * zExaggeration;
            double p2x = v2.px, p2y = v2.py, p2z = v2.pz * zExaggeration;

            double e1x = p1x - p0x, e1y = p1y - p0y, e1z = p1z - p0z;
            double e2x = p2x - p0x, e2y = p2y - p0y, e2z = p2z - p0z;

            double hx = rayDirY * e2z - rayDirZ * e2y;
            double hy = rayDirZ * e2x - rayDirX * e2z;
            double hz = rayDirX * e2y - rayDirY * e2x;

            double a = e1x * hx + e1y * hy + e1z * hz;
            if (std::abs(a) < 1e-10) continue;

            double f = 1.0 / a;
            double sx = rayOriginX - p0x;
            double sy = rayOriginY - p0y;
            double sz = rayOriginZ - p0z;

            double bu = f * (sx * hx + sy * hy + sz * hz);
            if (bu < 0.0 || bu > 1.0) continue;

            double qx = sy * e1z - sz * e1y;
            double qy = sz * e1x - sx * e1z;
            double qz = sx * e1y - sy * e1x;

            double bv = f * (rayDirX * qx + rayDirY * qy + rayDirZ * qz);
            if (bv < 0.0 || bu + bv > 1.0) continue;

            double t = f * (e2x * qx + e2y * qy + e2z * qz);
            if (t > 1e-4 && t < bestT) {
                bestT = t;
                hit = true;
                double bw = 1.0 - bu - bv;
                bestU = bw * v0.u + bu * v1.u + bv * v2.u;
                bestV = bw * v0.v + bu * v1.v + bv * v2.v;
                bestPx = bw * v0.px + bu * v1.px + bv * v2.px;
                bestPy = bw * v0.py + bu * v1.py + bv * v2.py;
                bestPz = bw * v0.pz + bu * v1.pz + bv * v2.pz;
            }
        }
    }

    if (!hit) return false;

    double exactX = bestPx + m_info.originX;
    double exactY = bestPy + m_info.originY;
    double exactZ = bestPz + m_info.originZ;
    queryUV2XY(bestU, bestV, exactX, exactY);
    queryUV2Z(bestU, bestV, exactZ);

    outU = bestU;
    outV = bestV;
    outX = exactX;
    outY = exactY;
    outZ = exactZ;
    return true;
}
