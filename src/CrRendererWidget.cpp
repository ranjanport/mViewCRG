#include "CrRendererWidget.h"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLShaderProgram>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr float kPiF = 3.14159265358979323846f;
constexpr double kPiD = 3.14159265358979323846;

const char* kRoadVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
layout(location = 3) in float aZRel;
layout(location = 4) in float aValid;

uniform mat4 uMVP;
uniform float uZExag;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;
out float vZRaw;
out float vZRel;

void main() {
    vec3 p = vec3(aPos.x, aPos.y, aPos.z * uZExag);
    vWorldPos = p;
    vNormal = normalize(vec3(aNormal.x, aNormal.y, aNormal.z / max(uZExag, 0.001)));
    vUV = aUV;
    vZRaw = aPos.z;
    vZRel = aZRel;
    gl_Position = uMVP * vec4(p, 1.0);
}
)GLSL";

const char* kRoadFragmentShader = R"GLSL(
#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in float vZRaw;
in float vZRel;

uniform int uColorMode;
uniform float uZSpan;
uniform float uZRelMin;
uniform float uZRelMax;
uniform float uVMin;
uniform float uVMax;
uniform int uShowGrid;
uniform int uWireframePass;
uniform vec3 uCamPos;

out vec4 FragColor;

// Smooth turbo-inspired scientific colormap
vec3 turboColormap(float t) {
    t = clamp(t, 0.0, 1.0);
    const vec3 c0 = vec3(0.18995, 0.07176, 0.23217);
    const vec3 c1 = vec3(0.11730, 0.50600, 0.87600);
    const vec3 c2 = vec3(0.20000, 0.84000, 0.48000);
    const vec3 c3 = vec3(0.95000, 0.78000, 0.16000);
    const vec3 c4 = vec3(0.76000, 0.14000, 0.08000);
    if (t < 0.25) return mix(c0, c1, t / 0.25);
    if (t < 0.50) return mix(c1, c2, (t - 0.25) / 0.25);
    if (t < 0.75) return mix(c2, c3, (t - 0.50) / 0.25);
    return mix(c3, c4, (t - 0.75) / 0.25);
}

// Diverging blue -> neutral -> red for local roughness
vec3 divergingColormap(float t) {
    t = clamp(t, 0.0, 1.0);
    vec3 low  = vec3(0.12, 0.42, 0.88);
    vec3 mid  = vec3(0.86, 0.88, 0.90);
    vec3 high = vec3(0.90, 0.22, 0.16);
    if (t < 0.5) return mix(low, mid, t * 2.0);
    return mix(mid, high, (t - 0.5) * 2.0);
}

void main() {
    if (uWireframePass == 1) {
        FragColor = vec4(0.12, 0.15, 0.18, 0.55);
        return;
    }
    if (uWireframePass == 2) {
        FragColor = vec4(0.18, 0.88, 0.98, 0.58);
        return;
    }

    vec3 N = normalize(vNormal);
    vec3 L = normalize(vec3(0.45, 0.35, 0.82));
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);

    float diff = max(dot(N, L), 0.0);
    float hemi = 0.5 + 0.5 * N.z;
    float spec = pow(max(dot(N, H), 0.0), 32.0);

    vec3 baseColor = vec3(0.5);
    if (uColorMode == 0) {
        // Elevation Z
        float t = vZRaw / max(uZSpan, 0.005);
        baseColor = turboColormap(t);
    } else if (uColorMode == 1) {
        // Local Roughness (z - z_refline)
        float t = (vZRel - uZRelMin) / max(uZRelMax - uZRelMin, 0.002);
        baseColor = divergingColormap(t);
    } else if (uColorMode == 2) {
        // Asphalt with road markings
        float tRough = clamp((vZRel - uZRelMin) / max(uZRelMax - uZRelMin, 0.002), 0.0, 1.0);
        baseColor = mix(vec3(0.16, 0.17, 0.19), vec3(0.26, 0.27, 0.30), tRough);

        // Road edge white stripes
        float edgeDist = min(abs(vUV.y - uVMin), abs(vUV.y - uVMax));
        if (edgeDist < 0.08) {
            baseColor = vec3(0.88, 0.89, 0.90);
        }
        // Dashed yellow centerline near v = 0
        if (abs(vUV.y) < 0.05 && fract(vUV.x / 6.0) < 0.45) {
            baseColor = vec3(0.95, 0.78, 0.15);
        }
    } else {
        // Slope / Surface Tilt
        float tilt = clamp((1.0 - N.z) * 12.0, 0.0, 1.0);
        baseColor = turboColormap(tilt);
    }

    // Subtle (u, v) coordinate grid lines on surface
    if (uShowGrid == 1) {
        float gu = abs(fract(vUV.x - 0.5) - 0.5) / max(fwidth(vUV.x), 0.0001);
        float gv = abs(fract(vUV.y - 0.5) - 0.5) / max(fwidth(vUV.y), 0.0001);
        float line1m = 1.0 - min(min(gu, gv), 1.0);

        float gu5 = abs(fract(vUV.x * 0.2 - 0.5) - 0.5) / max(fwidth(vUV.x * 0.2), 0.0001);
        float gv5 = abs(fract(vUV.y * 0.2 - 0.5) - 0.5) / max(fwidth(vUV.y * 0.2), 0.0001);
        float line5m = 1.0 - min(min(gu5, gv5), 1.0);

        baseColor = mix(baseColor, vec3(0.08, 0.09, 0.11), line1m * 0.18);
        baseColor = mix(baseColor, vec3(0.05, 0.05, 0.06), line5m * 0.32);
    }

    vec3 ambient = baseColor * mix(0.28, 0.46, hemi);
    vec3 diffuse = baseColor * diff * 0.72;
    vec3 specular = vec3(0.18) * spec * (uColorMode == 2 ? 0.5 : 0.8);
    FragColor = vec4(ambient + diffuse + specular, 1.0);
}
)GLSL";

const char* kSolidVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
layout(location = 3) in float aTint;

uniform mat4 uVP;
uniform mat4 uModel;
uniform vec3 uTintColor;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    vColor = mix(aColor, aColor * uTintColor, aTint);
    gl_Position = uVP * wp;
}
)GLSL";

const char* kSolidFragmentShader = R"GLSL(
#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;

uniform vec3 uCamPos;

out vec4 FragColor;

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(vec3(0.45, 0.35, 0.82));
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);

    float diff = max(dot(N, L), 0.0);
    float hemi = 0.5 + 0.5 * N.z;
    float spec = pow(max(dot(N, H), 0.0), 40.0);

    vec3 col = vColor * (mix(0.32, 0.52, hemi) + 0.72 * diff) + vec3(0.25) * spec;
    FragColor = vec4(col, 1.0);
}
)GLSL";

const char* kLineVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;

uniform mat4 uMVP;
uniform float uZExag;
uniform float uZBias;

out vec4 vColor;

void main() {
    vec3 p = vec3(aPos.x, aPos.y, aPos.z * uZExag + uZBias);
    vColor = aColor;
    gl_Position = uMVP * vec4(p, 1.0);
}
)GLSL";

const char* kLineFragmentShader = R"GLSL(
#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main() {
    FragColor = vColor;
}
)GLSL";

void appendArrow(std::vector<LineVertex>& out,
                 float x, float y, float z,
                 double phiRad, float length, float headSize,
                 float r, float g, float b, float a) {
    float dx = static_cast<float>(std::cos(phiRad));
    float dy = static_cast<float>(std::sin(phiRad));
    float lx = -dy;
    float ly = dx;

    float tipX = x + dx * length;
    float tipY = y + dy * length;

    // Shaft
    out.push_back({x, y, z, r, g, b, a});
    out.push_back({tipX, tipY, z, r, g, b, a});

    // Arrowhead
    float backX = tipX - dx * headSize;
    float backY = tipY - dy * headSize;
    float wing = headSize * 0.45f;
    out.push_back({tipX, tipY, z, r, g, b, a});
    out.push_back({backX + lx * wing, backY + ly * wing, z, r, g, b, a});
    out.push_back({tipX, tipY, z, r, g, b, a});
    out.push_back({backX - lx * wing, backY - ly * wing, z, r, g, b, a});

    // Vertical post at base
    out.push_back({x, y, z, r, g, b, a});
    out.push_back({x, y, z + 1.4f, r, g, b, a});
}
} // namespace

CrRendererWidget::CrRendererWidget(QWidget* parent)
    : QOpenGLWidget(parent) {
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);

    m_elapsedTimer.start();
    m_lastNs = m_elapsedTimer.nsecsElapsed();

    connect(&m_frameTimer, &QTimer::timeout, this, &CrRendererWidget::onFrameTick);
    m_frameTimer.start(16); // ~60 Hz
}

CrRendererWidget::~CrRendererWidget() {
    if (!m_glInitialized) return;
    makeCurrent();
    delete m_roadShader;
    delete m_solidShader;
    delete m_lineShader;

    if (m_roadVao) glDeleteVertexArrays(1, &m_roadVao);
    if (m_roadVbo) glDeleteBuffers(1, &m_roadVbo);
    if (m_roadEbo) glDeleteBuffers(1, &m_roadEbo);

    if (m_refLineVao) glDeleteVertexArrays(1, &m_refLineVao);
    if (m_refLineVbo) glDeleteBuffers(1, &m_refLineVbo);

    if (m_borderVao) glDeleteVertexArrays(1, &m_borderVao);
    if (m_borderVbo) glDeleteBuffers(1, &m_borderVbo);

    if (m_cmpRoadVao) glDeleteVertexArrays(1, &m_cmpRoadVao);
    if (m_cmpRoadVbo) glDeleteBuffers(1, &m_cmpRoadVbo);
    if (m_cmpRoadEbo) glDeleteBuffers(1, &m_cmpRoadEbo);

    if (m_cmpRefLineVao) glDeleteVertexArrays(1, &m_cmpRefLineVao);
    if (m_cmpRefLineVbo) glDeleteBuffers(1, &m_cmpRefLineVbo);

    if (m_cmpBorderVao) glDeleteVertexArrays(1, &m_cmpBorderVao);
    if (m_cmpBorderVbo) glDeleteBuffers(1, &m_cmpBorderVbo);

    if (m_worldGridVao) glDeleteVertexArrays(1, &m_worldGridVao);
    if (m_worldGridVbo) glDeleteBuffers(1, &m_worldGridVbo);

    if (m_dynLineVao) glDeleteVertexArrays(1, &m_dynLineVao);
    if (m_dynLineVbo) glDeleteBuffers(1, &m_dynLineVbo);

    destroyGpuMesh(m_carBodyMesh);
    destroyGpuMesh(m_carWheelMesh);
    destroyGpuMesh(m_bikeFrameMesh);
    destroyGpuMesh(m_bikeForkMesh);
    destroyGpuMesh(m_bikeWheelMesh);
    destroyGpuMesh(m_ballMesh);
    destroyGpuMesh(m_markerSphereMesh);
    doneCurrent();
}

void CrRendererWidget::setRoadModel(CrgRoadModel* road) {
    m_road = road;
    m_hasHoverHit = false;
    m_chaseInitialized = false;
    if (m_glInitialized) {
        uploadRoadMesh();
        fitRoadInView();
    } else {
        m_pendingRoadUpload = true;
    }
}

void CrRendererWidget::setSimulation(Simulation* sim) {
    m_sim = sim;
    m_chaseInitialized = false;
}

void CrRendererWidget::setColorMode(RoadColorMode mode) {
    m_colorMode = mode;
    update();
}

void CrRendererWidget::setCameraMode(CameraMode mode) {
    m_cameraMode = mode;
    m_chaseInitialized = false;
    emit cameraModeChanged(mode);
    update();
}

void CrRendererWidget::setZExaggeration(float zExag) {
    m_zExaggeration = std::clamp(zExag, 1.0f, 50.0f);
    update();
}

void CrRendererWidget::setWireframe(bool enabled) {
    m_wireframe = enabled;
    update();
}

void CrRendererWidget::setShowGrid(bool enabled) {
    m_showGrid = enabled;
    update();
}

void CrRendererWidget::setShowRefLine(bool enabled) {
    m_showRefLine = enabled;
    update();
}

void CrRendererWidget::setShowContactMarkers(bool enabled) {
    m_showContactMarkers = enabled;
    update();
}

void CrRendererWidget::setShowCompareOverlay(bool enabled) {
    m_showCompareOverlay = enabled;
    update();
}

void CrRendererWidget::setClickToSpawn(bool enabled, SimObjectType spawnType) {
    m_clickToSpawn = enabled;
    m_spawnType = spawnType;
    setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

void CrRendererWidget::setRenderLoopActive(bool active) {
    if (active) {
        m_lastNs = m_elapsedTimer.nsecsElapsed();
        if (!m_frameTimer.isActive()) {
            m_frameTimer.start(16);
        }
    } else {
        m_manualInput = ManualControlInput{};
        m_mouseButtons = Qt::NoButton;
        if (m_frameTimer.isActive()) {
            m_frameTimer.stop();
        }
    }
}

void CrRendererWidget::fitRoadInView() {
    if (!m_road || !m_road->isLoaded()) return;
    const auto& info = m_road->info();

    double minX = info.minX - info.originX;
    double maxX = info.maxX - info.originX;
    double minY = info.minY - info.originY;
    double maxY = info.maxY - info.originY;
    double minZ = info.minZ - info.originZ;
    double maxZ = info.maxZ - info.originZ;

    if (m_showCompareOverlay && m_road->hasCompare()) {
        for (const auto& v : m_road->compareMesh().vertices) {
            if (v.valid > 0.5f) {
                minX = std::min<double>(minX, v.px);
                maxX = std::max<double>(maxX, v.px);
                minY = std::min<double>(minY, v.py);
                maxY = std::max<double>(maxY, v.py);
                minZ = std::min<double>(minZ, v.pz);
                maxZ = std::max<double>(maxZ, v.pz);
            }
        }
    }

    float cx = static_cast<float>(0.5 * (minX + maxX));
    float cy = static_cast<float>(0.5 * (minY + maxY));
    float cz = static_cast<float>(0.5 * (minZ + maxZ) * m_zExaggeration);
    float dx = static_cast<float>(maxX - minX);
    float dy = static_cast<float>(maxY - minY);
    float dz = static_cast<float>((maxZ - minZ) * m_zExaggeration);
    float diag = std::sqrt(dx * dx + dy * dy + dz * dz);

    m_camTarget = QVector3D(cx, cy, cz);
    m_camDistance = std::clamp(diag * 0.90f, 4.0f, 5000.0f);
    m_camYawDeg = -45.0f;
    m_camPitchDeg = 32.0f;
    m_cameraMode = CameraMode::Orbit;
    emit cameraModeChanged(m_cameraMode);
    update();
}

void CrRendererWidget::focusOnWorldOrigin() {
    if (!m_road || !m_road->isLoaded()) {
        m_camTarget = QVector3D(0.0f, 0.0f, 0.0f);
    } else {
        const auto& info = m_road->info();
        m_camTarget = QVector3D(
            static_cast<float>(-info.originX),
            static_cast<float>(-info.originY),
            static_cast<float>((info.startZ - info.originZ) * m_zExaggeration));
    }
    m_camDistance = 28.0f;
    m_camYawDeg = -60.0f;
    m_camPitchDeg = 28.0f;
    m_cameraMode = CameraMode::Orbit;
    emit cameraModeChanged(m_cameraMode);
    update();
}

void CrRendererWidget::focusOnActiveObject() {
    if (!m_road || !m_road->isLoaded() || !m_sim) return;
    const SimObject* obj = m_sim->activeObject();
    if (!obj) return;
    const auto& info = m_road->info();

    float ox = static_cast<float>(obj->x - info.originX);
    float oy = static_cast<float>(obj->y - info.originY);
    float oz = static_cast<float>((obj->roadGroundZ - info.originZ) * m_zExaggeration + (obj->z - obj->roadGroundZ));
    m_camTarget = QVector3D(ox, oy, oz);
    m_camDistance = std::min(m_camDistance, static_cast<float>(10.0 * obj->scale));
    if (m_cameraMode == CameraMode::TopDown) {
        m_cameraMode = CameraMode::Orbit;
        emit cameraModeChanged(m_cameraMode);
    }
    update();
}

void CrRendererWidget::initializeGL() {
    initializeOpenGLFunctions();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.09f, 0.11f, 0.14f, 1.0f);

    initShaders();
    initPrimitiveMeshes();
    initGroundGrid();

    glGenVertexArrays(1, &m_roadVao);
    glGenBuffers(1, &m_roadVbo);
    glGenBuffers(1, &m_roadEbo);

    glGenVertexArrays(1, &m_refLineVao);
    glGenBuffers(1, &m_refLineVbo);

    glGenVertexArrays(1, &m_borderVao);
    glGenBuffers(1, &m_borderVbo);

    glGenVertexArrays(1, &m_cmpRoadVao);
    glGenBuffers(1, &m_cmpRoadVbo);
    glGenBuffers(1, &m_cmpRoadEbo);

    glGenVertexArrays(1, &m_cmpRefLineVao);
    glGenBuffers(1, &m_cmpRefLineVbo);

    glGenVertexArrays(1, &m_cmpBorderVao);
    glGenBuffers(1, &m_cmpBorderVbo);

    glGenVertexArrays(1, &m_dynLineVao);
    glGenBuffers(1, &m_dynLineVbo);

    m_glInitialized = true;
    if (m_pendingRoadUpload || (m_road && m_road->isLoaded())) {
        m_pendingRoadUpload = false;
        uploadRoadMesh();
        fitRoadInView();
    }
}

void CrRendererWidget::initShaders() {
    m_roadShader = new QOpenGLShaderProgram(this);
    if (!m_roadShader->addShaderFromSourceCode(QOpenGLShader::Vertex, kRoadVertexShader) ||
        !m_roadShader->addShaderFromSourceCode(QOpenGLShader::Fragment, kRoadFragmentShader) ||
        !m_roadShader->link()) {
        qWarning("Road shader error: %s", qPrintable(m_roadShader->log()));
    }

    m_solidShader = new QOpenGLShaderProgram(this);
    if (!m_solidShader->addShaderFromSourceCode(QOpenGLShader::Vertex, kSolidVertexShader) ||
        !m_solidShader->addShaderFromSourceCode(QOpenGLShader::Fragment, kSolidFragmentShader) ||
        !m_solidShader->link()) {
        qWarning("Solid shader error: %s", qPrintable(m_solidShader->log()));
    }

    m_lineShader = new QOpenGLShaderProgram(this);
    if (!m_lineShader->addShaderFromSourceCode(QOpenGLShader::Vertex, kLineVertexShader) ||
        !m_lineShader->addShaderFromSourceCode(QOpenGLShader::Fragment, kLineFragmentShader) ||
        !m_lineShader->link()) {
        qWarning("Line shader error: %s", qPrintable(m_lineShader->log()));
    }
}

void CrRendererWidget::uploadSolidMesh(GpuMesh& target, const SolidMeshData& data) {
    glGenVertexArrays(1, &target.vao);
    glGenBuffers(1, &target.vbo);
    glGenBuffers(1, &target.ebo);

    glBindVertexArray(target.vao);
    glBindBuffer(GL_ARRAY_BUFFER, target.vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(data.vertices.size() * sizeof(SolidVertex)),
                 data.vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, target.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(data.indices.size() * sizeof(uint32_t)),
                 data.indices.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(SolidVertex),
                          reinterpret_cast<void*>(offsetof(SolidVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(SolidVertex),
                          reinterpret_cast<void*>(offsetof(SolidVertex, nx)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(SolidVertex),
                          reinterpret_cast<void*>(offsetof(SolidVertex, r)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(SolidVertex),
                          reinterpret_cast<void*>(offsetof(SolidVertex, tint)));

    glBindVertexArray(0);
    target.indexCount = static_cast<uint32_t>(data.indices.size());
}

void CrRendererWidget::destroyGpuMesh(GpuMesh& m) {
    if (m.vao) glDeleteVertexArrays(1, &m.vao);
    if (m.vbo) glDeleteBuffers(1, &m.vbo);
    if (m.ebo) glDeleteBuffers(1, &m.ebo);
    m = GpuMesh{};
}

void CrRendererWidget::initPrimitiveMeshes() {
    uploadSolidMesh(m_carBodyMesh, MeshPrimitives::buildSmallCarChassis());
    uploadSolidMesh(m_carWheelMesh, MeshPrimitives::buildCarWheel());
    uploadSolidMesh(m_bikeFrameMesh, MeshPrimitives::buildBikeFrame());
    uploadSolidMesh(m_bikeForkMesh, MeshPrimitives::buildBikeFork());
    uploadSolidMesh(m_bikeWheelMesh, MeshPrimitives::buildBikeWheel());
    uploadSolidMesh(m_ballMesh, MeshPrimitives::buildProbeBall());
    uploadSolidMesh(m_markerSphereMesh, MeshPrimitives::buildContactMarkerSphere());
}

void CrRendererWidget::initGroundGrid() {
    std::vector<LineVertex> lines;
    const int halfExtent = 400;
    for (int i = -halfExtent; i <= halfExtent; i += 10) {
        float c = static_cast<float>(i);
        bool major = (i % 50 == 0);
        bool isAxis = (i == 0);
        float a = isAxis ? 0.45f : (major ? 0.22f : 0.10f);
        float r = 0.45f, g = 0.50f, b = 0.58f;
        lines.push_back({-halfExtent * 1.0f, c, -0.02f, r, g, b, a});
        lines.push_back({ halfExtent * 1.0f, c, -0.02f, r, g, b, a});
        lines.push_back({c, -halfExtent * 1.0f, -0.02f, r, g, b, a});
        lines.push_back({c,  halfExtent * 1.0f, -0.02f, r, g, b, a});
    }

    // Long +X (Red) / -X (Dark Rose) and +Y (Green) / +Z (Blue) axes at Grid (0,0,0)
    lines.push_back({0.0f, 0.0f, 0.02f, 0.98f, 0.25f, 0.25f, 0.95f});
    lines.push_back({12.0f, 0.0f, 0.02f, 0.98f, 0.25f, 0.25f, 0.95f});
    lines.push_back({0.0f, 0.0f, 0.02f, 0.60f, 0.25f, 0.35f, 0.55f});
    lines.push_back({-12.0f, 0.0f, 0.02f, 0.60f, 0.25f, 0.35f, 0.55f});

    lines.push_back({0.0f, 0.0f, 0.02f, 0.25f, 0.95f, 0.35f, 0.95f});
    lines.push_back({0.0f, 12.0f, 0.02f, 0.25f, 0.95f, 0.35f, 0.95f});

    lines.push_back({0.0f, 0.0f, 0.02f, 0.30f, 0.60f, 0.98f, 0.95f});
    lines.push_back({0.0f, 0.0f, 6.02f, 0.30f, 0.60f, 0.98f, 0.95f});

    glGenVertexArrays(1, &m_worldGridVao);
    glGenBuffers(1, &m_worldGridVbo);
    glBindVertexArray(m_worldGridVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_worldGridVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(lines.size() * sizeof(LineVertex)),
                 lines.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glBindVertexArray(0);
    m_worldGridCount = static_cast<uint32_t>(lines.size());
}

void CrRendererWidget::uploadRoadMesh() {
    if (!m_glInitialized) {
        m_pendingRoadUpload = true;
        return;
    }

    makeCurrent();

    if (!m_road || !m_road->isLoaded()) {
        m_roadIndexCount = 0;
        m_refLineCount = 0;
        m_borderCount = 0;
        m_cmpRoadIndexCount = 0;
        m_cmpRefLineCount = 0;
        m_cmpBorderCount = 0;
        doneCurrent();
        update();
        return;
    }

    const auto& mesh = m_road->mesh();

    glBindVertexArray(m_roadVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_roadVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.vertices.size() * sizeof(RoadVertex)),
                 mesh.vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_roadEbo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(uint32_t)),
                 mesh.indices.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, nx)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, u)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, zRel)));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, valid)));
    glBindVertexArray(0);
    m_roadIndexCount = static_cast<uint32_t>(mesh.indices.size());

    // Reference line
    glBindVertexArray(m_refLineVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_refLineVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.refLine.size() * sizeof(LineVertex)),
                 mesh.refLine.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glBindVertexArray(0);
    m_refLineCount = static_cast<uint32_t>(mesh.refLine.size());

    // Start/end borders
    glBindVertexArray(m_borderVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_borderVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.borderLines.size() * sizeof(LineVertex)),
                 mesh.borderLines.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glBindVertexArray(0);
    m_borderCount = static_cast<uint32_t>(mesh.borderLines.size());

    doneCurrent();
    uploadCompareMesh();
}

void CrRendererWidget::uploadCompareMesh() {
    if (!m_glInitialized) return;
    makeCurrent();

    if (!m_road || !m_road->isLoaded() || !m_road->hasCompare()) {
        m_cmpRoadIndexCount = 0;
        m_cmpRefLineCount = 0;
        m_cmpBorderCount = 0;
        doneCurrent();
        update();
        return;
    }

    const auto& cmp = m_road->compareMesh();

    glBindVertexArray(m_cmpRoadVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_cmpRoadVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(cmp.vertices.size() * sizeof(RoadVertex)),
                 cmp.vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_cmpRoadEbo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(cmp.indices.size() * sizeof(uint32_t)),
                 cmp.indices.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, nx)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, u)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, zRel)));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, sizeof(RoadVertex),
                          reinterpret_cast<void*>(offsetof(RoadVertex, valid)));
    glBindVertexArray(0);
    m_cmpRoadIndexCount = static_cast<uint32_t>(cmp.indices.size());

    // Tint comparison reference line bright magenta
    std::vector<LineVertex> cmpRef = cmp.refLine;
    for (auto& lv : cmpRef) {
        lv.r = 1.0f; lv.g = 0.25f; lv.b = 0.85f; lv.a = 0.95f;
    }
    glBindVertexArray(m_cmpRefLineVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_cmpRefLineVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(cmpRef.size() * sizeof(LineVertex)),
                 cmpRef.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glBindVertexArray(0);
    m_cmpRefLineCount = static_cast<uint32_t>(cmpRef.size());

    // Tint comparison borders bright cyan
    std::vector<LineVertex> cmpBorders = cmp.borderLines;
    for (auto& lv : cmpBorders) {
        lv.r = 0.18f; lv.g = 0.92f, lv.b = 0.98f; lv.a = 0.95f;
    }
    glBindVertexArray(m_cmpBorderVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_cmpBorderVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(cmpBorders.size() * sizeof(LineVertex)),
                 cmpBorders.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glBindVertexArray(0);
    m_cmpBorderCount = static_cast<uint32_t>(cmpBorders.size());

    doneCurrent();
    update();
}

void CrRendererWidget::resizeGL(int w, int h) {
    glViewport(0, 0, std::max(1, w), std::max(1, h));
}

QMatrix4x4 CrRendererWidget::computeProjectionMatrix() const {
    QMatrix4x4 proj;
    float aspect = static_cast<float>(std::max(1, width())) / static_cast<float>(std::max(1, height()));
    float farPlane = std::max(4000.0f, m_camDistance * 12.0f);
    proj.perspective(45.0f, aspect, 0.08f, farPlane);
    return proj;
}

QMatrix4x4 CrRendererWidget::computeViewMatrix() const {
    QMatrix4x4 view;
    if (m_cameraMode == CameraMode::Chase || m_cameraMode == CameraMode::WheelSide) {
        if (m_chaseInitialized) {
            view.lookAt(m_chasePos, m_chaseLook, QVector3D(0.0f, 0.0f, 1.0f));
            return view;
        }
    }

    if (m_cameraMode == CameraMode::TopDown) {
        QVector3D eye = m_camTarget + QVector3D(0.0f, -0.05f, std::max(2.0f, m_camDistance));
        view.lookAt(eye, m_camTarget, QVector3D(0.0f, 1.0f, 0.0f));
        return view;
    }

    float yawRad = m_camYawDeg * (kPiF / 180.0f);
    float pitchRad = m_camPitchDeg * (kPiF / 180.0f);
    float cp = std::cos(pitchRad);
    QVector3D offset(
        m_camDistance * cp * std::cos(yawRad),
        m_camDistance * cp * std::sin(yawRad),
        m_camDistance * std::sin(pitchRad)
    );
    QVector3D eye = m_camTarget + offset;
    view.lookAt(eye, m_camTarget, QVector3D(0.0f, 0.0f, 1.0f));
    return view;
}

void CrRendererWidget::updateCameraFollow(double dt) {
    if (!m_road || !m_road->isLoaded() || !m_sim) return;
    const SimObject* obj = m_sim->activeObject();
    if (!obj) return;
    if (m_cameraMode != CameraMode::Chase && m_cameraMode != CameraMode::WheelSide) return;

    const auto& info = m_road->info();
    float ox = static_cast<float>(obj->x - info.originX);
    float oy = static_cast<float>(obj->y - info.originY);
    float oz = static_cast<float>((obj->roadGroundZ - info.originZ) * m_zExaggeration + (obj->z - obj->roadGroundZ));

    float fwdX = static_cast<float>(std::cos(obj->yaw));
    float fwdY = static_cast<float>(std::sin(obj->yaw));
    float leftX = -fwdY;
    float leftY = fwdX;
    float sc = static_cast<float>(obj->scale);

    QVector3D desiredPos;
    QVector3D desiredLook;

    if (m_cameraMode == CameraMode::Chase) {
        desiredPos = QVector3D(ox - fwdX * (5.2f * sc), oy - fwdY * (5.2f * sc), oz + 2.1f * sc);
        desiredLook = QVector3D(ox + fwdX * (2.2f * sc), oy + fwdY * (2.2f * sc), oz + 0.35f * sc);
    } else {
        desiredPos = QVector3D(ox - leftX * (2.6f * sc) + fwdX * (0.35f * sc),
                               oy - leftY * (2.6f * sc) + fwdY * (0.35f * sc),
                               oz + 0.45f * sc);
        desiredLook = QVector3D(ox, oy, oz + 0.05f * sc);
    }

    if (!m_chaseInitialized) {
        m_chasePos = desiredPos;
        m_chaseLook = desiredLook;
        m_chaseInitialized = true;
    } else {
        float alpha = 1.0f - std::exp(-static_cast<float>(dt) * 10.0f);
        m_chasePos += (desiredPos - m_chasePos) * alpha;
        m_chaseLook += (desiredLook - m_chaseLook) * alpha;
    }
}

void CrRendererWidget::onFrameTick() {
    qint64 nowNs = m_elapsedTimer.nsecsElapsed();
    double dt = static_cast<double>(nowNs - m_lastNs) * 1e-9;
    m_lastNs = nowNs;
    dt = std::clamp(dt, 0.0, 0.05);

    if (m_sim && m_road && m_road->isLoaded()) {
        m_sim->step(dt, m_manualInput);
        updateCameraFollow(dt);
        emit simulationUpdated();
    }
    update();
}

void CrRendererWidget::paintGL() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    QMatrix4x4 proj = computeProjectionMatrix();
    QMatrix4x4 view = computeViewMatrix();
    QMatrix4x4 vp = proj * view;

    drawLines(vp);
    drawRoad();
    drawCompareRoad();
    drawSimulationObjects(vp);
}

void CrRendererWidget::drawRoad() {
    if (!m_road || !m_road->isLoaded() || m_roadIndexCount == 0) return;

    const auto& info = m_road->info();
    QMatrix4x4 proj = computeProjectionMatrix();
    QMatrix4x4 view = computeViewMatrix();
    QMatrix4x4 mvp = proj * view;

    QVector3D camPos;
    if ((m_cameraMode == CameraMode::Chase || m_cameraMode == CameraMode::WheelSide) && m_chaseInitialized) {
        camPos = m_chasePos;
    } else {
        QMatrix4x4 invView = view.inverted();
        camPos = invView.column(3).toVector3D();
    }

    m_roadShader->bind();
    m_roadShader->setUniformValue("uMVP", mvp);
    m_roadShader->setUniformValue("uZExag", m_zExaggeration);
    m_roadShader->setUniformValue("uColorMode", static_cast<int>(m_colorMode));
    m_roadShader->setUniformValue("uZSpan", static_cast<float>(std::max(0.01, info.maxZ - info.minZ)));
    m_roadShader->setUniformValue("uZRelMin", static_cast<float>(info.zRelMin));
    m_roadShader->setUniformValue("uZRelMax", static_cast<float>(info.zRelMax));
    m_roadShader->setUniformValue("uVMin", static_cast<float>(info.vMin));
    m_roadShader->setUniformValue("uVMax", static_cast<float>(info.vMax));
    m_roadShader->setUniformValue("uShowGrid", m_showGrid ? 1 : 0);
    m_roadShader->setUniformValue("uCamPos", camPos);

    glBindVertexArray(m_roadVao);

    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    m_roadShader->setUniformValue("uWireframePass", 0);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_roadIndexCount), GL_UNSIGNED_INT, nullptr);
    glDisable(GL_POLYGON_OFFSET_FILL);

    if (m_wireframe) {
        m_roadShader->setUniformValue("uWireframePass", 1);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glLineWidth(1.0f);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_roadIndexCount), GL_UNSIGNED_INT, nullptr);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    glBindVertexArray(0);
    m_roadShader->release();
}

void CrRendererWidget::drawCompareRoad() {
    if (!m_showCompareOverlay || !m_road || !m_road->isLoaded() || !m_road->hasCompare() || m_cmpRoadIndexCount == 0) {
        return;
    }

    QMatrix4x4 proj = computeProjectionMatrix();
    QMatrix4x4 view = computeViewMatrix();
    QMatrix4x4 mvp = proj * view;

    m_roadShader->bind();
    m_roadShader->setUniformValue("uMVP", mvp);
    m_roadShader->setUniformValue("uZExag", m_zExaggeration);
    m_roadShader->setUniformValue("uWireframePass", 2);

    glBindVertexArray(m_cmpRoadVao);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    glLineWidth(1.25f);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_cmpRoadIndexCount), GL_UNSIGNED_INT, nullptr);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glBindVertexArray(0);

    m_roadShader->release();
}

void CrRendererWidget::drawLines(const QMatrix4x4& mvp) {
    m_lineShader->bind();
    m_lineShader->setUniformValue("uMVP", mvp);

    // Ground grid anchored at true world (0,0,0) for local CRGs (or scene center for huge UTM coords)
    if (m_showGrid && m_worldGridCount > 0) {
        QMatrix4x4 gridMVP = mvp;
        if (m_road && m_road->isLoaded()) {
            const auto& info = m_road->info();
            if (std::abs(info.originX) < 1e-3 && std::abs(info.originY) < 1e-3) {
                gridMVP.translate(static_cast<float>(-info.originX),
                                  static_cast<float>(-info.originY),
                                  static_cast<float>(-info.originZ));
            }
        }
        m_lineShader->setUniformValue("uMVP", gridMVP);
        m_lineShader->setUniformValue("uZExag", 1.0f);
        m_lineShader->setUniformValue("uZBias", 0.0f);
        glLineWidth(1.2f);
        glBindVertexArray(m_worldGridVao);
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(m_worldGridCount));
        glBindVertexArray(0);
        m_lineShader->setUniformValue("uMVP", mvp);
    }

    // CRG reference line, borders & direction arrows
    if (m_road && m_road->isLoaded() && m_showRefLine) {
        const auto& info = m_road->info();
        m_lineShader->setUniformValue("uZExag", m_zExaggeration);
        m_lineShader->setUniformValue("uZBias", 0.02f);

        if (m_refLineCount > 1) {
            glLineWidth(2.6f);
            glBindVertexArray(m_refLineVao);
            glDrawArrays(GL_LINE_STRIP, 0, static_cast<GLsizei>(m_refLineCount));
            glBindVertexArray(0);
        }
        if (m_borderCount > 1) {
            glLineWidth(3.0f);
            glBindVertexArray(m_borderVao);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(m_borderCount));
            glBindVertexArray(0);
        }

        // Start (Green) and End (Red) directional arrows on primary road
        std::vector<LineVertex> arrows;
        appendArrow(arrows,
                    static_cast<float>(info.startX - info.originX),
                    static_cast<float>(info.startY - info.originY),
                    static_cast<float>(info.startZ - info.originZ),
                    info.startPhi, 7.0f, 1.8f,
                    0.20f, 0.98f, 0.42f, 1.0f);
        appendArrow(arrows,
                    static_cast<float>(info.endX - info.originX),
                    static_cast<float>(info.endY - info.originY),
                    static_cast<float>(info.endZ - info.originZ),
                    info.endPhi, 7.0f, 1.8f,
                    0.98f, 0.25f, 0.25f, 1.0f);

        // Comparison / Ghost overlay reference line, borders & arrows
        if (m_showCompareOverlay && m_road->hasCompare()) {
            if (m_cmpRefLineCount > 1) {
                glLineWidth(2.4f);
                glBindVertexArray(m_cmpRefLineVao);
                glDrawArrays(GL_LINE_STRIP, 0, static_cast<GLsizei>(m_cmpRefLineCount));
                glBindVertexArray(0);
            }
            if (m_cmpBorderCount > 1) {
                glLineWidth(2.6f);
                glBindVertexArray(m_cmpBorderVao);
                glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(m_cmpBorderCount));
                glBindVertexArray(0);
            }

            const auto& st = m_road->compareStats();
            appendArrow(arrows,
                        static_cast<float>(st.otherStartX - info.originX),
                        static_cast<float>(st.otherStartY - info.originY),
                        static_cast<float>(info.startZ - info.originZ),
                        st.otherStartPhi, 6.5f, 1.6f,
                        0.18f, 0.92f, 0.98f, 1.0f);
            appendArrow(arrows,
                        static_cast<float>(st.otherEndX - info.originX),
                        static_cast<float>(st.otherEndY - info.originY),
                        static_cast<float>(info.endZ - info.originZ),
                        st.otherEndPhi, 6.5f, 1.6f,
                        1.0f, 0.45f, 0.85f, 1.0f);
        }

        if (!arrows.empty()) {
            m_lineShader->setUniformValue("uZExag", m_zExaggeration);
            m_lineShader->setUniformValue("uZBias", 0.04f);
            drawDynamicLines(mvp, arrows, GL_LINES, 3.0f);
        }
    }

    // Hover spawn/inspect reticle
    if (m_road && m_road->isLoaded() && m_hasHoverHit) {
        const auto& info = m_road->info();
        float hx = static_cast<float>(m_hoverX - info.originX);
        float hy = static_cast<float>(m_hoverY - info.originY);
        float hz = static_cast<float>(m_hoverZ - info.originZ);
        float s = 0.45f;
        float r = m_clickToSpawn ? 0.25f : 0.95f;
        float g = m_clickToSpawn ? 0.95f : 0.95f;
        float b = m_clickToSpawn ? 0.45f : 0.95f;
        std::vector<LineVertex> ret = {
            {hx - s, hy, hz, r, g, b, 0.95f}, {hx + s, hy, hz, r, g, b, 0.95f},
            {hx, hy - s, hz, r, g, b, 0.95f}, {hx, hy + s, hz, r, g, b, 0.95f},
            {hx, hy, hz, r, g, b, 0.95f},     {hx, hy, hz + 0.6f / std::max(m_zExaggeration, 1.0f), r, g, b, 0.95f}
        };
        m_lineShader->setUniformValue("uZExag", m_zExaggeration);
        m_lineShader->setUniformValue("uZBias", 0.02f);
        drawDynamicLines(mvp, ret, GL_LINES, 2.0f);
    }

    m_lineShader->release();
}

void CrRendererWidget::drawDynamicLines(const QMatrix4x4& mvp,
                                        const std::vector<LineVertex>& verts,
                                        uint32_t glMode, float lineWidth) {
    if (verts.empty()) return;
    m_lineShader->bind();
    m_lineShader->setUniformValue("uMVP", mvp);
    glLineWidth(lineWidth);

    glBindVertexArray(m_dynLineVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_dynLineVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(LineVertex)),
                 verts.data(), GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, px)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex),
                          reinterpret_cast<void*>(offsetof(LineVertex, r)));
    glDrawArrays(glMode, 0, static_cast<GLsizei>(verts.size()));
    glBindVertexArray(0);
}

void CrRendererWidget::drawSolidMesh(const GpuMesh& mesh, const QMatrix4x4& vp,
                                     const QMatrix4x4& model, const QVector3D& tint) {
    if (mesh.indexCount == 0) return;
    m_solidShader->setUniformValue("uVP", vp);
    m_solidShader->setUniformValue("uModel", model);
    m_solidShader->setUniformValue("uTintColor", tint);

    glBindVertexArray(mesh.vao);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indexCount), GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);
}

void CrRendererWidget::drawSimulationObjects(const QMatrix4x4& vp) {
    if (!m_road || !m_road->isLoaded() || !m_sim) return;
    const auto& objs = m_sim->objects();
    if (objs.empty()) return;

    const auto& info = m_road->info();

    QVector3D camPos;
    if ((m_cameraMode == CameraMode::Chase || m_cameraMode == CameraMode::WheelSide) && m_chaseInitialized) {
        camPos = m_chasePos;
    } else {
        QMatrix4x4 invView = computeViewMatrix().inverted();
        camPos = invView.column(3).toVector3D();
    }

    m_solidShader->bind();
    m_solidShader->setUniformValue("uCamPos", camPos);

    std::vector<LineVertex> contactLines;

    for (const auto& obj : objs) {
        const float sc = static_cast<float>(obj.scale);
        const QVector3D tint(obj.colorR, obj.colorG, obj.colorB);

        const float ox = static_cast<float>(obj.x - info.originX);
        const float oy = static_cast<float>(obj.y - info.originY);
        const float roadVisZ = static_cast<float>((obj.roadGroundZ - info.originZ) * m_zExaggeration);
        const float chassisVisZ = roadVisZ + static_cast<float>(obj.z - obj.roadGroundZ);

        const float yawDeg = static_cast<float>(obj.yaw * (180.0 / kPiD));
        const float visPitchRad = static_cast<float>(std::atan(std::tan(obj.pitch) * m_zExaggeration));
        const float visPitchDeg = visPitchRad * (180.0f / kPiF);
        const float spinDeg = static_cast<float>(obj.wheelSpin * (180.0 / kPiD));
        const float steerDeg = static_cast<float>(obj.steerAngle * (180.0 / kPiD));

        if (obj.type == SimObjectType::Car) {
            float visRollRad = static_cast<float>(std::atan(std::tan(obj.roll) * m_zExaggeration));
            float visRollDeg = visRollRad * (180.0f / kPiF);

            QMatrix4x4 bodyModel;
            bodyModel.translate(ox, oy, chassisVisZ);
            bodyModel.rotate(yawDeg, 0.0f, 0.0f, 1.0f);
            bodyModel.rotate(-visPitchDeg, 0.0f, 1.0f, 0.0f);
            bodyModel.rotate(visRollDeg, 1.0f, 0.0f, 0.0f);
            bodyModel.scale(sc);
            drawSolidMesh(m_carBodyMesh, vp, bodyModel, tint);

            const float wheelRadius = 0.24f * sc;
            const double lx[4] = {+0.825 * obj.scale, +0.825 * obj.scale, -0.825 * obj.scale, -0.825 * obj.scale};
            const double ly[4] = {+0.525 * obj.scale, -0.525 * obj.scale, +0.525 * obj.scale, -0.525 * obj.scale};

            for (int w = 0; w < 4; ++w) {
                float wx = static_cast<float>(obj.wheelWorldX[w] - info.originX);
                float wy = static_cast<float>(obj.wheelWorldY[w] - info.originY);
                float wzGround = static_cast<float>((obj.wheelGroundZ[w] - info.originZ) * m_zExaggeration);
                float wzHub = wzGround + wheelRadius;

                QMatrix4x4 wModel;
                wModel.translate(wx, wy, wzHub);
                wModel.rotate(yawDeg + (w < 2 ? steerDeg : 0.0f), 0.0f, 0.0f, 1.0f);
                wModel.rotate(spinDeg, 0.0f, 1.0f, 0.0f);
                wModel.scale(sc);
                drawSolidMesh(m_carWheelMesh, vp, wModel, tint);

                if (m_showContactMarkers) {
                    QMatrix4x4 mModel;
                    mModel.translate(wx, wy, wzGround + 0.01f);
                    mModel.scale(sc);
                    QVector3D markerCol = obj.wheelValid[w] ? QVector3D(0.15f, 0.95f, 0.45f)
                                                            : QVector3D(0.95f, 0.25f, 0.20f);
                    drawSolidMesh(m_markerSphereMesh, vp, mModel, markerCol);

                    QVector3D attach = bodyModel.map(QVector3D(
                        static_cast<float>(lx[w] / obj.scale),
                        static_cast<float>(ly[w] / obj.scale),
                        0.0f));
                    contactLines.push_back({wx, wy, wzHub, 0.2f, 0.9f, 1.0f, 0.9f});
                    contactLines.push_back({attach.x(), attach.y(), attach.z(), 0.2f, 0.9f, 1.0f, 0.9f});
                }
            }
        } else if (obj.type == SimObjectType::Bike) {
            float rollDeg = static_cast<float>(obj.roll * (180.0 / kPiD));

            QMatrix4x4 frameModel;
            frameModel.translate(ox, oy, chassisVisZ);
            frameModel.rotate(yawDeg, 0.0f, 0.0f, 1.0f);
            frameModel.rotate(-visPitchDeg, 0.0f, 1.0f, 0.0f);
            frameModel.rotate(rollDeg, 1.0f, 0.0f, 0.0f);
            frameModel.scale(sc);
            drawSolidMesh(m_bikeFrameMesh, vp, frameModel, tint);

            QMatrix4x4 forkModel = frameModel;
            forkModel.translate(0.555f, 0.0f, 0.30f);
            forkModel.rotate(steerDeg, 0.0f, 0.0f, 1.0f);
            drawSolidMesh(m_bikeForkMesh, vp, forkModel, tint);

            const float wheelRadius = 0.28f * sc;
            for (int w = 0; w < 2; ++w) {
                float wx = static_cast<float>(obj.wheelWorldX[w] - info.originX);
                float wy = static_cast<float>(obj.wheelWorldY[w] - info.originY);
                float wzGround = static_cast<float>((obj.wheelGroundZ[w] - info.originZ) * m_zExaggeration);
                float wzHub = wzGround + wheelRadius;

                QMatrix4x4 wModel;
                wModel.translate(wx, wy, wzHub);
                wModel.rotate(yawDeg + (w == 0 ? steerDeg : 0.0f), 0.0f, 0.0f, 1.0f);
                wModel.rotate(rollDeg, 1.0f, 0.0f, 0.0f);
                wModel.rotate(spinDeg, 0.0f, 1.0f, 0.0f);
                wModel.scale(sc);
                drawSolidMesh(m_bikeWheelMesh, vp, wModel, tint);

                if (m_showContactMarkers) {
                    QMatrix4x4 mModel;
                    mModel.translate(wx, wy, wzGround + 0.01f);
                    mModel.scale(sc);
                    QVector3D markerCol = obj.wheelValid[w] ? QVector3D(0.15f, 0.95f, 0.45f)
                                                            : QVector3D(0.95f, 0.25f, 0.20f);
                    drawSolidMesh(m_markerSphereMesh, vp, mModel, markerCol);

                    QVector3D attach = frameModel.map(QVector3D(w == 0 ? 0.675f : -0.675f, 0.0f, 0.0f));
                    contactLines.push_back({wx, wy, wzHub, 0.2f, 0.9f, 1.0f, 0.9f});
                    contactLines.push_back({attach.x(), attach.y(), attach.z(), 0.2f, 0.9f, 1.0f, 0.9f});
                }
            }
        } else {
            QMatrix4x4 bModel;
            bModel.translate(ox, oy, chassisVisZ);
            QMatrix4x4 rot(
                static_cast<float>(obj.ballRotMat[0]), static_cast<float>(obj.ballRotMat[1]), static_cast<float>(obj.ballRotMat[2]), 0.0f,
                static_cast<float>(obj.ballRotMat[3]), static_cast<float>(obj.ballRotMat[4]), static_cast<float>(obj.ballRotMat[5]), 0.0f,
                static_cast<float>(obj.ballRotMat[6]), static_cast<float>(obj.ballRotMat[7]), static_cast<float>(obj.ballRotMat[8]), 0.0f,
                0.0f, 0.0f, 0.0f, 1.0f
            );
            bModel = bModel * rot;
            bModel.scale(sc);
            drawSolidMesh(m_ballMesh, vp, bModel, tint);

            if (m_showContactMarkers) {
                QMatrix4x4 mModel;
                mModel.translate(ox, oy, roadVisZ + 0.01f);
                mModel.scale(sc);
                QVector3D markerCol = obj.wheelValid[0] ? QVector3D(0.15f, 0.95f, 0.45f)
                                                        : QVector3D(0.95f, 0.25f, 0.20f);
                drawSolidMesh(m_markerSphereMesh, vp, mModel, markerCol);
            }
        }

        // Highlight active object with a floating marker + forward heading vector
        if (obj.id == m_sim->activeObjectId()) {
            float topZ = chassisVisZ + 1.15f * sc;
            float s = 0.22f * sc;
            contactLines.push_back({ox, oy, topZ, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox, oy, topZ + 0.35f * sc, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox, oy, topZ, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox - s, oy, topZ + s, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox, oy, topZ, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox + s, oy, topZ + s, 1.0f, 0.9f, 0.2f, 0.95f});

            // Forward heading indicator along ground
            float fx = static_cast<float>(std::cos(obj.yaw));
            float fy = static_cast<float>(std::sin(obj.yaw));
            contactLines.push_back({ox, oy, roadVisZ + 0.05f, 1.0f, 0.9f, 0.2f, 0.95f});
            contactLines.push_back({ox + fx * 3.0f * sc, oy + fy * 3.0f * sc, roadVisZ + 0.05f, 1.0f, 0.9f, 0.2f, 0.95f});
        }
    }

    m_solidShader->release();

    if (!contactLines.empty()) {
        m_lineShader->bind();
        m_lineShader->setUniformValue("uZExag", 1.0f);
        m_lineShader->setUniformValue("uZBias", 0.0f);
        drawDynamicLines(vp, contactLines, GL_LINES, 2.2f);
        m_lineShader->release();
    }
}

bool CrRendererWidget::raycastRoad(const QPointF& pos,
                                   double& outU, double& outV,
                                   double& outX, double& outY, double& outZ) const {
    if (!m_road || !m_road->isLoaded() || width() <= 0 || height() <= 0) return false;

    float ndcX = static_cast<float>(2.0 * pos.x() / width() - 1.0);
    float ndcY = static_cast<float>(1.0 - 2.0 * pos.y() / height());

    QMatrix4x4 invVP = (computeProjectionMatrix() * computeViewMatrix()).inverted();
    QVector4D nearP = invVP * QVector4D(ndcX, ndcY, -1.0f, 1.0f);
    QVector4D farP = invVP * QVector4D(ndcX, ndcY, 1.0f, 1.0f);
    if (std::abs(nearP.w()) < 1e-6f || std::abs(farP.w()) < 1e-6f) return false;

    QVector3D origin = nearP.toVector3DAffine();
    QVector3D dir = (farP.toVector3DAffine() - origin).normalized();

    return m_road->pickSurface(origin.x(), origin.y(), origin.z(),
                               dir.x(), dir.y(), dir.z(),
                               static_cast<double>(m_zExaggeration),
                               outX, outY, outZ, outU, outV);
}

void CrRendererWidget::mousePressEvent(QMouseEvent* event) {
    setFocus();
    m_lastMousePos = event->pos();
    m_pressMousePos = event->pos();
    m_mouseButtons = event->buttons();
}

void CrRendererWidget::mouseMoveEvent(QMouseEvent* event) {
    QPoint delta = event->pos() - m_lastMousePos;
    m_lastMousePos = event->pos();

    if (event->buttons() & Qt::LeftButton) {
        if (event->modifiers() & Qt::ShiftModifier) {
            float yawRad = m_camYawDeg * (kPiF / 180.0f);
            QVector3D right(-std::sin(yawRad), std::cos(yawRad), 0.0f);
            QVector3D fwd(std::cos(yawRad), std::sin(yawRad), 0.0f);
            float scale = m_camDistance * 0.0018f;
            m_camTarget -= right * (delta.x() * scale);
            m_camTarget += fwd * (delta.y() * scale);
        } else {
            if (m_cameraMode != CameraMode::Orbit && m_cameraMode != CameraMode::TopDown) {
                m_cameraMode = CameraMode::Orbit;
                emit cameraModeChanged(m_cameraMode);
            }
            m_camYawDeg -= delta.x() * 0.4f;
            m_camPitchDeg = std::clamp(m_camPitchDeg + delta.y() * 0.4f, 2.0f, 88.0f);
        }
        update();
    } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
        if (m_cameraMode != CameraMode::Orbit && m_cameraMode != CameraMode::TopDown) {
            m_cameraMode = CameraMode::Orbit;
            emit cameraModeChanged(m_cameraMode);
        }
        float yawRad = m_camYawDeg * (kPiF / 180.0f);
        QVector3D right(-std::sin(yawRad), std::cos(yawRad), 0.0f);
        QVector3D fwd(std::cos(yawRad), std::sin(yawRad), 0.0f);
        float scale = m_camDistance * 0.0018f;
        m_camTarget -= right * (delta.x() * scale);
        m_camTarget += fwd * (delta.y() * scale);
        update();
    } else {
        if (m_road && m_road->isLoaded()) {
            double u = 0, v = 0, x = 0, y = 0, z = 0;
            m_hasHoverHit = raycastRoad(event->position(), u, v, x, y, z);
            if (m_hasHoverHit) {
                m_hoverU = u; m_hoverV = v;
                m_hoverX = x; m_hoverY = y; m_hoverZ = z;
                emit hoverCoordinatesChanged(true, u, v, x, y, z);
            } else {
                emit hoverCoordinatesChanged(false, 0, 0, 0, 0, 0);
            }
        }
    }
}

void CrRendererWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        QPoint moveDist = event->pos() - m_pressMousePos;
        if (moveDist.manhattanLength() <= 5 && m_road && m_road->isLoaded()) {
            double u = 0, v = 0, x = 0, y = 0, z = 0;
            if (raycastRoad(event->position(), u, v, x, y, z)) {
                bool spawned = false;
                if (m_clickToSpawn && m_sim) {
                    m_sim->spawnObject(m_spawnType, u, v, DriveMode::AutoCruise);
                    spawned = true;
                }
                emit roadPointPicked(u, v, x, y, z, spawned);
                update();
            }
        }
    }
    m_mouseButtons = event->buttons();
}

void CrRendererWidget::wheelEvent(QWheelEvent* event) {
    float numDegrees = event->angleDelta().y() / 8.0f;
    float factor = std::pow(0.992f, numDegrees * 2.5f);
    m_camDistance = std::clamp(m_camDistance * factor, 0.6f, 6000.0f);
    update();
}

void CrRendererWidget::keyPressEvent(QKeyEvent* event) {
    switch (event->key()) {
        case Qt::Key_W:
        case Qt::Key_Up:
            m_manualInput.forward = true;
            break;
        case Qt::Key_S:
        case Qt::Key_Down:
            m_manualInput.backward = true;
            break;
        case Qt::Key_A:
        case Qt::Key_Left:
            m_manualInput.left = true;
            break;
        case Qt::Key_D:
        case Qt::Key_Right:
            m_manualInput.right = true;
            break;
        case Qt::Key_Space:
            m_manualInput.brake = true;
            break;
        case Qt::Key_F:
            fitRoadInView();
            break;
        case Qt::Key_O:
            focusOnWorldOrigin();
            break;
        case Qt::Key_G:
            focusOnActiveObject();
            break;
        case Qt::Key_1:
            setCameraMode(CameraMode::Orbit);
            break;
        case Qt::Key_2:
            setCameraMode(CameraMode::Chase);
            break;
        case Qt::Key_3:
            setCameraMode(CameraMode::WheelSide);
            break;
        case Qt::Key_4:
            setCameraMode(CameraMode::TopDown);
            break;
        case Qt::Key_P:
            if (m_sim) {
                m_sim->setPaused(!m_sim->isPaused());
                emit simulationUpdated();
            }
            break;
        case Qt::Key_R:
            if (m_sim) {
                m_sim->resetAllObjects();
                emit simulationUpdated();
            }
            break;
        default:
            QOpenGLWidget::keyPressEvent(event);
            return;
    }
}

void CrRendererWidget::keyReleaseEvent(QKeyEvent* event) {
    switch (event->key()) {
        case Qt::Key_W:
        case Qt::Key_Up:
            m_manualInput.forward = false;
            break;
        case Qt::Key_S:
        case Qt::Key_Down:
            m_manualInput.backward = false;
            break;
        case Qt::Key_A:
        case Qt::Key_Left:
            m_manualInput.left = false;
            break;
        case Qt::Key_D:
        case Qt::Key_Right:
            m_manualInput.right = false;
            break;
        case Qt::Key_Space:
            m_manualInput.brake = false;
            break;
        default:
            QOpenGLWidget::keyReleaseEvent(event);
            return;
    }
}
