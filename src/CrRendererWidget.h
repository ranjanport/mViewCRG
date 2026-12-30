#pragma once

#include "CrgRoadModel.h"
#include "MeshPrimitives.h"
#include "Simulation.h"

#include <QElapsedTimer>
#include <QMatrix4x4>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLWidget>
#include <QTimer>
#include <QVector3D>

#include <cstdint>
#include <vector>

class QOpenGLShaderProgram;

enum class RoadColorMode {
    Elevation = 0,
    LocalRoughness = 1,
    Asphalt = 2,
    Slope = 3
};

enum class CameraMode {
    Orbit = 0,
    Chase = 1,
    WheelSide = 2,
    TopDown = 3
};

class CrRendererWidget : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
public:
    explicit CrRendererWidget(QWidget* parent = nullptr);
    ~CrRendererWidget() override;

    void setRoadModel(CrgRoadModel* road);
    void setSimulation(Simulation* sim);
    void uploadRoadMesh();
    void uploadCompareMesh();

    void setColorMode(RoadColorMode mode);
    RoadColorMode colorMode() const { return m_colorMode; }

    void setCameraMode(CameraMode mode);
    CameraMode cameraMode() const { return m_cameraMode; }

    void setZExaggeration(float zExag);
    float zExaggeration() const { return m_zExaggeration; }

    void setWireframe(bool enabled);
    bool wireframe() const { return m_wireframe; }

    void setShowGrid(bool enabled);
    bool showGrid() const { return m_showGrid; }

    void setShowRefLine(bool enabled);
    bool showRefLine() const { return m_showRefLine; }

    void setShowContactMarkers(bool enabled);
    bool showContactMarkers() const { return m_showContactMarkers; }

    void setShowCompareOverlay(bool enabled);
    bool showCompareOverlay() const { return m_showCompareOverlay; }

    void setClickToSpawn(bool enabled, SimObjectType spawnType);
    bool clickToSpawn() const { return m_clickToSpawn; }

    void setRenderLoopActive(bool active);
    void fitRoadInView();
    void focusOnWorldOrigin();
    void focusOnActiveObject();

signals:
    void roadPointPicked(double u, double v, double x, double y, double z, bool spawned);
    void hoverCoordinatesChanged(bool valid, double u, double v, double x, double y, double z);
    void simulationUpdated();
    void cameraModeChanged(CameraMode mode);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;

private slots:
    void onFrameTick();

private:
    struct GpuMesh {
        uint32_t vao = 0;
        uint32_t vbo = 0;
        uint32_t ebo = 0;
        uint32_t indexCount = 0;
    };

    void initShaders();
    void initPrimitiveMeshes();
    void initGroundGrid();
    void uploadSolidMesh(GpuMesh& target, const SolidMeshData& data);
    void destroyGpuMesh(GpuMesh& m);

    QMatrix4x4 computeViewMatrix() const;
    QMatrix4x4 computeProjectionMatrix() const;
    void updateCameraFollow(double dt);

    bool raycastRoad(const QPointF& pos,
                     double& outU, double& outV,
                     double& outX, double& outY, double& outZ) const;

    void drawRoad();
    void drawCompareRoad();
    void drawLines(const QMatrix4x4& mvp);
    void drawSimulationObjects(const QMatrix4x4& vp);
    void drawSolidMesh(const GpuMesh& mesh, const QMatrix4x4& vp,
                       const QMatrix4x4& model, const QVector3D& tint);
    void drawDynamicLines(const QMatrix4x4& mvp, const std::vector<LineVertex>& verts,
                          uint32_t glMode, float lineWidth);

    CrgRoadModel* m_road = nullptr;
    Simulation* m_sim = nullptr;
    bool m_glInitialized = false;
    bool m_pendingRoadUpload = false;

    // Shaders
    QOpenGLShaderProgram* m_roadShader = nullptr;
    QOpenGLShaderProgram* m_solidShader = nullptr;
    QOpenGLShaderProgram* m_lineShader = nullptr;

    // Road GPU buffers
    uint32_t m_roadVao = 0, m_roadVbo = 0, m_roadEbo = 0;
    uint32_t m_roadIndexCount = 0;

    uint32_t m_refLineVao = 0, m_refLineVbo = 0;
    uint32_t m_refLineCount = 0;

    uint32_t m_borderVao = 0, m_borderVbo = 0;
    uint32_t m_borderCount = 0;

    // Comparison / Ghost CRG GPU buffers
    uint32_t m_cmpRoadVao = 0, m_cmpRoadVbo = 0, m_cmpRoadEbo = 0;
    uint32_t m_cmpRoadIndexCount = 0;

    uint32_t m_cmpRefLineVao = 0, m_cmpRefLineVbo = 0;
    uint32_t m_cmpRefLineCount = 0;

    uint32_t m_cmpBorderVao = 0, m_cmpBorderVbo = 0;
    uint32_t m_cmpBorderCount = 0;

    uint32_t m_worldGridVao = 0, m_worldGridVbo = 0;
    uint32_t m_worldGridCount = 0;

    uint32_t m_dynLineVao = 0, m_dynLineVbo = 0;

    // Solid object GPU meshes
    GpuMesh m_carBodyMesh;
    GpuMesh m_carWheelMesh;
    GpuMesh m_bikeFrameMesh;
    GpuMesh m_bikeForkMesh;
    GpuMesh m_bikeWheelMesh;
    GpuMesh m_ballMesh;
    GpuMesh m_markerSphereMesh;

    // Visual options
    RoadColorMode m_colorMode = RoadColorMode::Elevation;
    CameraMode m_cameraMode = CameraMode::Orbit;
    float m_zExaggeration = 1.0f;
    bool m_wireframe = false;
    bool m_showGrid = true;
    bool m_showRefLine = true;
    bool m_showContactMarkers = true;
    bool m_showCompareOverlay = true;

    // Click-to-spawn
    bool m_clickToSpawn = false;
    SimObjectType m_spawnType = SimObjectType::Car;
    bool m_hasHoverHit = false;
    double m_hoverX = 0.0, m_hoverY = 0.0, m_hoverZ = 0.0;
    double m_hoverU = 0.0, m_hoverV = 0.0;

    // Camera state (in origin-relative scene coordinates)
    QVector3D m_camTarget{0.0f, 0.0f, 0.0f};
    float m_camYawDeg = -45.0f;
    float m_camPitchDeg = 32.0f;
    float m_camDistance = 24.0f;

    QVector3D m_chasePos{0.0f, -10.0f, 5.0f};
    QVector3D m_chaseLook{0.0f, 0.0f, 0.0f};
    bool m_chaseInitialized = false;

    // Mouse interaction
    QPoint m_lastMousePos;
    QPoint m_pressMousePos;
    Qt::MouseButtons m_mouseButtons;

    // Keyboard driving state
    ManualControlInput m_manualInput;

    // Frame timer
    QTimer m_frameTimer;
    QElapsedTimer m_elapsedTimer;
    qint64 m_lastNs = 0;
};
