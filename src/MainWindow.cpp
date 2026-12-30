#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QLocale>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QSlider>
#include <QStatusBar>
#include <QToolBar>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

MainWindow::MainWindow(const QString& initialFile, QWidget* parent)
    : QMainWindow(parent) {
    setWindowTitle("mviewCRG — OpenCRG 3D Viewer & Vehicle Simulator");
    resize(1520, 920);
    setAcceptDrops(true);

    m_sim.setRoadModel(&m_road);

    setupUi();
    setupMenusAndToolbar();

    m_renderer->setRoadModel(&m_road);
    m_renderer->setSimulation(&m_sim);

    QString targetFile = initialFile;
    if (targetFile.isEmpty()) {
        targetFile = findDefaultSampleFile();
    }

    if (!targetFile.isEmpty() && QFileInfo::exists(targetFile)) {
        if (openCrgFile(targetFile)) {
            onSpawnCar();
        }
    } else {
        refreshRoadInfoUi();
        refreshModsCompareUi();
    }
}

MainWindow::~MainWindow() {
    m_sim.clearObjects();
    m_road.unload();
}

void MainWindow::setupUi() {
    m_renderer = new CrRendererWidget(this);
    setCentralWidget(m_renderer);

    connect(m_renderer, &CrRendererWidget::roadPointPicked,
            this, &MainWindow::onRoadPointPicked);
    connect(m_renderer, &CrRendererWidget::hoverCoordinatesChanged,
            this, &MainWindow::onHoverCoordinatesChanged);
    connect(m_renderer, &CrRendererWidget::simulationUpdated,
            this, &MainWindow::onSimulationUpdated);
    connect(m_renderer, &CrRendererWidget::cameraModeChanged,
            this, [this](CameraMode mode) {
                m_updatingUi = true;
                m_cameraCombo->setCurrentIndex(static_cast<int>(mode));
                m_updatingUi = false;
            });

    // === LEFT DOCK: Road Info, $ROAD_CRG_MODS & Visualization ===
    auto* leftDock = new QDockWidget("Road, Mods & Rendering", this);
    leftDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    leftDock->setMinimumWidth(315);

    auto* leftScroll = new QScrollArea(leftDock);
    leftScroll->setWidgetResizable(true);
    leftScroll->setFrameShape(QFrame::NoFrame);
    auto* leftContainer = new QWidget(leftScroll);
    auto* leftLayout = new QVBoxLayout(leftContainer);
    leftLayout->setContentsMargins(8, 8, 8, 8);
    leftLayout->setSpacing(10);

    auto* openBtn = new QPushButton("Open CRG File...", leftContainer);
    openBtn->setMinimumHeight(32);
    connect(openBtn, &QPushButton::clicked, this, &MainWindow::onOpenFileDialog);
    leftLayout->addWidget(openBtn);

    // Active CRG Resolution group
    auto* resGroup = new QGroupBox("Active CRG Resolution", leftContainer);
    auto* resForm = new QFormLayout(resGroup);
    resForm->setContentsMargins(8, 6, 8, 6);
    resForm->setSpacing(4);

    auto makeResValueLabel = [resGroup](bool bold) {
        auto* lbl = new QLabel("-", resGroup);
        lbl->setWordWrap(true);
        lbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
        lbl->setStyleSheet(bold ? "font-family: monospace; font-size: 11px; font-weight: bold;"
                                : "font-family: monospace; font-size: 11px;");
        return lbl;
    };

    m_resNativeSpacingLabel = makeResValueLabel(true);
    m_resNativeGridLabel = makeResValueLabel(false);
    m_resMeshSpacingLabel = makeResValueLabel(false);
    m_resMeshModeLabel = makeResValueLabel(false);

    resForm->addRow("File Step:", m_resNativeSpacingLabel);
    resForm->addRow("File Grid:", m_resNativeGridLabel);
    resForm->addRow("3D Mesh Step:", m_resMeshSpacingLabel);
    resForm->addRow("Mesh Detail:", m_resMeshModeLabel);
    leftLayout->addWidget(resGroup);

    // Road metadata group
    auto* infoGroup = new QGroupBox("CRG Dataset Info", leftContainer);
    auto* infoLayout = new QVBoxLayout(infoGroup);
    m_roadInfoLabel = new QLabel("No CRG file loaded.", infoGroup);
    m_roadInfoLabel->setWordWrap(true);
    m_roadInfoLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_roadInfoLabel->setStyleSheet("font-family: monospace; font-size: 11px;");
    infoLayout->addWidget(m_roadInfoLabel);
    leftLayout->addWidget(infoGroup);

    // $ROAD_CRG_MODS & Comparison group
    auto* modsGroup = new QGroupBox("$ROAD_CRG_MODS & Comparison", leftContainer);
    auto* modsVBox = new QVBoxLayout(modsGroup);
    auto* modsForm = new QFormLayout();

    m_modsModeCombo = new QComboBox(modsGroup);
    m_modsModeCombo->addItem("File $ROAD_CRG_MODS Only");
    m_modsModeCombo->addItem("Raw (Ignore $ROAD_CRG_MODS)");
    m_modsModeCombo->addItem("Force OpenCRG Defaults");
    connect(m_modsModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onModsModeChanged);
    modsForm->addRow("Mods Mode:", m_modsModeCombo);
    modsVBox->addLayout(modsForm);

    m_rawGhostChk = new QCheckBox("Show Unmodified (Raw) Ghost", modsGroup);
    connect(m_rawGhostChk, &QCheckBox::toggled, this, &MainWindow::onRawGhostToggled);
    modsVBox->addWidget(m_rawGhostChk);

    m_showCompareChk = new QCheckBox("Display Ghost/Compare Overlay", modsGroup);
    m_showCompareChk->setChecked(true);
    connect(m_showCompareChk, &QCheckBox::toggled, m_renderer, &CrRendererWidget::setShowCompareOverlay);
    modsVBox->addWidget(m_showCompareChk);

    auto* cmpBtnRow = new QHBoxLayout();
    auto* cmpOpenBtn = new QPushButton("Compare CRG File...", modsGroup);
    auto* cmpClearBtn = new QPushButton("Clear", modsGroup);
    connect(cmpOpenBtn, &QPushButton::clicked, this, &MainWindow::onCompareFileDialog);
    connect(cmpClearBtn, &QPushButton::clicked, this, &MainWindow::onClearCompare);
    cmpBtnRow->addWidget(cmpOpenBtn, 2);
    cmpBtnRow->addWidget(cmpClearBtn, 1);
    modsVBox->addLayout(cmpBtnRow);

    m_modsCompareLabel = new QLabel("Load a CRG file to inspect modifiers.", modsGroup);
    m_modsCompareLabel->setWordWrap(true);
    m_modsCompareLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_modsCompareLabel->setStyleSheet("font-family: monospace; font-size: 11px;");
    modsVBox->addWidget(m_modsCompareLabel);

    leftLayout->addWidget(modsGroup);

    // Visualization group
    auto* visGroup = new QGroupBox("Surface Visualization", leftContainer);
    auto* visForm = new QFormLayout(visGroup);

    m_colorModeCombo = new QComboBox(visGroup);
    m_colorModeCombo->addItem("Elevation (Z)");
    m_colorModeCombo->addItem("Local Roughness (Z - Zref)");
    m_colorModeCombo->addItem("Asphalt + Markings");
    m_colorModeCombo->addItem("Slope / Tilt");
    connect(m_colorModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int idx) {
                m_renderer->setColorMode(static_cast<RoadColorMode>(idx));
            });
    visForm->addRow("Color Mode:", m_colorModeCombo);

    auto* zExagRow = new QHBoxLayout();
    m_zExagSlider = new QSlider(Qt::Horizontal, visGroup);
    m_zExagSlider->setRange(10, 300); // 1.0x to 30.0x
    m_zExagSlider->setValue(10);
    m_zExagLabel = new QLabel("1.0x", visGroup);
    m_zExagLabel->setMinimumWidth(42);
    zExagRow->addWidget(m_zExagSlider);
    zExagRow->addWidget(m_zExagLabel);
    visForm->addRow("Z Scale:", zExagRow);

    connect(m_zExagSlider, &QSlider::valueChanged, this, [this](int val) {
        float ex = val / 10.0f;
        m_zExagLabel->setText(QString("%1x").arg(ex, 0, 'f', 1));
        m_renderer->setZExaggeration(ex);
    });

    m_wireframeChk = new QCheckBox("Wireframe Overlay", visGroup);
    connect(m_wireframeChk, &QCheckBox::toggled, m_renderer, &CrRendererWidget::setWireframe);
    visForm->addRow(m_wireframeChk);

    m_gridChk = new QCheckBox("World Grid & (0,0,0) Triad", visGroup);
    m_gridChk->setChecked(true);
    connect(m_gridChk, &QCheckBox::toggled, m_renderer, &CrRendererWidget::setShowGrid);
    visForm->addRow(m_gridChk);

    m_refLineChk = new QCheckBox("Ref Line, Borders & Arrows", visGroup);
    m_refLineChk->setChecked(true);
    connect(m_refLineChk, &QCheckBox::toggled, m_renderer, &CrRendererWidget::setShowRefLine);
    visForm->addRow(m_refLineChk);

    m_contactMarkersChk = new QCheckBox("Wheel Contact Markers", visGroup);
    m_contactMarkersChk->setChecked(true);
    connect(m_contactMarkersChk, &QCheckBox::toggled, m_renderer, &CrRendererWidget::setShowContactMarkers);
    visForm->addRow(m_contactMarkersChk);

    leftLayout->addWidget(visGroup);

    // Mesh scope / LOD group
    auto* meshGroup = new QGroupBox("Mesh Resolution / Scope", leftContainer);
    auto* meshLayout = new QVBoxLayout(meshGroup);
    m_meshScopeCombo = new QComboBox(meshGroup);
    m_meshScopeCombo->addItem("Full Track (Adaptive ~360k verts)");
    m_meshScopeCombo->addItem("Full Track High (~800k verts)");
    m_meshScopeCombo->addItem("Local Hi-Res (±25m around active)");
    m_meshScopeCombo->addItem("Local Ultra (±10m around active)");
    connect(m_meshScopeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onMeshScopeChanged);
    meshLayout->addWidget(m_meshScopeCombo);

    m_rebuildPatchBtn = new QPushButton("Recenter Local Hi-Res Window", meshGroup);
    m_rebuildPatchBtn->setEnabled(false);
    connect(m_rebuildPatchBtn, &QPushButton::clicked, this, &MainWindow::onMeshScopeChanged);
    meshLayout->addWidget(m_rebuildPatchBtn);

    leftLayout->addWidget(meshGroup);
    leftLayout->addStretch(1);

    leftScroll->setWidget(leftContainer);
    leftDock->setWidget(leftScroll);
    addDockWidget(Qt::LeftDockWidgetArea, leftDock);

    // === RIGHT DOCK: Spawn Objects, Simulation & Telemetry ===
    auto* rightDock = new QDockWidget("Objects & Simulation", this);
    rightDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    rightDock->setMinimumWidth(345);

    auto* rightScroll = new QScrollArea(rightDock);
    rightScroll->setWidgetResizable(true);
    rightScroll->setFrameShape(QFrame::NoFrame);
    auto* rightContainer = new QWidget(rightScroll);
    auto* rightLayout = new QVBoxLayout(rightContainer);
    rightLayout->setContentsMargins(8, 8, 8, 8);
    rightLayout->setSpacing(10);

    // Spawn group
    auto* spawnGroup = new QGroupBox("Spawn Objects on CRG", rightContainer);
    auto* spawnVBox = new QVBoxLayout(spawnGroup);

    auto* spawnBtnRow = new QHBoxLayout();
    auto* spawnCarBtn = new QPushButton("+ Small Car", spawnGroup);
    auto* spawnBikeBtn = new QPushButton("+ Bike", spawnGroup);
    auto* spawnBallBtn = new QPushButton("+ Ball", spawnGroup);
    connect(spawnCarBtn, &QPushButton::clicked, this, &MainWindow::onSpawnCar);
    connect(spawnBikeBtn, &QPushButton::clicked, this, &MainWindow::onSpawnBike);
    connect(spawnBallBtn, &QPushButton::clicked, this, &MainWindow::onSpawnBall);
    spawnBtnRow->addWidget(spawnCarBtn);
    spawnBtnRow->addWidget(spawnBikeBtn);
    spawnBtnRow->addWidget(spawnBallBtn);
    spawnVBox->addLayout(spawnBtnRow);

    auto* clickSpawnRow = new QHBoxLayout();
    m_clickSpawnBtn = new QPushButton("Click Road to Spawn", spawnGroup);
    m_clickSpawnBtn->setCheckable(true);
    m_clickSpawnTypeCombo = new QComboBox(spawnGroup);
    m_clickSpawnTypeCombo->addItem("Small Car");
    m_clickSpawnTypeCombo->addItem("Bike");
    m_clickSpawnTypeCombo->addItem("Probe Ball");
    connect(m_clickSpawnBtn, &QPushButton::toggled, this, &MainWindow::onClickToSpawnToggled);
    connect(m_clickSpawnTypeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int idx) {
                if (m_clickSpawnBtn->isChecked()) {
                    m_renderer->setClickToSpawn(true, static_cast<SimObjectType>(idx));
                }
            });
    clickSpawnRow->addWidget(m_clickSpawnBtn);
    clickSpawnRow->addWidget(m_clickSpawnTypeCombo);
    spawnVBox->addLayout(clickSpawnRow);

    // World Pose Spawn (VI-Sim Repro)
    auto* wpHeader = new QLabel("World Pose Spawn (VI-Motorcycle Straight-Line Repro):", spawnGroup);
    wpHeader->setStyleSheet("color: #b7c4d6; font-weight: bold; margin-top: 4px;");
    spawnVBox->addWidget(wpHeader);

    auto* wpPresetRow1 = new QHBoxLayout();
    auto* wpBike0Btn = new QPushButton("Bike @(0,0) -X", spawnGroup);
    wpBike0Btn->setToolTip("Spawn Bike at World (0,0) heading 180° (-X) in Straight-Line mode");
    auto* wpBike5Btn = new QPushButton("Bike @(+5,0) -X", spawnGroup);
    wpBike5Btn->setToolTip("Spawn Bike at World (+5,0) heading 180° (-X) in Straight-Line mode");
    connect(wpBike0Btn, &QPushButton::clicked, this, [this]() {
        onSpawnWorldPose(SimObjectType::Bike, 0.0, 0.0, 180.0, DriveMode::StraightLine);
    });
    connect(wpBike5Btn, &QPushButton::clicked, this, [this]() {
        onSpawnWorldPose(SimObjectType::Bike, 5.0, 0.0, 180.0, DriveMode::StraightLine);
    });
    wpPresetRow1->addWidget(wpBike0Btn);
    wpPresetRow1->addWidget(wpBike5Btn);
    spawnVBox->addLayout(wpPresetRow1);

    auto* wpPresetRow2 = new QHBoxLayout();
    auto* wpCar0Btn = new QPushButton("Car @(0,0) -X", spawnGroup);
    auto* wpEndBtn = new QPushButton("Bike @End (uMax)", spawnGroup);
    wpEndBtn->setToolTip("Spawn Bike at uMax heading forward in Straight-Line mode to inspect end boundary");
    connect(wpCar0Btn, &QPushButton::clicked, this, [this]() {
        onSpawnWorldPose(SimObjectType::Car, 0.0, 0.0, 180.0, DriveMode::StraightLine);
    });
    connect(wpEndBtn, &QPushButton::clicked, this, &MainWindow::onSpawnAtEnd);
    wpPresetRow2->addWidget(wpCar0Btn);
    wpPresetRow2->addWidget(wpEndBtn);
    spawnVBox->addLayout(wpPresetRow2);

    auto* wpCustomRow = new QHBoxLayout();
    m_worldSpawnX = new QDoubleSpinBox(spawnGroup);
    m_worldSpawnX->setRange(-10000.0, 10000.0);
    m_worldSpawnX->setDecimals(2);
    m_worldSpawnX->setPrefix("X:");
    m_worldSpawnX->setValue(0.0);

    m_worldSpawnY = new QDoubleSpinBox(spawnGroup);
    m_worldSpawnY->setRange(-10000.0, 10000.0);
    m_worldSpawnY->setDecimals(2);
    m_worldSpawnY->setPrefix("Y:");
    m_worldSpawnY->setValue(0.0);

    m_worldSpawnHeadingDeg = new QDoubleSpinBox(spawnGroup);
    m_worldSpawnHeadingDeg->setRange(-180.0, 180.0);
    m_worldSpawnHeadingDeg->setDecimals(1);
    m_worldSpawnHeadingDeg->setSuffix("°");
    m_worldSpawnHeadingDeg->setValue(180.0);

    auto* wpSpawnCustomBtn = new QPushButton("Spawn", spawnGroup);
    connect(wpSpawnCustomBtn, &QPushButton::clicked, this, [this]() {
        auto type = static_cast<SimObjectType>(m_clickSpawnTypeCombo->currentIndex());
        onSpawnWorldPose(type, m_worldSpawnX->value(), m_worldSpawnY->value(),
                         m_worldSpawnHeadingDeg->value(), DriveMode::StraightLine);
    });

    wpCustomRow->addWidget(m_worldSpawnX);
    wpCustomRow->addWidget(m_worldSpawnY);
    wpCustomRow->addWidget(m_worldSpawnHeadingDeg);
    wpCustomRow->addWidget(wpSpawnCustomBtn);
    spawnVBox->addLayout(wpCustomRow);

    m_objectList = new QListWidget(spawnGroup);
    m_objectList->setMaximumHeight(96);
    connect(m_objectList, &QListWidget::currentRowChanged,
            this, &MainWindow::onObjectSelectionChanged);
    spawnVBox->addWidget(m_objectList);

    auto* objActionRow = new QHBoxLayout();
    auto* delObjBtn = new QPushButton("Delete Selected", spawnGroup);
    auto* clearObjBtn = new QPushButton("Clear All", spawnGroup);
    connect(delObjBtn, &QPushButton::clicked, this, &MainWindow::onDeleteSelectedObject);
    connect(clearObjBtn, &QPushButton::clicked, this, &MainWindow::onClearObjects);
    objActionRow->addWidget(delObjBtn);
    objActionRow->addWidget(clearObjBtn);
    spawnVBox->addLayout(objActionRow);

    rightLayout->addWidget(spawnGroup);

    // Active object & simulation controls
    auto* simGroup = new QGroupBox("Active Object & Simulation", rightContainer);
    auto* simForm = new QFormLayout(simGroup);

    auto* modeRow = new QHBoxLayout();
    m_autoCruiseRadio = new QRadioButton("Auto-Cruise", simGroup);
    m_straightLineRadio = new QRadioButton("Straight-Line", simGroup);
    m_manualDriveRadio = new QRadioButton("Manual (WASD)", simGroup);
    m_autoCruiseRadio->setChecked(true);
    modeRow->addWidget(m_autoCruiseRadio);
    modeRow->addWidget(m_straightLineRadio);
    modeRow->addWidget(m_manualDriveRadio);
    simForm->addRow("Drive Mode:", modeRow);

    auto applyDriveMode = [this](DriveMode mode) {
        if (m_updatingUi) return;
        if (SimObject* obj = m_sim.activeObject()) {
            obj->driveMode = mode;
            m_renderer->setFocus();
        }
    };
    connect(m_autoCruiseRadio, &QRadioButton::toggled, this, [applyDriveMode](bool checked) {
        if (checked) applyDriveMode(DriveMode::AutoCruise);
    });
    connect(m_straightLineRadio, &QRadioButton::toggled, this, [applyDriveMode](bool checked) {
        if (checked) applyDriveMode(DriveMode::StraightLine);
    });
    connect(m_manualDriveRadio, &QRadioButton::toggled, this, [applyDriveMode](bool checked) {
        if (checked) applyDriveMode(DriveMode::Manual);
    });

    auto* speedRow = new QHBoxLayout();
    m_speedSlider = new QSlider(Qt::Horizontal, simGroup);
    m_speedSlider->setRange(0, 250); // 0.0 .. 25.0 m/s
    m_speedSlider->setValue(60);
    m_speedLabel = new QLabel("6.0 m/s", simGroup);
    m_speedLabel->setMinimumWidth(60);
    speedRow->addWidget(m_speedSlider);
    speedRow->addWidget(m_speedLabel);
    simForm->addRow("Cruise Speed:", speedRow);

    connect(m_speedSlider, &QSlider::valueChanged, this, [this](int val) {
        double sp = val / 10.0;
        m_speedLabel->setText(QString("%1 m/s").arg(sp, 0, 'f', 1));
        if (m_updatingUi) return;
        if (SimObject* obj = m_sim.activeObject()) {
            obj->targetSpeed = sp;
        }
    });

    auto* laneRow = new QHBoxLayout();
    m_laneSlider = new QSlider(Qt::Horizontal, simGroup);
    m_laneSlider->setRange(-100, 100);
    m_laneSlider->setValue(0);
    m_laneLabel = new QLabel("0.00 m", simGroup);
    m_laneLabel->setMinimumWidth(60);
    laneRow->addWidget(m_laneSlider);
    laneRow->addWidget(m_laneLabel);
    simForm->addRow("Lane Offset (v):", laneRow);

    connect(m_laneSlider, &QSlider::valueChanged, this, [this](int val) {
        double vTarget = 0.0;
        if (m_road.isLoaded()) {
            const auto& info = m_road.info();
            if (val < 0) vTarget = info.vMin * (-val / 100.0);
            else vTarget = info.vMax * (val / 100.0);
        }
        m_laneLabel->setText(QString("%1 m").arg(vTarget, 0, 'f', 2));
        if (m_updatingUi) return;
        if (SimObject* obj = m_sim.activeObject()) {
            obj->targetLaneV = vTarget;
        }
    });

    auto* scaleRow = new QHBoxLayout();
    m_scaleSlider = new QSlider(Qt::Horizontal, simGroup);
    m_scaleSlider->setRange(5, 25); // 0.5x .. 2.5x
    m_scaleSlider->setValue(10);
    m_scaleLabel = new QLabel("1.0x", simGroup);
    m_scaleLabel->setMinimumWidth(60);
    scaleRow->addWidget(m_scaleSlider);
    scaleRow->addWidget(m_scaleLabel);
    simForm->addRow("Object Scale:", scaleRow);

    connect(m_scaleSlider, &QSlider::valueChanged, this, [this](int val) {
        double sc = val / 10.0;
        m_scaleLabel->setText(QString("%1x").arg(sc, 0, 'f', 1));
        if (m_updatingUi) return;
        if (SimObject* obj = m_sim.activeObject()) {
            obj->scale = sc;
        }
    });

    auto* tsRow = new QHBoxLayout();
    m_timeScaleSlider = new QSlider(Qt::Horizontal, simGroup);
    m_timeScaleSlider->setRange(1, 20); // 0.1x .. 2.0x
    m_timeScaleSlider->setValue(10);
    m_timeScaleLabel = new QLabel("1.0x", simGroup);
    m_timeScaleLabel->setMinimumWidth(60);
    tsRow->addWidget(m_timeScaleSlider);
    tsRow->addWidget(m_timeScaleLabel);
    simForm->addRow("Sim Rate:", tsRow);

    connect(m_timeScaleSlider, &QSlider::valueChanged, this, [this](int val) {
        double ts = val / 10.0;
        m_timeScaleLabel->setText(QString("%1x").arg(ts, 0, 'f', 1));
        m_sim.setTimeScale(ts);
    });

    m_loopEndChk = new QCheckBox("Loop to Start at Road End (Auto-Cruise)", simGroup);
    m_loopEndChk->setChecked(true);
    connect(m_loopEndChk, &QCheckBox::toggled, this, [this](bool checked) {
        m_sim.setLoopAtEnd(checked);
    });
    simForm->addRow(m_loopEndChk);

    rightLayout->addWidget(simGroup);

    // Live telemetry & chart
    auto* telGroup = new QGroupBox("Live Telemetry & Domain Diagnostics", rightContainer);
    auto* telLayout = new QVBoxLayout(telGroup);
    m_telemetryLabel = new QLabel("No active object.", telGroup);
    m_telemetryLabel->setStyleSheet("font-family: monospace; font-size: 11px;");
    m_telemetryLabel->setWordWrap(true);
    telLayout->addWidget(m_telemetryLabel);

    m_chart = new TelemetryChartWidget(telGroup);
    telLayout->addWidget(m_chart);
    rightLayout->addWidget(telGroup);

    rightLayout->addStretch(1);
    rightScroll->setWidget(rightContainer);
    rightDock->setWidget(rightScroll);
    addDockWidget(Qt::RightDockWidgetArea, rightDock);

    // Status bar
    m_hoverStatusLabel = new QLabel("Ready");
    m_hoverStatusLabel->setStyleSheet("font-family: monospace;");
    statusBar()->addWidget(m_hoverStatusLabel, 1);

    auto* hintLabel = new QLabel("Drag: Orbit | Right-Drag: Pan | Scroll: Zoom | WASD: Drive | F: Fit | O: Origin (0,0) | G: Focus | 1-4: Cam | P: Pause | R: Reset");
    hintLabel->setStyleSheet("color: #9aa5b4;");
    statusBar()->addPermanentWidget(hintLabel);
}

void MainWindow::setupMenusAndToolbar() {
    auto* fileMenu = menuBar()->addMenu("&File");
    fileMenu->addAction("&Open CRG File...", QKeySequence::Open,
                        this, &MainWindow::onOpenFileDialog);
    fileMenu->addAction("&Compare CRG Overlay...", this, &MainWindow::onCompareFileDialog);

    auto* sampleMenu = fileMenu->addMenu("Open &Sample CRG");
    populateSampleMenu(sampleMenu);

    fileMenu->addSeparator();
    fileMenu->addAction("E&xit", QKeySequence::Quit, this, &QWidget::close);

    auto* viewMenu = menuBar()->addMenu("&View");
    viewMenu->addAction("Fit Road in View (F)", this, [this]() { m_renderer->fitRoadInView(); });
    viewMenu->addAction("Focus World Origin (0,0) (O)", this, [this]() { m_renderer->focusOnWorldOrigin(); });
    viewMenu->addAction("Focus Active Object (G)", this, [this]() { m_renderer->focusOnActiveObject(); });

    auto* simMenu = menuBar()->addMenu("&Simulation");
    simMenu->addAction("Spawn Small Car", this, &MainWindow::onSpawnCar);
    simMenu->addAction("Spawn Bike", this, &MainWindow::onSpawnBike);
    simMenu->addAction("Spawn Probe Ball", this, &MainWindow::onSpawnBall);
    simMenu->addSeparator();
    simMenu->addAction("Spawn Bike @(0,0) -X (Straight-Line)", this, [this]() {
        onSpawnWorldPose(SimObjectType::Bike, 0.0, 0.0, 180.0, DriveMode::StraightLine);
    });
    simMenu->addAction("Reset All Objects (R)", this, [this]() {
        m_sim.resetAllObjects();
        onSimulationUpdated();
    });

    auto* toolbar = addToolBar("Main Toolbar");
    toolbar->setMovable(false);

    toolbar->addAction("Open CRG", this, &MainWindow::onOpenFileDialog);
    toolbar->addAction("Compare CRG", this, &MainWindow::onCompareFileDialog);
    toolbar->addSeparator();
    toolbar->addAction("Fit Road [F]", this, [this]() { m_renderer->fitRoadInView(); });
    toolbar->addAction("Origin (0,0) [O]", this, [this]() { m_renderer->focusOnWorldOrigin(); });
    toolbar->addAction("Focus Object [G]", this, [this]() { m_renderer->focusOnActiveObject(); });
    toolbar->addSeparator();

    toolbar->addWidget(new QLabel(" Camera: ", toolbar));
    m_cameraCombo = new QComboBox(toolbar);
    m_cameraCombo->addItem("Orbit [1]");
    m_cameraCombo->addItem("Chase [2]");
    m_cameraCombo->addItem("Wheel Side [3]");
    m_cameraCombo->addItem("Top-Down [4]");
    connect(m_cameraCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int idx) {
                if (!m_updatingUi) {
                    m_renderer->setCameraMode(static_cast<CameraMode>(idx));
                }
            });
    toolbar->addWidget(m_cameraCombo);

    toolbar->addSeparator();
    m_playPauseBtn = new QPushButton("Pause [P]", toolbar);
    connect(m_playPauseBtn, &QPushButton::clicked, this, &MainWindow::onPlayPauseClicked);
    toolbar->addWidget(m_playPauseBtn);

    auto* resetBtn = new QPushButton("Reset [R]", toolbar);
    connect(resetBtn, &QPushButton::clicked, this, [this]() {
        m_sim.resetAllObjects();
        onSimulationUpdated();
    });
    toolbar->addWidget(resetBtn);
}

void MainWindow::populateSampleMenu(QMenu* sampleMenu) {
    QStringList searchBases = {
        QDir::currentPath(),
        QCoreApplication::applicationDirPath(),
        QDir(QCoreApplication::applicationDirPath()).filePath(".."),
        QDir(QCoreApplication::applicationDirPath()).filePath("../.."),
        QDir(QCoreApplication::applicationDirPath()).filePath("../../..")
    };

    QStringList subdirs = {"crg-txt", "crg-bin", "data/Delivery_03-12-2026"};
    QStringList foundDirs;

    for (const QString& base : searchBases) {
        for (const QString& sub : subdirs) {
            QDir d(QDir(base).filePath(sub));
            if (d.exists()) {
                QString canon = d.canonicalPath();
                if (!foundDirs.contains(canon)) {
                    foundDirs.append(canon);
                }
            }
        }
    }

    if (foundDirs.isEmpty()) {
        auto* none = sampleMenu->addAction("(No sample directories found)");
        none->setEnabled(false);
        return;
    }

    for (const QString& dirPath : foundDirs) {
        QDir dir(dirPath);
        QStringList crgs = dir.entryList(QStringList() << "*.crg", QDir::Files, QDir::Name);
        if (crgs.isEmpty()) continue;

        QMenu* sub = sampleMenu->addMenu(dir.dirName());
        for (const QString& f : crgs) {
            QString full = dir.filePath(f);
            QFileInfo fi(full);
            double mb = fi.size() / (1024.0 * 1024.0);
            QString label = (mb >= 1.0)
                                ? QString("%1 (%2 MB)").arg(f).arg(mb, 0, 'f', 1)
                                : QString("%1 (%2 KB)").arg(f).arg(fi.size() / 1024);
            sub->addAction(label, this, [this, full]() {
                if (openCrgFile(full)) {
                    onSpawnCar();
                }
            });
        }
    }
}

QString MainWindow::findDefaultSampleFile() const {
    QStringList candidates = {
        "crg-txt/handmade_curved_banked_sloped.crg",
        "../crg-txt/handmade_curved_banked_sloped.crg",
        "../../crg-txt/handmade_curved_banked_sloped.crg",
        "../../../crg-txt/handmade_curved_banked_sloped.crg"
    };
    QStringList roots = {
        QDir::currentPath(),
        QCoreApplication::applicationDirPath()
    };
    for (const QString& r : roots) {
        for (const QString& c : candidates) {
            QString full = QDir(r).filePath(c);
            if (QFileInfo::exists(full)) {
                return QFileInfo(full).canonicalFilePath();
            }
        }
    }
    return {};
}

bool MainWindow::openCrgFile(const QString& filePath) {
    QApplication::setOverrideCursor(Qt::WaitCursor);
    m_sim.clearObjects();

    auto modsMode = static_cast<ModsApplyMode>(m_modsModeCombo->currentIndex());
    std::string err;
    bool ok = m_road.loadFromFile(filePath.toStdString(), err, modsMode);

    if (ok && m_rawGhostChk->isChecked()) {
        std::string gErr;
        m_road.buildRawGhostFromCurrent(gErr);
    }

    QApplication::restoreOverrideCursor();

    if (!ok) {
        QMessageBox::critical(this, "Error Loading CRG", QString::fromStdString(err));
        refreshRoadInfoUi();
        refreshModsCompareUi();
        refreshObjectListUi();
        return false;
    }

    m_updatingUi = true;
    m_meshScopeCombo->setCurrentIndex(0);
    m_rebuildPatchBtn->setEnabled(false);
    m_updatingUi = false;

    m_renderer->uploadRoadMesh();
    m_renderer->fitRoadInView();

    setWindowTitle(QString("mviewCRG — %1").arg(QString::fromStdString(m_road.info().fileName)));
    refreshRoadInfoUi();
    refreshModsCompareUi();
    refreshObjectListUi();
    onSimulationUpdated();
    return true;
}

QString MainWindow::pickCrgFileDialog(const QString& title, const QString& startDir) {
    m_renderer->setRenderLoopActive(false);

    QFileDialog dlg(this, title, startDir,
                    "OpenCRG Files (*.crg *.CRG);;All Files (*)");
    dlg.setFileMode(QFileDialog::ExistingFile);
    dlg.setAcceptMode(QFileDialog::AcceptOpen);
    dlg.setOption(QFileDialog::DontUseNativeDialog, true);

    QString path;
    if (dlg.exec() == QDialog::Accepted && !dlg.selectedFiles().isEmpty()) {
        path = dlg.selectedFiles().first();
    }

    m_renderer->setRenderLoopActive(true);
    return path;
}

void MainWindow::onOpenFileDialog() {
    QString startDir = m_road.isLoaded()
                           ? QFileInfo(QString::fromStdString(m_road.info().filePath)).absolutePath()
                           : QDir::currentPath();
    QString path = pickCrgFileDialog("Open OpenCRG File", startDir);
    if (!path.isEmpty()) {
        if (openCrgFile(path)) {
            onSpawnCar();
        }
    }
}

void MainWindow::onModsModeChanged(int idx) {
    if (m_updatingUi || !m_road.isLoaded()) return;

    struct SavedObj {
        SimObjectType type;
        bool byWorld;
        double u, v;
        double x, y, yaw;
        DriveMode mode;
    };
    std::vector<SavedObj> saved;
    for (const auto& obj : m_sim.objects()) {
        saved.push_back({obj.type, obj.spawnedByWorldPose, obj.spawnU, obj.spawnV,
                         obj.spawnX, obj.spawnY, obj.spawnYaw, obj.driveMode});
    }

    QApplication::setOverrideCursor(Qt::WaitCursor);
    m_sim.clearObjects();

    std::string err;
    auto mode = static_cast<ModsApplyMode>(idx);
    bool ok = m_road.reloadModsMode(mode, err);
    if (ok && m_rawGhostChk->isChecked()) {
        std::string gErr;
        m_road.buildRawGhostFromCurrent(gErr);
    }
    QApplication::restoreOverrideCursor();

    if (!ok) {
        QMessageBox::critical(this, "Error Reloading CRG", QString::fromStdString(err));
        return;
    }

    for (const auto& s : saved) {
        if (s.byWorld) {
            m_sim.spawnObjectAtWorldPose(s.type, s.x, s.y, s.yaw, s.mode);
        } else {
            m_sim.spawnObject(s.type, s.u, s.v, s.mode);
        }
    }

    m_renderer->uploadRoadMesh();
    m_renderer->fitRoadInView();
    refreshRoadInfoUi();
    refreshModsCompareUi();
    refreshObjectListUi();
    syncControlsToActiveObject();
    onSimulationUpdated();
}

void MainWindow::onRawGhostToggled(bool checked) {
    if (m_updatingUi || !m_road.isLoaded()) return;

    if (checked) {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        std::string err;
        bool ok = m_road.buildRawGhostFromCurrent(err);
        QApplication::restoreOverrideCursor();
        if (!ok) {
            QMessageBox::warning(this, "Raw Ghost Error", QString::fromStdString(err));
            m_updatingUi = true;
            m_rawGhostChk->setChecked(false);
            m_updatingUi = false;
            return;
        }
    } else {
        m_road.clearCompare();
    }

    m_renderer->uploadCompareMesh();
    m_renderer->fitRoadInView();
    refreshModsCompareUi();
}

void MainWindow::onCompareFileDialog() {
    if (!m_road.isLoaded()) {
        QMessageBox::information(this, "Compare CRG", "Load a primary CRG file first.");
        return;
    }

    QString startDir = QFileInfo(QString::fromStdString(m_road.info().filePath)).absolutePath();
    QString path = pickCrgFileDialog("Select Comparison OpenCRG File", startDir);
    if (path.isEmpty()) return;

    m_updatingUi = true;
    m_rawGhostChk->setChecked(false);
    m_updatingUi = false;

    QApplication::setOverrideCursor(Qt::WaitCursor);
    std::string err;
    bool ok = m_road.loadCompareFromFile(path.toStdString(), ModsApplyMode::FileModsOnly, err);
    QApplication::restoreOverrideCursor();

    if (!ok) {
        QMessageBox::warning(this, "Compare CRG Error", QString::fromStdString(err));
        return;
    }

    m_renderer->uploadCompareMesh();
    m_renderer->fitRoadInView();
    refreshModsCompareUi();
}

void MainWindow::onClearCompare() {
    m_updatingUi = true;
    m_rawGhostChk->setChecked(false);
    m_updatingUi = false;

    m_road.clearCompare();
    m_renderer->uploadCompareMesh();
    refreshModsCompareUi();
}

void MainWindow::onMeshScopeChanged() {
    if (m_updatingUi || !m_road.isLoaded()) return;

    int idx = m_meshScopeCombo->currentIndex();
    m_rebuildPatchBtn->setEnabled(idx >= 2);

    uint32_t budget = 360000;
    bool customWin = false;
    double wMin = m_road.info().uMin;
    double wMax = m_road.info().uMax;

    double focusU = m_road.info().uMin + 10.0;
    if (const SimObject* obj = m_sim.activeObject()) {
        focusU = std::clamp(obj->u, m_road.info().uMin, m_road.info().uMax);
    }

    if (idx == 0) {
        budget = 360000;
    } else if (idx == 1) {
        budget = 800000;
    } else if (idx == 2) {
        budget = 450000;
        customWin = true;
        wMin = focusU - 25.0;
        wMax = focusU + 25.0;
    } else if (idx == 3) {
        budget = 450000;
        customWin = true;
        wMin = focusU - 10.0;
        wMax = focusU + 10.0;
    }

    QApplication::setOverrideCursor(Qt::WaitCursor);
    m_road.rebuildMesh(budget, customWin, wMin, wMax);
    m_renderer->uploadRoadMesh();
    QApplication::restoreOverrideCursor();
    refreshRoadInfoUi();
}

void MainWindow::onSpawnCar() {
    if (!m_road.isLoaded()) return;
    const auto& info = m_road.info();
    double uSpan = std::max(0.1, info.uMax - info.uMin);
    double u = info.uMin + std::min(uSpan * 0.85, 2.0 + 3.2 * static_cast<double>(m_sim.objects().size()));
    double v = std::clamp(0.0, info.vMin, info.vMax);
    m_sim.spawnObject(SimObjectType::Car, u, v, DriveMode::AutoCruise);
    refreshObjectListUi();
    syncControlsToActiveObject();
    m_renderer->setFocus();
}

void MainWindow::onSpawnBike() {
    if (!m_road.isLoaded()) return;
    const auto& info = m_road.info();
    double uSpan = std::max(0.1, info.uMax - info.uMin);
    double u = info.uMin + std::min(uSpan * 0.85, 2.0 + 3.2 * static_cast<double>(m_sim.objects().size()));
    double v = std::clamp(0.0, info.vMin, info.vMax);
    m_sim.spawnObject(SimObjectType::Bike, u, v, DriveMode::AutoCruise);
    refreshObjectListUi();
    syncControlsToActiveObject();
    m_renderer->setFocus();
}

void MainWindow::onSpawnBall() {
    if (!m_road.isLoaded()) return;
    const auto& info = m_road.info();
    double uSpan = std::max(0.1, info.uMax - info.uMin);
    double u = info.uMin + std::min(uSpan * 0.85, 2.0 + 3.2 * static_cast<double>(m_sim.objects().size()));
    double v = std::clamp(0.0, info.vMin, info.vMax);
    m_sim.spawnObject(SimObjectType::Ball, u, v, DriveMode::AutoCruise);
    refreshObjectListUi();
    syncControlsToActiveObject();
    m_renderer->setFocus();
}

void MainWindow::onSpawnWorldPose(SimObjectType type, double x, double y, double headingDeg, DriveMode mode) {
    if (!m_road.isLoaded()) return;
    double yawRad = headingDeg * (kPi / 180.0);
    m_sim.spawnObjectAtWorldPose(type, x, y, yawRad, mode);
    refreshObjectListUi();
    syncControlsToActiveObject();
    m_renderer->focusOnActiveObject();
    onSimulationUpdated();
    m_renderer->setFocus();
}

void MainWindow::onSpawnAtEnd() {
    if (!m_road.isLoaded()) return;
    const auto& info = m_road.info();
    double uSpawn = std::max(info.uMin, info.uMax - 0.5);
    double vSpawn = std::clamp(0.0, info.vMin, info.vMax);
    m_sim.spawnObject(SimObjectType::Bike, uSpawn, vSpawn, DriveMode::StraightLine);
    refreshObjectListUi();
    syncControlsToActiveObject();
    m_renderer->focusOnActiveObject();
    onSimulationUpdated();
    m_renderer->setFocus();
}

void MainWindow::onDeleteSelectedObject() {
    int id = m_sim.activeObjectId();
    if (id >= 0) {
        m_sim.removeObject(id);
        refreshObjectListUi();
        syncControlsToActiveObject();
        onSimulationUpdated();
    }
}

void MainWindow::onClearObjects() {
    m_sim.clearObjects();
    refreshObjectListUi();
    syncControlsToActiveObject();
    onSimulationUpdated();
}

void MainWindow::onObjectSelectionChanged() {
    if (m_updatingUi) return;
    auto* item = m_objectList->currentItem();
    if (!item) return;
    int id = item->data(Qt::UserRole).toInt();
    m_sim.setActiveObjectId(id);
    syncControlsToActiveObject();
    onSimulationUpdated();
}

void MainWindow::onClickToSpawnToggled(bool checked) {
    auto type = static_cast<SimObjectType>(m_clickSpawnTypeCombo->currentIndex());
    m_renderer->setClickToSpawn(checked, type);
}

void MainWindow::onRoadPointPicked(double u, double v, double x, double y, double z, bool spawned) {
    if (spawned) {
        refreshObjectListUi();
        syncControlsToActiveObject();
        onSimulationUpdated();
        m_hoverStatusLabel->setText(
            QString("Spawned object at u=%1 m, v=%2 m (x=%3, y=%4, z=%5)")
                .arg(u, 0, 'f', 2).arg(v, 0, 'f', 2)
                .arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(z, 0, 'f', 4));
    } else {
        m_hoverStatusLabel->setText(
            QString("Picked Road: u=%1 m, v=%2 m | X=%3, Y=%4, Z=%5 m")
                .arg(u, 0, 'f', 3).arg(v, 0, 'f', 3)
                .arg(x, 0, 'f', 3).arg(y, 0, 'f', 3).arg(z, 0, 'f', 5));
    }
}

void MainWindow::onHoverCoordinatesChanged(bool valid, double u, double v, double x, double y, double z) {
    if (!valid) return;
    m_hoverStatusLabel->setText(
        QString("u=%1 m, v=%2 m  |  X=%3, Y=%4, Z=%5 m")
            .arg(u, 0, 'f', 3).arg(v, 0, 'f', 3)
            .arg(x, 0, 'f', 3).arg(y, 0, 'f', 3).arg(z, 0, 'f', 4));
}

void MainWindow::onPlayPauseClicked() {
    m_sim.setPaused(!m_sim.isPaused());
    m_playPauseBtn->setText(m_sim.isPaused() ? "Resume [P]" : "Pause [P]");
}

void MainWindow::onSimulationUpdated() {
    if (m_playPauseBtn) {
        m_playPauseBtn->setText(m_sim.isPaused() ? "Resume [P]" : "Pause [P]");
    }

    const SimObject* obj = m_sim.activeObject();
    m_chart->setObject(obj);

    if (!obj) {
        m_telemetryLabel->setText("No active object. Use '+ Small Car', '+ Bike', or World Pose Spawn.");
        return;
    }

    constexpr double kRad2Deg = 180.0 / kPi;
    QString domainStr;
    if (!m_road.isLoaded()) {
        domainStr = "N/A";
    } else if (obj->inCoreU && obj->inCoreV) {
        domainStr = "IN CRG CORE";
    } else {
        const auto& info = m_road.info();
        if (!obj->inCoreU && obj->u < info.uMin) {
            domainStr = "OUTSIDE U (u < uMin: EXTRAPOLATED!)";
        } else if (!obj->inCoreU && obj->u > info.uMax) {
            domainStr = "OUTSIDE U (u > uMax: EXTRAPOLATED!)";
        } else {
            domainStr = "OUTSIDE V (v out of width!)";
        }
    }

    QString headingWarn = (std::abs(obj->headingDeltaDeg) > 120.0) ? " [REVERSED!]" : "";

    QString wheelsStr;
    if (obj->type == SimObjectType::Car) {
        wheelsStr = QString("Wheels Z [m]:\n  FL=%1%2  FR=%3%4\n  RL=%5%6  RR=%7%8")
                        .arg(obj->wheelGroundZ[0], 0, 'f', 4).arg(obj->wheelValid[0] ? "" : "!")
                        .arg(obj->wheelGroundZ[1], 0, 'f', 4).arg(obj->wheelValid[1] ? "" : "!")
                        .arg(obj->wheelGroundZ[2], 0, 'f', 4).arg(obj->wheelValid[2] ? "" : "!")
                        .arg(obj->wheelGroundZ[3], 0, 'f', 4).arg(obj->wheelValid[3] ? "" : "!");
    } else if (obj->type == SimObjectType::Bike) {
        wheelsStr = QString("Wheels Z [m] (!=out of core):\n  Front=%1%2  Rear=%3%4")
                        .arg(obj->wheelGroundZ[0], 0, 'f', 4).arg(obj->wheelValid[0] ? "" : " [OUT]")
                        .arg(obj->wheelGroundZ[1], 0, 'f', 4).arg(obj->wheelValid[1] ? "" : " [OUT]");
    } else {
        wheelsStr = QString("Contact Z [m]: %1%2")
                        .arg(obj->wheelGroundZ[0], 0, 'f', 4)
                        .arg(obj->wheelValid[0] ? "" : " [OUT]");
    }

    QString text = QString(
        "Object: %1\n"
        "CRG Domain: %2\n"
        "Road (u,v): %3 m, %4 m\n"
        "World (X,Y): %5 m, %6 m\n"
        "Heading: veh=%7° | road=%8° | Δφ=%9°%10\n"
        "Chassis Z: %11 m (Ground: %12 m)\n"
        "Speed: %13 m/s (%14 km/h)\n"
        "Pitch: %15° | Roll/Lean: %16°\n"
        "%17")
        .arg(QString::fromStdString(obj->name))
        .arg(domainStr)
        .arg(obj->u, 0, 'f', 2)
        .arg(obj->v, 0, 'f', 2)
        .arg(obj->x, 0, 'f', 2)
        .arg(obj->y, 0, 'f', 2)
        .arg(obj->yaw * kRad2Deg, 0, 'f', 1)
        .arg(obj->roadPhi * kRad2Deg, 0, 'f', 1)
        .arg(obj->headingDeltaDeg, 0, 'f', 1)
        .arg(headingWarn)
        .arg(obj->z, 0, 'f', 4)
        .arg(obj->roadGroundZ, 0, 'f', 4)
        .arg(obj->speed, 0, 'f', 2)
        .arg(obj->speed * 3.6, 0, 'f', 1)
        .arg(obj->pitch * kRad2Deg, 0, 'f', 2)
        .arg(obj->roll * kRad2Deg, 0, 'f', 2)
        .arg(wheelsStr);

    m_telemetryLabel->setText(text);
}

void MainWindow::refreshRoadInfoUi() {
    if (!m_road.isLoaded()) {
        m_roadInfoLabel->setText("No CRG file loaded.");
        refreshResolutionUi();
        return;
    }

    const auto& info = m_road.info();
    constexpr double kRad2Deg = 180.0 / kPi;
    QString vIncStr = (info.vInc > 1e-9)
                          ? QString("%1 m").arg(info.vInc, 0, 'f', 4)
                          : QString("explicit sections");

    QString txt = QString(
        "File: %1\n"
        "U Range: [%2, %3] m (L=%4 m)\n"
        "V Range: [%5, %6] m (W=%7 m)\n"
        "Start (uMin): (%8, %9, %10) φ=%11°\n"
        "End   (uMax): (%12, %13, %14) φ=%15°\n"
        "Increments: du=%16 m, dv=%17\n"
        "Z Range: [%18, %19] m\n"
        "Closed Track: %20\n"
        "Native Grid: %21 x %22 (%23 pts)\n"
        "Rendered Mesh: %24 x %25 (%26 tris)")
        .arg(QString::fromStdString(info.fileName))
        .arg(info.uMin, 0, 'f', 2).arg(info.uMax, 0, 'f', 2).arg(info.uMax - info.uMin, 0, 'f', 2)
        .arg(info.vMin, 0, 'f', 2).arg(info.vMax, 0, 'f', 2).arg(info.vMax - info.vMin, 0, 'f', 2)
        .arg(info.startX, 0, 'f', 2).arg(info.startY, 0, 'f', 2).arg(info.startZ, 0, 'f', 3)
        .arg(info.startPhi * kRad2Deg, 0, 'f', 1)
        .arg(info.endX, 0, 'f', 2).arg(info.endY, 0, 'f', 2).arg(info.endZ, 0, 'f', 3)
        .arg(info.endPhi * kRad2Deg, 0, 'f', 1)
        .arg(info.uInc, 0, 'f', 4).arg(vIncStr)
        .arg(info.minZ, 0, 'f', 3).arg(info.maxZ, 0, 'f', 3)
        .arg(info.uIsClosed ? "Yes" : "No")
        .arg(info.nativeNu).arg(info.nativeNv).arg(info.nativePointCount)
        .arg(info.meshNu).arg(info.meshNv).arg(info.triangleCount);

    m_roadInfoLabel->setText(txt);
    refreshResolutionUi();
}

void MainWindow::refreshResolutionUi() {
    if (!m_resNativeSpacingLabel) return;

    if (!m_road.isLoaded()) {
        m_resNativeSpacingLabel->setText("-");
        m_resNativeGridLabel->setText("-");
        m_resMeshSpacingLabel->setText("-");
        m_resMeshModeLabel->setText("No CRG file loaded.");
        m_resMeshModeLabel->setStyleSheet("font-family: monospace; font-size: 11px;");
        return;
    }

    const auto& info = m_road.info();
    auto formatStep = [](double m) -> QString {
        if (m <= 1e-9) return QString("variable (explicit)");
        if (m >= 1.0) return QString("%1 m").arg(m, 0, 'f', 3);
        double mm = m * 1000.0;
        int dec = (std::abs(mm - std::round(mm * 10.0) / 10.0) < 0.005) ? 1 : 2;
        return QString("%1 mm").arg(mm, 0, 'f', dec);
    };

    if (info.uInc > 1e-9 && info.vInc > 1e-9) {
        m_resNativeSpacingLabel->setText(
            QString("%1 × %2 (%3 × %4 m)")
                .arg(formatStep(info.uInc), formatStep(info.vInc))
                .arg(info.uInc, 0, 'f', 4)
                .arg(info.vInc, 0, 'f', 4));
    } else {
        m_resNativeSpacingLabel->setText(
            QString("du=%1 | dv=%2")
                .arg(formatStep(info.uInc), formatStep(info.vInc)));
    }

    QString ptsStr = QLocale(QLocale::English).toString(static_cast<qulonglong>(info.nativePointCount));
    QString gridText = QString("%1 × %2 (%3 pts)")
                           .arg(info.nativeNu)
                           .arg(info.nativeNv)
                           .arg(ptsStr);
    if (info.vInc <= 1e-9) {
        gridText += " [est. V]";
    }
    m_resNativeGridLabel->setText(gridText);

    m_resMeshSpacingLabel->setText(
        QString("%1 × %2 (%3 × %4)")
            .arg(formatStep(info.meshDu), formatStep(info.meshDv))
            .arg(info.meshNu)
            .arg(info.meshNv));

    bool nativeU = (info.uInc <= 1e-9) || (info.meshDu <= info.uInc * 1.02 + 1e-6);
    bool nativeV = (info.vInc <= 1e-9) || (info.meshDv <= info.vInc * 1.02 + 1e-6);

    QString detailStr;
    if (nativeU && nativeV) {
        detailStr = QString("1:1 Native | u:[%1, %2] m")
                        .arg(info.meshUMin, 0, 'f', 2)
                        .arg(info.meshUMax, 0, 'f', 2);
        m_resMeshModeLabel->setStyleSheet(
            "font-family: monospace; font-size: 11px; font-weight: bold; color: #38a169;");
    } else {
        QStringList factors;
        if (info.uInc > 1e-9 && info.meshDu > info.uInc * 1.02) {
            factors << QString("U×%1").arg(info.meshDu / info.uInc, 0, 'f', 1);
        }
        if (info.vInc > 1e-9 && info.meshDv > info.vInc * 1.02) {
            factors << QString("V×%1").arg(info.meshDv / info.vInc, 0, 'f', 1);
        }
        detailStr = QString("Downsampled (%1) | u:[%2, %3] m")
                        .arg(factors.join(", "))
                        .arg(info.meshUMin, 0, 'f', 2)
                        .arg(info.meshUMax, 0, 'f', 2);
        m_resMeshModeLabel->setStyleSheet(
            "font-family: monospace; font-size: 11px; font-weight: bold; color: #d69e2e;");
    }
    m_resMeshModeLabel->setText(detailStr);
}

void MainWindow::refreshModsCompareUi() {
    if (!m_road.isLoaded()) {
        m_modsCompareLabel->setText("No CRG file loaded.");
        return;
    }

    const auto& info = m_road.info();
    QString modHeader = info.hasFileModsBlock
                            ? QString::fromStdString(info.fileModsText)
                            : QString("(no $ROAD_CRG_MODS section in file)");
    QString appliedStr = info.modsApplied ? "APPLIED" : "NOT APPLIED (Raw)";
    if (info.modsMode == ModsApplyMode::ForceOpenCrgDefaults && !info.hasFileModsBlock) {
        appliedStr = "OPENCRG DEFAULTS FORCED!";
    }

    QString out = QString("Status: %1\n$ROAD_CRG_MODS:\n%2")
                      .arg(appliedStr)
                      .arg(modHeader);

    if (m_road.hasCompare()) {
        const auto& st = m_road.compareStats();
        constexpr double kRad2Deg = 180.0 / kPi;
        out += QString(
                   "\n\n--- Overlay (Cyan/Magenta) ---\n"
                   "Target: %1\n"
                   "Other Start: (%2, %3) φ=%4°\n"
                   "Other End:   (%5, %6) φ=%7°\n"
                   "ΔStart dist: %8 m | ΔφStart: %9°\n"
                   "ΔEnd dist:   %10 m\n"
                   "Same-(u,v) Max |ΔXY|: %11 m\n"
                   "Same-(u,v) Max |ΔZ|:  %12 m\n"
                   "Same-(u,v) RMS ΔZ:    %13 m")
                   .arg(QString::fromStdString(st.label))
                   .arg(st.otherStartX, 0, 'f', 2).arg(st.otherStartY, 0, 'f', 2)
                   .arg(st.otherStartPhi * kRad2Deg, 0, 'f', 1)
                   .arg(st.otherEndX, 0, 'f', 2).arg(st.otherEndY, 0, 'f', 2)
                   .arg(st.otherEndPhi * kRad2Deg, 0, 'f', 1)
                   .arg(st.startDeltaDist, 0, 'f', 3).arg(st.startDeltaPhiDeg, 0, 'f', 2)
                   .arg(st.endDeltaDist, 0, 'f', 3)
                   .arg(st.maxAbsDeltaXY, 0, 'f', 3)
                   .arg(st.maxAbsDeltaZ, 0, 'f', 5)
                   .arg(st.rmsDeltaZ, 0, 'f', 5);
    }

    m_modsCompareLabel->setText(out);
}

void MainWindow::refreshObjectListUi() {
    m_updatingUi = true;
    m_objectList->clear();
    int activeId = m_sim.activeObjectId();
    int activeRow = -1;
    const auto& objs = m_sim.objects();
    for (size_t i = 0; i < objs.size(); ++i) {
        auto* item = new QListWidgetItem(QString::fromStdString(objs[i].name), m_objectList);
        item->setData(Qt::UserRole, objs[i].id);
        item->setForeground(QColor::fromRgbF(objs[i].colorR, objs[i].colorG, objs[i].colorB));
        if (objs[i].id == activeId) {
            activeRow = static_cast<int>(i);
        }
    }
    if (activeRow >= 0) {
        m_objectList->setCurrentRow(activeRow);
    }
    m_updatingUi = false;
}

void MainWindow::syncControlsToActiveObject() {
    const SimObject* obj = m_sim.activeObject();
    bool hasObj = (obj != nullptr);

    m_autoCruiseRadio->setEnabled(hasObj);
    m_straightLineRadio->setEnabled(hasObj);
    m_manualDriveRadio->setEnabled(hasObj);
    m_speedSlider->setEnabled(hasObj);
    m_laneSlider->setEnabled(hasObj);
    m_scaleSlider->setEnabled(hasObj);

    if (!obj) return;

    m_updatingUi = true;
    m_autoCruiseRadio->setChecked(obj->driveMode == DriveMode::AutoCruise);
    m_straightLineRadio->setChecked(obj->driveMode == DriveMode::StraightLine);
    m_manualDriveRadio->setChecked(obj->driveMode == DriveMode::Manual);

    m_speedSlider->setValue(static_cast<int>(std::round(obj->targetSpeed * 10.0)));
    m_speedLabel->setText(QString("%1 m/s").arg(obj->targetSpeed, 0, 'f', 1));

    int lanePct = 0;
    if (m_road.isLoaded()) {
        const auto& info = m_road.info();
        if (obj->targetLaneV < 0.0 && info.vMin < -1e-6) {
            lanePct = static_cast<int>(std::round(-100.0 * obj->targetLaneV / info.vMin));
        } else if (obj->targetLaneV > 0.0 && info.vMax > 1e-6) {
            lanePct = static_cast<int>(std::round(100.0 * obj->targetLaneV / info.vMax));
        }
    }
    m_laneSlider->setValue(std::clamp(lanePct, -100, 100));
    m_laneLabel->setText(QString("%1 m").arg(obj->targetLaneV, 0, 'f', 2));

    m_scaleSlider->setValue(static_cast<int>(std::round(obj->scale * 10.0)));
    m_scaleLabel->setText(QString("%1x").arg(obj->scale, 0, 'f', 1));
    m_updatingUi = false;
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event) {
    if (event->mimeData()->hasUrls()) {
        for (const QUrl& url : event->mimeData()->urls()) {
            if (url.toLocalFile().endsWith(".crg", Qt::CaseInsensitive)) {
                event->acceptProposedAction();
                return;
            }
        }
    }
}

void MainWindow::dropEvent(QDropEvent* event) {
    for (const QUrl& url : event->mimeData()->urls()) {
        QString file = url.toLocalFile();
        if (file.endsWith(".crg", Qt::CaseInsensitive)) {
            if (openCrgFile(file)) {
                onSpawnCar();
            }
            break;
        }
    }
}
