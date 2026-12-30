#pragma once

#include "CrRendererWidget.h"
#include "CrgRoadModel.h"
#include "Simulation.h"
#include "TelemetryChartWidget.h"

#include <QMainWindow>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QRadioButton;
class QSlider;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(const QString& initialFile = QString(), QWidget* parent = nullptr);
    ~MainWindow() override;

    bool openCrgFile(const QString& filePath);

protected:
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;

private slots:
    void onOpenFileDialog();
    void onModsModeChanged(int idx);
    void onRawGhostToggled(bool checked);
    void onCompareFileDialog();
    void onClearCompare();
    void onSpawnCar();
    void onSpawnBike();
    void onSpawnBall();
    void onSpawnWorldPose(SimObjectType type, double x, double y, double headingDeg, DriveMode mode);
    void onSpawnAtEnd();
    void onDeleteSelectedObject();
    void onClearObjects();
    void onObjectSelectionChanged();
    void onClickToSpawnToggled(bool checked);
    void onRoadPointPicked(double u, double v, double x, double y, double z, bool spawned);
    void onHoverCoordinatesChanged(bool valid, double u, double v, double x, double y, double z);
    void onSimulationUpdated();
    void onMeshScopeChanged();
    void onPlayPauseClicked();

private:
    void setupUi();
    void setupMenusAndToolbar();
    void populateSampleMenu(QMenu* sampleMenu);
    void refreshRoadInfoUi();
    void refreshResolutionUi();
    void refreshModsCompareUi();
    void refreshObjectListUi();
    void syncControlsToActiveObject();
    QString findDefaultSampleFile() const;
    QString pickCrgFileDialog(const QString& title, const QString& startDir);

    CrgRoadModel m_road;
    Simulation m_sim;

    CrRendererWidget* m_renderer = nullptr;
    TelemetryChartWidget* m_chart = nullptr;

    // Toolbar controls
    QComboBox* m_cameraCombo = nullptr;
    QPushButton* m_playPauseBtn = nullptr;

    // Active CRG Resolution controls
    QLabel* m_resNativeSpacingLabel = nullptr;
    QLabel* m_resNativeGridLabel = nullptr;
    QLabel* m_resMeshSpacingLabel = nullptr;
    QLabel* m_resMeshModeLabel = nullptr;

    // Road & Mods / Comparison controls
    QLabel* m_roadInfoLabel = nullptr;
    QComboBox* m_modsModeCombo = nullptr;
    QCheckBox* m_rawGhostChk = nullptr;
    QCheckBox* m_showCompareChk = nullptr;
    QLabel* m_modsCompareLabel = nullptr;

    QComboBox* m_colorModeCombo = nullptr;
    QSlider* m_zExagSlider = nullptr;
    QLabel* m_zExagLabel = nullptr;
    QCheckBox* m_wireframeChk = nullptr;
    QCheckBox* m_gridChk = nullptr;
    QCheckBox* m_refLineChk = nullptr;
    QCheckBox* m_contactMarkersChk = nullptr;
    QComboBox* m_meshScopeCombo = nullptr;
    QPushButton* m_rebuildPatchBtn = nullptr;

    // Spawn & Sim controls
    QPushButton* m_clickSpawnBtn = nullptr;
    QComboBox* m_clickSpawnTypeCombo = nullptr;
    QDoubleSpinBox* m_worldSpawnX = nullptr;
    QDoubleSpinBox* m_worldSpawnY = nullptr;
    QDoubleSpinBox* m_worldSpawnHeadingDeg = nullptr;
    QListWidget* m_objectList = nullptr;

    QRadioButton* m_autoCruiseRadio = nullptr;
    QRadioButton* m_straightLineRadio = nullptr;
    QRadioButton* m_manualDriveRadio = nullptr;
    QSlider* m_speedSlider = nullptr;
    QLabel* m_speedLabel = nullptr;
    QSlider* m_laneSlider = nullptr;
    QLabel* m_laneLabel = nullptr;
    QSlider* m_scaleSlider = nullptr;
    QLabel* m_scaleLabel = nullptr;
    QCheckBox* m_loopEndChk = nullptr;
    QSlider* m_timeScaleSlider = nullptr;
    QLabel* m_timeScaleLabel = nullptr;

    // Telemetry & status
    QLabel* m_telemetryLabel = nullptr;
    QLabel* m_hoverStatusLabel = nullptr;

    bool m_updatingUi = false;
};
