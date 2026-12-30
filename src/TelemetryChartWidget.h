#pragma once

#include "Simulation.h"

#include <QWidget>

class TelemetryChartWidget : public QWidget {
    Q_OBJECT
public:
    explicit TelemetryChartWidget(QWidget* parent = nullptr);

    void setObject(const SimObject* obj);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    const SimObject* m_obj = nullptr;
};
