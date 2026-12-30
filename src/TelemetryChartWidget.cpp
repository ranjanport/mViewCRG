#include "TelemetryChartWidget.h"

#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

TelemetryChartWidget::TelemetryChartWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumHeight(130);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

void TelemetryChartWidget::setObject(const SimObject* obj) {
    m_obj = obj;
    update();
}

void TelemetryChartWidget::paintEvent(QPaintEvent* /*event*/) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const QRectF r = rect().adjusted(2, 2, -2, -2);
    p.fillRect(r, QColor(20, 24, 30));
    p.setPen(QColor(55, 65, 78));
    p.drawRect(r);

    // Grid lines
    p.setPen(QPen(QColor(42, 48, 58), 1, Qt::DashLine));
    for (int i = 1; i < 4; ++i) {
        double y = r.top() + r.height() * i / 4.0;
        p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y));
    }

    if (!m_obj || m_obj->telemetry.size() < 2) {
        p.setPen(QColor(135, 145, 160));
        p.drawText(r, Qt::AlignCenter, "Spawn an object to view\nlive wheel & suspension profile");
        return;
    }

    const auto& tel = m_obj->telemetry;
    double restHeight = (m_obj->type == SimObjectType::Bike ? 0.34 : (m_obj->type == SimObjectType::Ball ? 0.30 : 0.28)) * m_obj->scale;

    // Auto-scale around recent window
    double minVal = 1e9, maxVal = -1e9;
    for (const auto& s : tel) {
        double c = s.chassisZ - restHeight;
        minVal = std::min({minVal, s.frontGroundZ, s.rearGroundZ, c});
        maxVal = std::max({maxVal, s.frontGroundZ, s.rearGroundZ, c});
    }
    double span = maxVal - minVal;
    if (span < 0.01) {
        double mid = 0.5 * (minVal + maxVal);
        minVal = mid - 0.005;
        maxVal = mid + 0.005;
        span = 0.01;
    } else {
        double pad = span * 0.15;
        minVal -= pad;
        maxVal += pad;
        span = maxVal - minVal;
    }

    auto mapX = [&](size_t idx) -> double {
        return r.left() + 6.0 + (r.width() - 12.0) * (static_cast<double>(idx) / (tel.size() - 1));
    };
    auto mapY = [&](double val) -> double {
        double norm = (val - minVal) / span;
        return r.bottom() - 6.0 - (r.height() - 22.0) * norm;
    };

    QPainterPath pathFront, pathRear, pathChassis;
    for (size_t i = 0; i < tel.size(); ++i) {
        double x = mapX(i);
        double yf = mapY(tel[i].frontGroundZ);
        double yr = mapY(tel[i].rearGroundZ);
        double yc = mapY(tel[i].chassisZ - restHeight);
        if (i == 0) {
            pathFront.moveTo(x, yf);
            pathRear.moveTo(x, yr);
            pathChassis.moveTo(x, yc);
        } else {
            pathFront.lineTo(x, yf);
            pathRear.lineTo(x, yr);
            pathChassis.lineTo(x, yc);
        }
    }

    p.setPen(QPen(QColor(80, 195, 255), 1.6));
    p.drawPath(pathFront);

    if (m_obj->type != SimObjectType::Ball) {
        p.setPen(QPen(QColor(255, 165, 65), 1.5));
        p.drawPath(pathRear);
    }

    p.setPen(QPen(QColor(115, 235, 130), 2.0));
    p.drawPath(pathChassis);

    // Legend & scale readout
    p.setFont(QFont("Monospace", 8));
    p.setPen(QColor(80, 195, 255));
    p.drawText(QPointF(r.left() + 6, r.top() + 13), "Front Z");
    if (m_obj->type != SimObjectType::Ball) {
        p.setPen(QColor(255, 165, 65));
        p.drawText(QPointF(r.left() + 58, r.top() + 13), "Rear Z");
    }
    p.setPen(QColor(115, 235, 130));
    p.drawText(QPointF(r.left() + 106, r.top() + 13), "Chassis");

    p.setPen(QColor(180, 190, 205));
    p.drawText(QRectF(r.left(), r.top() + 3, r.width() - 6, 14),
               Qt::AlignRight,
               QString("span %1 mm").arg(span * 1000.0, 0, 'f', 1));
}
