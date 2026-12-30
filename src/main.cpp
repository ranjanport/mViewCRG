#include "MainWindow.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QPalette>
#include <QStyleFactory>
#include <QSurfaceFormat>

int main(int argc, char* argv[]) {
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    fmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    app.setApplicationName("mviewCRG");
    app.setApplicationVersion("1.0.0");

    // Clean dark engineering theme
    app.setStyle(QStyleFactory::create("Fusion"));
    QPalette dark;
    dark.setColor(QPalette::Window, QColor(34, 38, 46));
    dark.setColor(QPalette::WindowText, QColor(228, 232, 238));
    dark.setColor(QPalette::Base, QColor(24, 27, 33));
    dark.setColor(QPalette::AlternateBase, QColor(38, 42, 50));
    dark.setColor(QPalette::ToolTipBase, QColor(24, 27, 33));
    dark.setColor(QPalette::ToolTipText, QColor(228, 232, 238));
    dark.setColor(QPalette::Text, QColor(228, 232, 238));
    dark.setColor(QPalette::Button, QColor(46, 52, 62));
    dark.setColor(QPalette::ButtonText, QColor(228, 232, 238));
    dark.setColor(QPalette::BrightText, Qt::white);
    dark.setColor(QPalette::Highlight, QColor(58, 130, 215));
    dark.setColor(QPalette::HighlightedText, Qt::white);
    app.setPalette(dark);

    QCommandLineParser parser;
    parser.setApplicationDescription("mviewCRG — OpenCRG 3D Surface Renderer & Vehicle Simulator");
    parser.addHelpOption();
    parser.addVersionOption();
    parser.addPositionalArgument("crg_file", "Optional path to a .crg file to load on startup.");
    parser.process(app);

    QString initialFile;
    const QStringList posArgs = parser.positionalArguments();
    if (!posArgs.isEmpty()) {
        initialFile = posArgs.first();
    }

    MainWindow window(initialFile);
    window.show();

    return app.exec();
}
