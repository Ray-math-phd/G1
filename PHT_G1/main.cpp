#include "AppStyle.h"
#include "MainWindow.h"

#include <QApplication>
#include <QSurfaceFormat>

int main(int argc, char* argv[])
{
    // 仅 depth/stencil/MSAA；勿在此强制 GL 版本/Profile（你本机曾出现 0xC0000374 堆损坏）。
    QSurfaceFormat fmt;
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    fmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    applyDarkFusionTheme(app);

    MainWindow mainWindow;
    mainWindow.show();

    return app.exec();
}
