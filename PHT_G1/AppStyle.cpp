#include "AppStyle.h"

#include <QApplication>
#include <QFont>
#include <QPalette>
#include <QStyleFactory>

void applyDarkFusionTheme(QApplication& app)
{
    app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));

    constexpr int bgR = 40;
    constexpr int bgG = 42;
    constexpr int bgB = 46;
    constexpr int panelR = 32;
    constexpr int panelG = 34;
    constexpr int panelB = 38;

    QPalette pal;
    pal.setColor(QPalette::Window, QColor(panelR, panelG, panelB));
    pal.setColor(QPalette::WindowText, Qt::white);
    pal.setColor(QPalette::Base, QColor(bgR, bgG, bgB));
    pal.setColor(QPalette::AlternateBase, QColor(panelR, panelG, panelB));
    pal.setColor(QPalette::ToolTipBase, QColor(50, 52, 58));
    pal.setColor(QPalette::ToolTipText, Qt::white);
    pal.setColor(QPalette::Text, Qt::white);
    pal.setColor(QPalette::Button, QColor(panelR, panelG, panelB));
    pal.setColor(QPalette::ButtonText, Qt::white);
    pal.setColor(QPalette::BrightText, Qt::red);
    pal.setColor(QPalette::Highlight, QColor(0, 122, 204));
    pal.setColor(QPalette::HighlightedText, Qt::white);
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(160, 160, 160));
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(160, 160, 160));
    app.setPalette(pal);

    QFont font(QStringLiteral("Segoe UI"));
    font.setPointSize(10);
    app.setFont(font);
}
