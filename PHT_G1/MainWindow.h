#pragma once

#include <QMainWindow>

class MeshViewport;
class QPlainTextEdit;
class QTreeWidget;
class QTreeWidgetItem;

class MainWindow final : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);

private slots:
    void onResetView();
    void onWireframeToggled(bool on);
    void onFrameStats(double fps);
    void onOpenModel();
    void onLayersItemChanged(QTreeWidgetItem* item, int column);
    void onLayersContextMenu(const QPoint& pos);

private:
    void addImportedModelLayerUi(const QString& filePath, int meshId);
    void addParamUvLayerUi(QTreeWidgetItem* modelRoot, int paramMeshId, const QString& title);
    void addBezierRepresentationLayerUi(QTreeWidgetItem* modelRoot, int fitMeshId, int ctrlMeshId, const QString& title);
    void setupDemoTwoPatchLayers();

    MeshViewport* viewport_ = nullptr;
    QTreeWidget* layersTree_ = nullptr;
    QPlainTextEdit* logEdit_ = nullptr;

    QTreeWidgetItem* itemDemoMesh_ = nullptr;

    bool demoTwoPatchLayersDone_ = false;
};
