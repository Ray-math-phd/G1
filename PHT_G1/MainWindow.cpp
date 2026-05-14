#include "MainWindow.h"

#include "MeshViewport.h"
#include "ParameterizationDialog.h"
#include "BezierRepresentationDialog.h"
#include "BezierRepresentationRequest.h"
#include "BarycentricParameterizationRequest.h"
#include "DemoBezierG0.h"
#include "DemoBezierG1.h"
#include "DemoBezierG1LinearBeta.h"
#include "DemoBezierG1ThreePatchConst.h"
#include "DemoBezierG1FourPatchConst.h"

#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QSize>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QTreeWidgetItem>

#include <utility>
#include <unordered_set>
#include <vector>

namespace {

constexpr int kRoleDemo = 1;
constexpr int kRoleImportSolid = 2;
constexpr int kRoleImportEdges = 3;
constexpr int kRoleImportPoints = 4;
constexpr int kRoleImportModelRoot = 20;
constexpr int kRoleParamUvGroup = 21;
constexpr int kRoleBezierGroup = 22;
constexpr int kRoleDemoTopLevel = 40;
constexpr int kRoleDemoBigLayerRadio = 41;
constexpr int kRoleDemoSubDemoRadio = 42;
// Qt::UserRole 在部分 MSVC + constexpr 组合下会触发 C2131，故不用 constexpr。
static const int kMeshIdRole = static_cast<int>(Qt::UserRole) + 1;

static void setItemCheckable(QTreeWidgetItem* item, Qt::CheckState state, int role, int meshId = 0)
{
    item->setFlags((item->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsEnabled) & ~Qt::ItemIsAutoTristate);
    item->setCheckState(0, state);
    item->setData(0, Qt::UserRole, role);
    if (meshId > 0) {
        item->setData(0, kMeshIdRole, meshId);
    }
}

static void setDemoRadioGroupItem(QTreeWidgetItem* item, Qt::CheckState state, int role)
{
    item->setFlags((item->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsEnabled) & ~Qt::ItemIsAutoTristate);
    item->setCheckState(0, state);
    item->setData(0, Qt::UserRole, role);
}

static void collectMeshIdsUnderTreeItem(QTreeWidgetItem* root, std::unordered_set<int>* outIds)
{
    if (!root || !outIds) {
        return;
    }
    const int role = root->data(0, Qt::UserRole).toInt();
    if (role == kRoleImportSolid || role == kRoleImportEdges || role == kRoleImportPoints) {
        const int mid = root->data(0, kMeshIdRole).toInt();
        if (mid > 0) {
            outIds->insert(mid);
        }
    }
    for (int i = 0; i < root->childCount(); ++i) {
        collectMeshIdsUnderTreeItem(root->child(i), outIds);
    }
}

static void setMeshesAllChannelsOff(MeshViewport* vp, const std::unordered_set<int>& ids)
{
    if (!vp) {
        return;
    }
    for (int mid : ids) {
        vp->setImportedMeshSolidVisible(mid, false);
        vp->setImportedMeshEdgesVisible(mid, false);
        vp->setImportedMeshPointsVisible(mid, false);
    }
}

static void applySubtreeVisibilityFromLeafCheckboxes(MeshViewport* vp, QTreeWidgetItem* root)
{
    if (!vp || !root) {
        return;
    }
    const int role = root->data(0, Qt::UserRole).toInt();
    const int mid = root->data(0, kMeshIdRole).toInt();
    if (mid > 0) {
        const bool on = root->checkState(0) == Qt::Checked;
        if (role == kRoleImportSolid) {
            vp->setImportedMeshSolidVisible(mid, on);
        } else if (role == kRoleImportEdges) {
            vp->setImportedMeshEdgesVisible(mid, on);
        } else if (role == kRoleImportPoints) {
            vp->setImportedMeshPointsVisible(mid, on);
        }
    }
    for (int i = 0; i < root->childCount(); ++i) {
        applySubtreeVisibilityFromLeafCheckboxes(vp, root->child(i));
    }
}

static void applySubtreeMeshesSolidEdgesOnPointsOff(MeshViewport* vp, QTreeWidgetItem* root)
{
    if (!vp || !root) {
        return;
    }
    std::unordered_set<int> ids;
    collectMeshIdsUnderTreeItem(root, &ids);
    for (int mid : ids) {
        vp->setImportedMeshSolidVisible(mid, true);
        vp->setImportedMeshEdgesVisible(mid, true);
        vp->setImportedMeshPointsVisible(mid, false);
    }
}

static QTreeWidgetItem* findDemoTopFromItem(QTreeWidgetItem* item)
{
    for (QTreeWidgetItem* p = item; p; p = p->parent()) {
        if (p->data(0, Qt::UserRole).toInt() == kRoleDemoTopLevel) {
            return p;
        }
    }
    return nullptr;
}

static void uncheckSiblingItemsWithRole(QTreeWidgetItem* parent, QTreeWidgetItem* except, int role)
{
    if (!parent) {
        return;
    }
    for (int i = 0; i < parent->childCount(); ++i) {
        QTreeWidgetItem* ch = parent->child(i);
        if (ch == except) {
            continue;
        }
        if (ch->data(0, Qt::UserRole).toInt() == role) {
            ch->setCheckState(0, Qt::Unchecked);
        }
    }
}

static void uncheckSubtreeItemsWithRole(QTreeWidgetItem* root, int role)
{
    if (!root) {
        return;
    }
    if (root->data(0, Qt::UserRole).toInt() == role) {
        root->setCheckState(0, Qt::Unchecked);
    }
    for (int i = 0; i < root->childCount(); ++i) {
        uncheckSubtreeItemsWithRole(root->child(i), role);
    }
}

static void syncDemoTreeVisibilityToViewport(MeshViewport* vp, QTreeWidgetItem* demoTop)
{
    if (!vp || !demoTop) {
        return;
    }
    std::unordered_set<int> allDemoMids;
    collectMeshIdsUnderTreeItem(demoTop, &allDemoMids);
    setMeshesAllChannelsOff(vp, allDemoMids);

    for (int i = 0; i < demoTop->childCount(); ++i) {
        QTreeWidgetItem* big = demoTop->child(i);
        if (big->data(0, Qt::UserRole).toInt() != kRoleDemoBigLayerRadio) {
            continue;
        }
        if (big->checkState(0) != Qt::Checked) {
            continue;
        }
        QTreeWidgetItem* chosenSub = nullptr;
        for (int j = 0; j < big->childCount(); ++j) {
            QTreeWidgetItem* ch = big->child(j);
            if (ch->data(0, Qt::UserRole).toInt() == kRoleDemoSubDemoRadio && ch->checkState(0) == Qt::Checked) {
                chosenSub = ch;
                break;
            }
        }
        if (chosenSub) {
            applySubtreeMeshesSolidEdgesOnPointsOff(vp, chosenSub);
        } else {
            applySubtreeVisibilityFromLeafCheckboxes(vp, big);
        }
    }
}

static void collectParamUvLayersFromModelRoot(QTreeWidgetItem* modelRoot,
                                              std::vector<std::pair<int, QString>>* outLayers)
{
    if (!outLayers) {
        return;
    }
    outLayers->clear();
    if (!modelRoot) {
        return;
    }
    for (int i = 0; i < modelRoot->childCount(); ++i) {
        QTreeWidgetItem* ch = modelRoot->child(i);
        if (ch->data(0, Qt::UserRole).toInt() != kRoleParamUvGroup) {
            continue;
        }
        const int mid = ch->data(0, kMeshIdRole).toInt();
        if (mid <= 0) {
            continue;
        }
        outLayers->emplace_back(mid, ch->text(0));
    }
}

static void removeAuxMeshesUnderModelRoot(MeshViewport* vp, QTreeWidgetItem* modelRoot)
{
    if (!vp || !modelRoot) {
        return;
    }
    for (int i = 0; i < modelRoot->childCount(); ++i) {
        QTreeWidgetItem* ch = modelRoot->child(i);
        const int role = ch->data(0, Qt::UserRole).toInt();
        if (role == kRoleParamUvGroup) {
            const int mid = ch->data(0, kMeshIdRole).toInt();
            if (mid > 0) {
                vp->removeImportedMesh(mid);
            }
            continue;
        }
        if (role == kRoleBezierGroup) {
            for (int j = 0; j < ch->childCount(); ++j) {
                QTreeWidgetItem* gc = ch->child(j);
                const int mid = gc->data(0, kMeshIdRole).toInt();
                if (mid > 0) {
                    vp->removeImportedMesh(mid);
                }
            }
        }
    }
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("PHT_G1 — Viewer"));
    resize(1280, 800);

    viewport_ = new MeshViewport(this);
    setCentralWidget(viewport_);

    connect(viewport_, &MeshViewport::frameStatsUpdated, this, &MainWindow::onFrameStats);

    auto* tb = addToolBar(QStringLiteral("View"));
    tb->setMovable(true);
    tb->setIconSize(QSize(20, 20));

    auto* actWire = new QAction(QStringLiteral("Wireframe"), this);
    actWire->setCheckable(true);
    connect(actWire, &QAction::toggled, this, &MainWindow::onWireframeToggled);
    tb->addAction(actWire);

    auto* actZebra = new QAction(QStringLiteral("斑马纹"), this);
    actZebra->setCheckable(true);
    actZebra->setToolTip(QStringLiteral("在实体三角面上叠加条纹（世界空间），便于观察形状；网格与边线不变"));
    connect(actZebra, &QAction::toggled, viewport_, &MeshViewport::setZebraStripe);
    tb->addAction(actZebra);

    auto* actReset = new QAction(QStringLiteral("Reset view"), this);
    connect(actReset, &QAction::triggered, this, &MainWindow::onResetView);
    tb->addAction(actReset);

    QMenu* menuFile = menuBar()->addMenu(QStringLiteral("File"));
    auto* actOpen = new QAction(QStringLiteral("Open…"), this);
    connect(actOpen, &QAction::triggered, this, &MainWindow::onOpenModel);
    menuFile->addAction(actOpen);

    QMenu* menuView = menuBar()->addMenu(QStringLiteral("View"));
    menuView->addAction(tb->toggleViewAction());
    menuView->addSeparator();
    auto* actPickIds = new QAction(QStringLiteral("鼠标下显示顶/面索引"), this);
    actPickIds->setCheckable(true);
    connect(actPickIds, &QAction::toggled, viewport_, &MeshViewport::setShowPrimitiveIdUnderMouse);
    menuView->addAction(actPickIds);

    QMenu* menuHelp = menuBar()->addMenu(QStringLiteral("Help"));
    menuHelp->addAction(QStringLiteral("About"))->setEnabled(false);

    auto* dockLayers = new QDockWidget(QStringLiteral("Layers"), this);
    dockLayers->setObjectName(QStringLiteral("dockLayers"));
    dockLayers->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    layersTree_ = new QTreeWidget(dockLayers);
    layersTree_->setHeaderHidden(true);
    layersTree_->setRootIsDecorated(true);
    layersTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    auto* root = new QTreeWidgetItem(QStringList{QStringLiteral("Scene")});
    layersTree_->addTopLevelItem(root);

    itemDemoMesh_ = new QTreeWidgetItem(root, QStringList{QStringLiteral("Demo mesh")});
    setItemCheckable(itemDemoMesh_, Qt::Unchecked, kRoleDemo);

    root->setExpanded(true);
    dockLayers->setWidget(layersTree_);
    addDockWidget(Qt::LeftDockWidgetArea, dockLayers);

    connect(layersTree_, &QTreeWidget::itemChanged, this, &MainWindow::onLayersItemChanged);
    connect(layersTree_, &QTreeWidget::customContextMenuRequested, this, &MainWindow::onLayersContextMenu);

    auto* dockLog = new QDockWidget(QStringLiteral("Log"), this);
    dockLog->setObjectName(QStringLiteral("dockLog"));
    dockLog->setAllowedAreas(Qt::BottomDockWidgetArea | Qt::TopDockWidgetArea);
    logEdit_ = new QPlainTextEdit(dockLog);
    logEdit_->setReadOnly(true);
    logEdit_->setMaximumBlockCount(500);
    logEdit_->appendPlainText(QStringLiteral("[startup] PHT_G1 viewer ready."));
    dockLog->setWidget(logEdit_);
    addDockWidget(Qt::BottomDockWidgetArea, dockLog);

    QAction* actLayersPanel = dockLayers->toggleViewAction();
    actLayersPanel->setText(QStringLiteral("Layers"));
    menuView->addAction(actLayersPanel);
    QAction* actLogPanel = dockLog->toggleViewAction();
    actLogPanel->setText(QStringLiteral("Log"));
    menuView->addAction(actLogPanel);

    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    statusBar()->showMessage(
        QStringLiteral("Ready — LMB 旋转 (yaw/pitch), Shift+LMB / MMB 平移, RMB 平移, 滚轮缩放"));

    QTimer::singleShot(300, this, [this]() { setupDemoTwoPatchLayers(); });
}

void MainWindow::onOpenModel()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("打开网格"),
        QString(),
        QStringLiteral("CGAL 网格 (*.obj *.off *.ply *.stl);;Wavefront OBJ (*.obj);;All files (*.*)"),
        nullptr,
        QFileDialog::DontUseNativeDialog);
    if (path.isEmpty()) {
        return;
    }

    QString err;
    const int meshId = viewport_->loadObjFile(path, &err);
    if (meshId < 0) {
        QMessageBox::warning(this, QStringLiteral("打开网格"), err);
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[error] %1").arg(err));
        }
        return;
    }

    addImportedModelLayerUi(path, meshId);
    if (logEdit_) {
        logEdit_->appendPlainText(QStringLiteral("[mesh] 已加载: %1").arg(QFileInfo(path).fileName()));
    }
}

void MainWindow::addImportedModelLayerUi(const QString& filePath, int meshId)
{
    if (!layersTree_ || !viewport_ || meshId <= 0) {
        return;
    }

    auto* root = layersTree_->topLevelItem(0);
    if (!root) {
        return;
    }

    layersTree_->blockSignals(true);

    const QString name = QFileInfo(filePath).fileName();
    auto* modelRoot = new QTreeWidgetItem(root, QStringList{name});
    modelRoot->setFlags((modelRoot->flags() | Qt::ItemIsEnabled) & ~Qt::ItemIsUserCheckable);
    modelRoot->setData(0, Qt::UserRole, kRoleImportModelRoot);
    modelRoot->setData(0, kMeshIdRole, meshId);

    auto* itemSolid = new QTreeWidgetItem(modelRoot, QStringList{QStringLiteral("显示模型 (面)")});
    setItemCheckable(itemSolid, Qt::Checked, kRoleImportSolid, meshId);

    auto* itemEdges = new QTreeWidgetItem(modelRoot, QStringList{QStringLiteral("绘制边")});
    setItemCheckable(itemEdges, Qt::Checked, kRoleImportEdges, meshId);

    auto* itemPoints = new QTreeWidgetItem(modelRoot, QStringList{QStringLiteral("绘制顶点")});
    setItemCheckable(itemPoints, Qt::Unchecked, kRoleImportPoints, meshId);

    modelRoot->setExpanded(true);
    root->setExpanded(true);
    layersTree_->blockSignals(false);

    viewport_->setImportedMeshSolidVisible(meshId, itemSolid->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(meshId, itemEdges->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshPointsVisible(meshId, itemPoints->checkState(0) == Qt::Checked);
}

void MainWindow::addParamUvLayerUi(QTreeWidgetItem* modelRoot, int paramMeshId, const QString& title)
{
    if (!layersTree_ || !viewport_ || !modelRoot || paramMeshId <= 0) {
        return;
    }

    layersTree_->blockSignals(true);

    auto* uvGrp = new QTreeWidgetItem(modelRoot, QStringList{title});
    uvGrp->setFlags((uvGrp->flags() | Qt::ItemIsEnabled) & ~Qt::ItemIsUserCheckable);
    uvGrp->setData(0, Qt::UserRole, kRoleParamUvGroup);
    uvGrp->setData(0, kMeshIdRole, paramMeshId);

    auto* itemSolid = new QTreeWidgetItem(uvGrp, QStringList{QStringLiteral("UV 片 (面)")});
    setItemCheckable(itemSolid, Qt::Checked, kRoleImportSolid, paramMeshId);

    auto* itemEdges = new QTreeWidgetItem(uvGrp, QStringList{QStringLiteral("UV 边")});
    setItemCheckable(itemEdges, Qt::Checked, kRoleImportEdges, paramMeshId);

    auto* itemPoints = new QTreeWidgetItem(uvGrp, QStringList{QStringLiteral("UV 顶点")});
    setItemCheckable(itemPoints, Qt::Unchecked, kRoleImportPoints, paramMeshId);

    uvGrp->setExpanded(true);
    modelRoot->setExpanded(true);
    layersTree_->blockSignals(false);

    viewport_->setImportedMeshSolidVisible(paramMeshId, itemSolid->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(paramMeshId, itemEdges->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshPointsVisible(paramMeshId, itemPoints->checkState(0) == Qt::Checked);
}

void MainWindow::addBezierRepresentationLayerUi(QTreeWidgetItem* modelRoot, int fitMeshId, int ctrlMeshId,
                                                const QString& title)
{
    if (!layersTree_ || !viewport_ || !modelRoot || fitMeshId <= 0 || ctrlMeshId <= 0) {
        return;
    }

    layersTree_->blockSignals(true);

    auto* bGrp = new QTreeWidgetItem(modelRoot, QStringList{title});
    bGrp->setFlags((bGrp->flags() | Qt::ItemIsEnabled) & ~Qt::ItemIsUserCheckable);
    bGrp->setData(0, Qt::UserRole, kRoleBezierGroup);
    bGrp->setData(0, kMeshIdRole, 0);

    auto* fitSolid = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 拟合曲面 (面)")});
    setItemCheckable(fitSolid, Qt::Checked, kRoleImportSolid, fitMeshId);

    auto* fitEdges = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 拟合曲面 (边)")});
    setItemCheckable(fitEdges, Qt::Checked, kRoleImportEdges, fitMeshId);

    auto* ctrlSolid = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 控制网格 (面)")});
    setItemCheckable(ctrlSolid, Qt::Checked, kRoleImportSolid, ctrlMeshId);

    auto* ctrlEdges = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 控制网格 (边)")});
    setItemCheckable(ctrlEdges, Qt::Checked, kRoleImportEdges, ctrlMeshId);

    auto* fitPts = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 拟合曲面 (顶点)")});
    setItemCheckable(fitPts, Qt::Unchecked, kRoleImportPoints, fitMeshId);

    auto* ctrlPts = new QTreeWidgetItem(bGrp, QStringList{QStringLiteral("Bezier 控制网格 (顶点)")});
    setItemCheckable(ctrlPts, Qt::Unchecked, kRoleImportPoints, ctrlMeshId);

    bGrp->setExpanded(true);
    modelRoot->setExpanded(true);
    layersTree_->blockSignals(false);

    viewport_->setImportedMeshSolidVisible(fitMeshId, fitSolid->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(fitMeshId, fitEdges->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshPointsVisible(fitMeshId, fitPts->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshSolidVisible(ctrlMeshId, ctrlSolid->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(ctrlMeshId, ctrlEdges->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshPointsVisible(ctrlMeshId, ctrlPts->checkState(0) == Qt::Checked);
}

void MainWindow::onLayersItemChanged(QTreeWidgetItem* item, int column)
{
    if (column != 0 || !viewport_ || !item) {
        return;
    }

    const int role = item->data(0, Qt::UserRole).toInt();
    const bool on = (item->checkState(0) == Qt::Checked);
    const int meshId = item->data(0, kMeshIdRole).toInt();

    switch (role) {
    case kRoleDemo:
        viewport_->setShowDemoMesh(on);
        break;
    case kRoleImportSolid:
        if (meshId > 0) {
            viewport_->setImportedMeshSolidVisible(meshId, on);
        }
        break;
    case kRoleImportEdges:
        if (meshId > 0) {
            viewport_->setImportedMeshEdgesVisible(meshId, on);
        }
        break;
    case kRoleImportPoints:
        if (meshId > 0) {
            viewport_->setImportedMeshPointsVisible(meshId, on);
        }
        break;
    case kRoleDemoBigLayerRadio: {
        QTreeWidgetItem* demoTop = findDemoTopFromItem(item);
        if (!viewport_ || !layersTree_ || !demoTop) {
            break;
        }
        layersTree_->blockSignals(true);
        if (on) {
            for (int i = 0; i < demoTop->childCount(); ++i) {
                QTreeWidgetItem* sib = demoTop->child(i);
                if (sib->data(0, Qt::UserRole).toInt() != kRoleDemoBigLayerRadio) {
                    continue;
                }
                if (sib != item) {
                    sib->setCheckState(0, Qt::Unchecked);
                    uncheckSubtreeItemsWithRole(sib, kRoleDemoSubDemoRadio);
                }
            }
            uncheckSubtreeItemsWithRole(item, kRoleDemoSubDemoRadio);
        } else {
            uncheckSubtreeItemsWithRole(item, kRoleDemoSubDemoRadio);
        }
        layersTree_->blockSignals(false);
        syncDemoTreeVisibilityToViewport(viewport_, demoTop);
        viewport_->update();
        break;
    }
    case kRoleDemoSubDemoRadio: {
        QTreeWidgetItem* folder = item->parent();
        QTreeWidgetItem* demoTop = findDemoTopFromItem(item);
        if (!viewport_ || !layersTree_ || !folder || !demoTop) {
            break;
        }
        layersTree_->blockSignals(true);
        if (on) {
            uncheckSiblingItemsWithRole(folder, item, kRoleDemoSubDemoRadio);
            for (int i = 0; i < demoTop->childCount(); ++i) {
                QTreeWidgetItem* big = demoTop->child(i);
                if (big->data(0, Qt::UserRole).toInt() != kRoleDemoBigLayerRadio) {
                    continue;
                }
                big->setCheckState(0, big == folder ? Qt::Checked : Qt::Unchecked);
            }
            for (int i = 0; i < demoTop->childCount(); ++i) {
                QTreeWidgetItem* big = demoTop->child(i);
                if (big == folder) {
                    continue;
                }
                if (big->data(0, Qt::UserRole).toInt() == kRoleDemoBigLayerRadio) {
                    uncheckSubtreeItemsWithRole(big, kRoleDemoSubDemoRadio);
                }
            }
        }
        layersTree_->blockSignals(false);
        syncDemoTreeVisibilityToViewport(viewport_, demoTop);
        viewport_->update();
        break;
    }
    default:
        break;
    }
}

void MainWindow::onLayersContextMenu(const QPoint& pos)
{
    if (!layersTree_ || !viewport_) {
        return;
    }
    QTreeWidgetItem* item = layersTree_->itemAt(pos);
    if (!item) {
        return;
    }

    const int role = item->data(0, Qt::UserRole).toInt();

    if (role == kRoleBezierGroup) {
        QMenu menu(this);
        QAction* actRm = menu.addAction(QStringLiteral("移除此 Bezier 结果组"));
        QAction* chosen = menu.exec(layersTree_->viewport()->mapToGlobal(pos));
        if (chosen != actRm) {
            return;
        }
        for (int j = 0; j < item->childCount(); ++j) {
            QTreeWidgetItem* gc = item->child(j);
            const int mid = gc->data(0, kMeshIdRole).toInt();
            if (mid > 0) {
                viewport_->removeImportedMesh(mid);
            }
        }
        delete item;
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[layers] 已移除 Bezier 结果组"));
        }
        return;
    }

    if (role == kRoleParamUvGroup) {
        const int paramMeshId = item->data(0, kMeshIdRole).toInt();
        if (paramMeshId <= 0) {
            return;
        }
        QMenu menu(this);
        QAction* actRm = menu.addAction(QStringLiteral("移除此参数化结果"));
        QAction* chosen = menu.exec(layersTree_->viewport()->mapToGlobal(pos));
        if (chosen != actRm) {
            return;
        }
        viewport_->removeImportedMesh(paramMeshId);
        delete item;
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[layers] 已移除参数化网格 id=%1").arg(paramMeshId));
        }
        return;
    }

    if (role != kRoleImportModelRoot) {
        return;
    }
    const int meshId = item->data(0, kMeshIdRole).toInt();
    if (meshId <= 0) {
        return;
    }

    std::vector<std::pair<int, QString>> paramUvLayers;
    collectParamUvLayersFromModelRoot(item, &paramUvLayers);

    QMenu menu(this);
    QAction* actParam = nullptr;
    if (viewport_->importedMeshHasBoundary(meshId)) {
        actParam = menu.addAction(QStringLiteral("参数化…"));
    }
    QAction* actBezier = nullptr;
    if (!paramUvLayers.empty()) {
        actBezier = menu.addAction(QStringLiteral("贝塞尔表示…"));
    }
    if (actParam != nullptr || actBezier != nullptr) {
        menu.addSeparator();
    }
    QAction* actRemove = menu.addAction(QStringLiteral("从场景中移除此模型"));
    QAction* chosen = menu.exec(layersTree_->viewport()->mapToGlobal(pos));
    if (!chosen) {
        return;
    }

    if (chosen == actParam && actParam != nullptr) {
        const int nVert = viewport_->importedMeshVertexCount(meshId);
        std::vector<int> borderIdx;
        std::vector<int> borderOrdered;
        viewport_->importedMeshBoundaryVertexIndices(meshId, &borderIdx);
        viewport_->importedMeshOrderedBorderVertexIndices(meshId, &borderOrdered);
        ParameterizationDialog dlg(meshId, item->text(0), nVert, borderIdx, borderOrdered, this);
        const int r = dlg.exec();
        if (r != QDialog::Accepted) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[param] mesh id=%1 已取消参数化设置").arg(meshId));
            }
            return;
        }

        const BarycentricParameterizationRequest req = dlg.buildRequest();
        QString err;
        const int newId = viewport_->appendBarycentricParameterization(meshId, req, &err);
        if (newId < 0) {
            QMessageBox::warning(
                this,
                QStringLiteral("参数化失败"),
                err.isEmpty() ? QStringLiteral("未知错误。") : err);
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[param][error] mesh=%1 %2").arg(meshId).arg(err));
            }
            return;
        }

        const QString title = req.fixCorners ? QStringLiteral("Barycentric UV（固定角点）")
                                             : QStringLiteral("Barycentric UV（自动角点）");
        addParamUvLayerUi(item, newId, title);
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[param] 完成 mesh=%1 → UV mesh id=%2 fixCorners=%3 "
                                                     "cornerIdx=[%4,%5,%6,%7] Ulen=%8 Vlen=%9 Utrans=%10 Vtrans=%11")
                                          .arg(meshId)
                                          .arg(newId)
                                          .arg(req.fixCorners ? 1 : 0)
                                          .arg(req.cornerVertexIdx[0])
                                          .arg(req.cornerVertexIdx[1])
                                          .arg(req.cornerVertexIdx[2])
                                          .arg(req.cornerVertexIdx[3])
                                          .arg(req.paramULength, 0, 'g', 10)
                                          .arg(req.paramVLength, 0, 'g', 10)
                                          .arg(req.paramUTranslate, 0, 'g', 10)
                                          .arg(req.paramVTranslate, 0, 'g', 10));
        }
        return;
    }

    if (chosen == actBezier && actBezier != nullptr) {
        std::vector<BezierParamUvLayerInfo> bezierLayers;
        bezierLayers.reserve(paramUvLayers.size());
        for (const auto& pr : paramUvLayers) {
            BezierParamUvLayerInfo row;
            row.meshId = pr.first;
            row.title = pr.second;
            if (!viewport_->barycentricRequestForParamUvMesh(pr.first, &row.paramUsed)) {
                row.paramUsed = {};
            }
            bezierLayers.push_back(std::move(row));
        }
        BezierRepresentationDialog dlg(meshId, item->text(0), bezierLayers, this);
        const int br = dlg.exec();
        if (br != QDialog::Accepted) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[bezier] mesh id=%1 已取消贝塞尔表示配置").arg(meshId));
            }
            return;
        }
        const BezierRepresentationRequest breq = dlg.buildRequest();
        int fitId = -1;
        int ctrlId = -1;
        QString berr;
        if (!viewport_->appendBezierTensorRepresentation(breq, &fitId, &ctrlId, &berr)) {
            QMessageBox::warning(this, QStringLiteral("贝塞尔表示"), berr.isEmpty() ? QStringLiteral("未知错误。") : berr);
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[bezier][error] mesh=%1 %2").arg(meshId).arg(berr));
            }
            return;
        }
        const QString btitle =
            QStringLiteral("Bezier（U×V 次数 %1×%2）").arg(breq.uDegree).arg(breq.vDegree);
        addBezierRepresentationLayerUi(item, fitId, ctrlId, btitle);
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[bezier] 完成 source=%1 paramUv=%2 fitId=%3 ctrlId=%4 Udeg=%5 Vdeg=%6")
                                          .arg(meshId)
                                          .arg(breq.paramUvMeshId)
                                          .arg(fitId)
                                          .arg(ctrlId)
                                          .arg(breq.uDegree)
                                          .arg(breq.vDegree));
        }
        return;
    }

    if (chosen != actRemove) {
        return;
    }

    const auto r = QMessageBox::question(
        this,
        QStringLiteral("移除模型"),
        QStringLiteral("确定从场景中移除此模型？将同时移除挂在其下的参数化与 Bezier 等派生结果。该操作不可撤销。"),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (r != QMessageBox::Yes) {
        return;
    }

    removeAuxMeshesUnderModelRoot(viewport_, item);
    viewport_->removeImportedMesh(meshId);
    delete item;
    if (logEdit_) {
        logEdit_->appendPlainText(QStringLiteral("[layers] 已移除模型 id=%1").arg(meshId));
    }
}

void MainWindow::onResetView()
{
    if (viewport_) {
        viewport_->resetCamera();
    }
}

void MainWindow::onWireframeToggled(bool on)
{
    if (viewport_) {
        viewport_->setWireframe(on);
    }
}

void MainWindow::onFrameStats(double fps)
{
    const QString msg = QStringLiteral(
        "FPS: %1   |   LMB 旋转 (yaw/pitch), Shift+LMB / MMB 平移, RMB 平移, 滚轮缩放")
                            .arg(fps, 0, 'f', 1);
    statusBar()->showMessage(msg);
}

void MainWindow::setupDemoTwoPatchLayers()
{
    if (demoTwoPatchLayersDone_ || !viewport_ || !layersTree_) {
        return;
    }

    ObjMeshCpu g0m01;
    ObjMeshCpu g0m12;
    QString err;
    if (!demoG0TwoPatchBuildTwoBezierPatches(g0m01, g0m12, &err)) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g0][error] %1").arg(err));
        }
        demoTwoPatchLayersDone_ = true;
        return;
    }

    QString uploadErr;
    int g0id01 = viewport_->uploadObjMeshCpu(g0m01, &uploadErr, false);
    int g0id12 = viewport_->uploadObjMeshCpu(g0m12, &uploadErr, false);
    if (g0id01 < 0 || g0id12 < 0) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g0][error] 上传失败：%1").arg(uploadErr));
        }
        if (g0id01 > 0) {
            viewport_->removeImportedMesh(g0id01);
        }
        if (g0id12 > 0) {
            viewport_->removeImportedMesh(g0id12);
        }
        demoTwoPatchLayersDone_ = true;
        return;
    }

    ObjMeshCpu g1m01;
    ObjMeshCpu g1m12;
    QString g1Err;
    const bool g1Ok = demoG1TwoPatchConstrainedLeastSquaresBuild(g1m01, g1m12, &g1Err);
    int g1id01 = -1;
    int g1id12 = -1;
    if (!g1Ok) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g1_const][error] %1").arg(g1Err));
        }
    } else {
        g1id01 = viewport_->uploadObjMeshCpu(g1m01, &uploadErr, false);
        g1id12 = viewport_->uploadObjMeshCpu(g1m12, &uploadErr, false);
        if (g1id01 < 0 || g1id12 < 0) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[demo_g1_const][error] 上传失败：%1").arg(uploadErr));
            }
            if (g1id01 > 0) {
                viewport_->removeImportedMesh(g1id01);
            }
            if (g1id12 > 0) {
                viewport_->removeImportedMesh(g1id12);
            }
            g1id01 = g1id12 = -1;
        }
    }

    ObjMeshCpu glbm01;
    ObjMeshCpu glbm12;
    QString glbErr;
    const bool glbOk = demoG1LinearBetaTwoPatchConstrainedLeastSquaresBuild(glbm01, glbm12, &glbErr);
    int glbid01 = -1;
    int glbid12 = -1;
    if (!glbOk) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g1_linear][error] %1").arg(glbErr));
        }
    } else {
        glbid01 = viewport_->uploadObjMeshCpu(glbm01, &uploadErr, false);
        glbid12 = viewport_->uploadObjMeshCpu(glbm12, &uploadErr, false);
        if (glbid01 < 0 || glbid12 < 0) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[demo_g1_linear][error] 上传失败：%1").arg(uploadErr));
            }
            if (glbid01 > 0) {
                viewport_->removeImportedMesh(glbid01);
            }
            if (glbid12 > 0) {
                viewport_->removeImportedMesh(glbid12);
            }
            glbid01 = glbid12 = -1;
        }
    }

    auto* demoTop = new QTreeWidgetItem(QStringList{QStringLiteral("Demo")});
    demoTop->setFlags((demoTop->flags() | Qt::ItemIsEnabled) & ~Qt::ItemIsUserCheckable);
    demoTop->setData(0, Qt::UserRole, kRoleDemoTopLevel);
    layersTree_->addTopLevelItem(demoTop);

    auto* twoPatchRoot = new QTreeWidgetItem(demoTop, QStringList{QStringLiteral("2patch")});
    setDemoRadioGroupItem(twoPatchRoot, Qt::Checked, kRoleDemoBigLayerRadio);

    auto* demoG0 = new QTreeWidgetItem(twoPatchRoot, QStringList{QStringLiteral("demo_g0")});
    setDemoRadioGroupItem(demoG0, Qt::Unchecked, kRoleDemoSubDemoRadio);

    QTreeWidgetItem* demoG1Root = nullptr;
    QTreeWidgetItem* demoG1LinearBetaRoot = nullptr;

    layersTree_->blockSignals(true);
    auto* w01 = new QTreeWidgetItem(demoG0, QStringList{QStringLiteral("Bezier 片 [0,1]×[0,1]（双 5 次）")});
    setItemCheckable(w01, Qt::Checked, kRoleImportSolid, g0id01);
    auto* e01 = new QTreeWidgetItem(demoG0, QStringList{QStringLiteral("片1 边")});
    setItemCheckable(e01, Qt::Checked, kRoleImportEdges, g0id01);

    auto* w12 = new QTreeWidgetItem(demoG0, QStringList{QStringLiteral("Bezier 片 [1,2]×[0,1]（双 5 次）")});
    setItemCheckable(w12, Qt::Checked, kRoleImportSolid, g0id12);
    auto* e12 = new QTreeWidgetItem(demoG0, QStringList{QStringLiteral("片2 边")});
    setItemCheckable(e12, Qt::Checked, kRoleImportEdges, g0id12);
    layersTree_->blockSignals(false);

    if (g1id01 > 0 && g1id12 > 0) {
        layersTree_->blockSignals(true);
        auto* demoG1 = new QTreeWidgetItem(twoPatchRoot, QStringList{QStringLiteral("demo_g1_const")});
        demoG1Root = demoG1;
        setDemoRadioGroupItem(demoG1, Qt::Unchecked, kRoleDemoSubDemoRadio);

        auto* g1w01 = new QTreeWidgetItem(demoG1, QStringList{QStringLiteral("G1 Bezier 片 [0,1]×[0,1]（双 5 次）")});
        setItemCheckable(g1w01, Qt::Checked, kRoleImportSolid, g1id01);
        auto* g1e01 = new QTreeWidgetItem(demoG1, QStringList{QStringLiteral("G1 片1 边")});
        setItemCheckable(g1e01, Qt::Checked, kRoleImportEdges, g1id01);

        auto* g1w12 = new QTreeWidgetItem(demoG1, QStringList{QStringLiteral("G1 Bezier 片 [1,2]×[0,1]（双 5 次）")});
        setItemCheckable(g1w12, Qt::Checked, kRoleImportSolid, g1id12);
        auto* g1e12 = new QTreeWidgetItem(demoG1, QStringList{QStringLiteral("G1 片2 边")});
        setItemCheckable(g1e12, Qt::Checked, kRoleImportEdges, g1id12);
        layersTree_->blockSignals(false);

        viewport_->setImportedMeshSolidVisible(g1id01, g1w01->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshEdgesVisible(g1id01, g1e01->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshSolidVisible(g1id12, g1w12->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshEdgesVisible(g1id12, g1e12->checkState(0) == Qt::Checked);
    }

    if (glbid01 > 0 && glbid12 > 0) {
        layersTree_->blockSignals(true);
        auto* demoLb = new QTreeWidgetItem(twoPatchRoot, QStringList{QStringLiteral("demo_g1_linear")});
        demoG1LinearBetaRoot = demoLb;
        setDemoRadioGroupItem(demoLb, Qt::Unchecked, kRoleDemoSubDemoRadio);

        auto* lbw01 = new QTreeWidgetItem(demoLb, QStringList{QStringLiteral("G1(β 线性) 片 [0,1]×[0,1]（双 5 次）")});
        setItemCheckable(lbw01, Qt::Checked, kRoleImportSolid, glbid01);
        auto* lbe01 = new QTreeWidgetItem(demoLb, QStringList{QStringLiteral("G1(β 线性) 片1 边")});
        setItemCheckable(lbe01, Qt::Checked, kRoleImportEdges, glbid01);

        auto* lbw12 = new QTreeWidgetItem(demoLb, QStringList{QStringLiteral("G1(β 线性) 片 [1,2]×[0,1]（双 5 次）")});
        setItemCheckable(lbw12, Qt::Checked, kRoleImportSolid, glbid12);
        auto* lbe12 = new QTreeWidgetItem(demoLb, QStringList{QStringLiteral("G1(β 线性) 片2 边")});
        setItemCheckable(lbe12, Qt::Checked, kRoleImportEdges, glbid12);
        layersTree_->blockSignals(false);

        viewport_->setImportedMeshSolidVisible(glbid01, lbw01->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshEdgesVisible(glbid01, lbe01->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshSolidVisible(glbid12, lbw12->checkState(0) == Qt::Checked);
        viewport_->setImportedMeshEdgesVisible(glbid12, lbe12->checkState(0) == Qt::Checked);
    }

    viewport_->setImportedMeshSolidVisible(g0id01, w01->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(g0id01, e01->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshSolidVisible(g0id12, w12->checkState(0) == Qt::Checked);
    viewport_->setImportedMeshEdgesVisible(g0id12, e12->checkState(0) == Qt::Checked);

    ObjMeshCpu t3m01;
    ObjMeshCpu t3m12;
    ObjMeshCpu t3m13;
    QString t3err;
    if (!demoG0ThreePatchBuildThreeBezierPatches(t3m01, t3m12, t3m13, &t3err)) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g0][error] %1").arg(t3err));
        }
    } else {
        int t3id01 = viewport_->uploadObjMeshCpu(t3m01, &uploadErr, false);
        int t3id12 = viewport_->uploadObjMeshCpu(t3m12, &uploadErr, false);
        int t3id13 = viewport_->uploadObjMeshCpu(t3m13, &uploadErr, false);
        if (t3id01 < 0 || t3id12 < 0 || t3id13 < 0) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g0][error] 上传失败：%1").arg(uploadErr));
            }
            if (t3id01 > 0) {
                viewport_->removeImportedMesh(t3id01);
            }
            if (t3id12 > 0) {
                viewport_->removeImportedMesh(t3id12);
            }
            if (t3id13 > 0) {
                viewport_->removeImportedMesh(t3id13);
            }
        } else {
            layersTree_->blockSignals(true);
            auto* threePatchRoot = new QTreeWidgetItem(demoTop, QStringList{QStringLiteral("3patch")});
            setDemoRadioGroupItem(threePatchRoot, Qt::Unchecked, kRoleDemoBigLayerRadio);

            auto* demoG0Three = new QTreeWidgetItem(threePatchRoot, QStringList{QStringLiteral("demo_g0")});
            setDemoRadioGroupItem(demoG0Three, Qt::Unchecked, kRoleDemoSubDemoRadio);

            auto* t3w01 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("Bezier 片 [0,1]×[0,1]（双 5 次）")});
            setItemCheckable(t3w01, Qt::Checked, kRoleImportSolid, t3id01);
            auto* t3e01 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("片1 边")});
            setItemCheckable(t3e01, Qt::Checked, kRoleImportEdges, t3id01);

            auto* t3w12 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("Bezier 片 [1,2]×[0,1]（双 5 次）")});
            setItemCheckable(t3w12, Qt::Checked, kRoleImportSolid, t3id12);
            auto* t3e12 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("片2 边")});
            setItemCheckable(t3e12, Qt::Checked, kRoleImportEdges, t3id12);

            auto* t3w13 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("Bezier 片 [0,1]×[1,2]（双 5 次）")});
            setItemCheckable(t3w13, Qt::Checked, kRoleImportSolid, t3id13);
            auto* t3e13 = new QTreeWidgetItem(demoG0Three, QStringList{QStringLiteral("片3 边")});
            setItemCheckable(t3e13, Qt::Checked, kRoleImportEdges, t3id13);
            layersTree_->blockSignals(false);

            viewport_->setImportedMeshSolidVisible(t3id01, t3w01->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(t3id01, t3e01->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshSolidVisible(t3id12, t3w12->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(t3id12, t3e12->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshSolidVisible(t3id13, t3w13->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(t3id13, t3e13->checkState(0) == Qt::Checked);

            QString g1cErr;
            ObjMeshCpu g1u01;
            ObjMeshCpu g1u12;
            int g1u01id = -1;
            int g1u12id = -1;
            if (!demoG1ConstThreePatchSeamUBuild(g1u01, g1u12, &g1cErr)) {
                if (logEdit_) {
                    logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(u)][error] %1").arg(g1cErr));
                }
            } else {
                g1u01id = viewport_->uploadObjMeshCpu(g1u01, &uploadErr, false);
                g1u12id = viewport_->uploadObjMeshCpu(g1u12, &uploadErr, false);
                if (g1u01id < 0 || g1u12id < 0) {
                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(u)][error] 上传失败：%1").arg(uploadErr));
                    }
                    if (g1u01id > 0) {
                        viewport_->removeImportedMesh(g1u01id);
                    }
                    if (g1u12id > 0) {
                        viewport_->removeImportedMesh(g1u12id);
                    }
                    g1u01id = g1u12id = -1;
                }
            }

            ObjMeshCpu g1v01;
            ObjMeshCpu g1v13;
            int g1v01id = -1;
            int g1v13id = -1;
            if (!demoG1ConstThreePatchSeamVBuild(g1v01, g1v13, &g1cErr)) {
                if (logEdit_) {
                    logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(v)][error] %1").arg(g1cErr));
                }
            } else {
                g1v01id = viewport_->uploadObjMeshCpu(g1v01, &uploadErr, false);
                g1v13id = viewport_->uploadObjMeshCpu(g1v13, &uploadErr, false);
                if (g1v01id < 0 || g1v13id < 0) {
                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(v)][error] 上传失败：%1").arg(uploadErr));
                    }
                    if (g1v01id > 0) {
                        viewport_->removeImportedMesh(g1v01id);
                    }
                    if (g1v13id > 0) {
                        viewport_->removeImportedMesh(g1v13id);
                    }
                    g1v01id = g1v13id = -1;
                }
            }

            layersTree_->blockSignals(true);
            auto* demoG1c = new QTreeWidgetItem(threePatchRoot, QStringList{QStringLiteral("demo_g1_const")});
            setDemoRadioGroupItem(demoG1c, Qt::Unchecked, kRoleDemoSubDemoRadio);

            if (g1u01id > 0 && g1u12id > 0) {
                auto* g1uw01 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(u) Bezier 片 [0,1]×[0,1]")});
                setItemCheckable(g1uw01, Qt::Checked, kRoleImportSolid, g1u01id);
                auto* g1ue01 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(u) 片1 边")});
                setItemCheckable(g1ue01, Qt::Checked, kRoleImportEdges, g1u01id);
                auto* g1uw12 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(u) Bezier 片 [1,2]×[0,1]")});
                setItemCheckable(g1uw12, Qt::Checked, kRoleImportSolid, g1u12id);
                auto* g1ue12 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(u) 片2 边")});
                setItemCheckable(g1ue12, Qt::Checked, kRoleImportEdges, g1u12id);
                viewport_->setImportedMeshSolidVisible(g1u01id, g1uw01->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshEdgesVisible(g1u01id, g1ue01->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshSolidVisible(g1u12id, g1uw12->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshEdgesVisible(g1u12id, g1ue12->checkState(0) == Qt::Checked);
            }
            if (g1v01id > 0 && g1v13id > 0) {
                auto* g1vw01 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(v) Bezier 片 [0,1]×[0,1]")});
                setItemCheckable(g1vw01, Qt::Checked, kRoleImportSolid, g1v01id);
                auto* g1ve01 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(v) 片1 边")});
                setItemCheckable(g1ve01, Qt::Checked, kRoleImportEdges, g1v01id);
                auto* g1vw13 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(v) Bezier 片 [0,1]×[1,2]")});
                setItemCheckable(g1vw13, Qt::Checked, kRoleImportSolid, g1v13id);
                auto* g1ve13 = new QTreeWidgetItem(demoG1c, QStringList{QStringLiteral("G1(v) 片3 边")});
                setItemCheckable(g1ve13, Qt::Checked, kRoleImportEdges, g1v13id);
                viewport_->setImportedMeshSolidVisible(g1v01id, g1vw01->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshEdgesVisible(g1v01id, g1ve01->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshSolidVisible(g1v13id, g1vw13->checkState(0) == Qt::Checked);
                viewport_->setImportedMeshEdgesVisible(g1v13id, g1ve13->checkState(0) == Qt::Checked);
            }
            layersTree_->blockSignals(false);

            demoG1c->setExpanded(true);

            threePatchRoot->setExpanded(true);
            demoG0Three->setExpanded(true);

            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g0] 已加载三片 G0（含 [0,1]×[1,2]）mesh id=%1, %2, %3")
                                              .arg(t3id01)
                                              .arg(t3id12)
                                              .arg(t3id13));
                if (g1u01id > 0 && g1u12id > 0) {
                    logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(u)] mesh id=%1, %2")
                                                  .arg(g1u01id)
                                                  .arg(g1u12id));
                }
                if (g1v01id > 0 && g1v13id > 0) {
                    logEdit_->appendPlainText(QStringLiteral("[3patch/demo_g1_const][G1(v)] mesh id=%1, %2")
                                                  .arg(g1v01id)
                                                  .arg(g1v13id));
                }
            }
        }
    }

    ObjMeshCpu q4m0;
    ObjMeshCpu q4m1;
    ObjMeshCpu q4m2;
    ObjMeshCpu q4m3;
    QString q4err;
    if (!demoG0FourPatchBuildFourBezierPatches(q4m0, q4m1, q4m2, q4m3, &q4err)) {
        if (logEdit_) {
            logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g0][error] %1").arg(q4err));
        }
    } else {
        int q4id0 = viewport_->uploadObjMeshCpu(q4m0, &uploadErr, false);
        int q4id1 = viewport_->uploadObjMeshCpu(q4m1, &uploadErr, false);
        int q4id2 = viewport_->uploadObjMeshCpu(q4m2, &uploadErr, false);
        int q4id3 = viewport_->uploadObjMeshCpu(q4m3, &uploadErr, false);
        if (q4id0 < 0 || q4id1 < 0 || q4id2 < 0 || q4id3 < 0) {
            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g0][error] 上传失败：%1").arg(uploadErr));
            }
            if (q4id0 > 0) {
                viewport_->removeImportedMesh(q4id0);
            }
            if (q4id1 > 0) {
                viewport_->removeImportedMesh(q4id1);
            }
            if (q4id2 > 0) {
                viewport_->removeImportedMesh(q4id2);
            }
            if (q4id3 > 0) {
                viewport_->removeImportedMesh(q4id3);
            }
        } else {
            layersTree_->blockSignals(true);
            auto* fourPatchRoot = new QTreeWidgetItem(demoTop, QStringList{QStringLiteral("4patch")});
            setDemoRadioGroupItem(fourPatchRoot, Qt::Unchecked, kRoleDemoBigLayerRadio);

            auto* demoG0Four = new QTreeWidgetItem(fourPatchRoot, QStringList{QStringLiteral("demo_g0")});
            setDemoRadioGroupItem(demoG0Four, Qt::Unchecked, kRoleDemoSubDemoRadio);

            auto* q4w0 = new QTreeWidgetItem(demoG0Four,
                                             QStringList{QStringLiteral("patch 0：区域 [0,1]×[0,1]（双 5 次 Bézier）")});
            setItemCheckable(q4w0, Qt::Checked, kRoleImportSolid, q4id0);
            auto* q4e0 = new QTreeWidgetItem(demoG0Four, QStringList{QStringLiteral("patch 0 边")});
            setItemCheckable(q4e0, Qt::Checked, kRoleImportEdges, q4id0);

            auto* q4w1 = new QTreeWidgetItem(demoG0Four,
                                             QStringList{QStringLiteral("patch 1：区域 [-1,0]×[0,1]（双 5 次 Bézier）")});
            setItemCheckable(q4w1, Qt::Checked, kRoleImportSolid, q4id1);
            auto* q4e1 = new QTreeWidgetItem(demoG0Four, QStringList{QStringLiteral("patch 1 边")});
            setItemCheckable(q4e1, Qt::Checked, kRoleImportEdges, q4id1);

            auto* q4w2 = new QTreeWidgetItem(demoG0Four,
                                             QStringList{QStringLiteral("patch 2：区域 [-1,0]×[-1,0]（双 5 次 Bézier）")});
            setItemCheckable(q4w2, Qt::Checked, kRoleImportSolid, q4id2);
            auto* q4e2 = new QTreeWidgetItem(demoG0Four, QStringList{QStringLiteral("patch 2 边")});
            setItemCheckable(q4e2, Qt::Checked, kRoleImportEdges, q4id2);

            auto* q4w3 = new QTreeWidgetItem(demoG0Four,
                                             QStringList{QStringLiteral("patch 3：区域 [0,1]×[-1,0]（双 5 次 Bézier）")});
            setItemCheckable(q4w3, Qt::Checked, kRoleImportSolid, q4id3);
            auto* q4e3 = new QTreeWidgetItem(demoG0Four, QStringList{QStringLiteral("patch 3 边")});
            setItemCheckable(q4e3, Qt::Checked, kRoleImportEdges, q4id3);
            layersTree_->blockSignals(false);

            viewport_->setImportedMeshSolidVisible(q4id0, q4w0->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(q4id0, q4e0->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshSolidVisible(q4id1, q4w1->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(q4id1, q4e1->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshSolidVisible(q4id2, q4w2->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(q4id2, q4e2->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshSolidVisible(q4id3, q4w3->checkState(0) == Qt::Checked);
            viewport_->setImportedMeshEdgesVisible(q4id3, q4e3->checkState(0) == Qt::Checked);

            ObjMeshCpu q4g1m0;
            ObjMeshCpu q4g1m1;
            ObjMeshCpu q4g1m2;
            ObjMeshCpu q4g1m3;
            QString q4g1err;
            if (!demoG1ConstFourPatchBuild(q4g1m0, q4g1m1, q4g1m2, q4g1m3, &q4g1err)) {
                if (logEdit_) {
                    logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g1_const][error] %1").arg(q4g1err));
                }
            } else {
                int q4g1id0 = viewport_->uploadObjMeshCpu(q4g1m0, &uploadErr, false);
                int q4g1id1 = viewport_->uploadObjMeshCpu(q4g1m1, &uploadErr, false);
                int q4g1id2 = viewport_->uploadObjMeshCpu(q4g1m2, &uploadErr, false);
                int q4g1id3 = viewport_->uploadObjMeshCpu(q4g1m3, &uploadErr, false);
                if (q4g1id0 < 0 || q4g1id1 < 0 || q4g1id2 < 0 || q4g1id3 < 0) {
                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g1_const][error] 上传失败：%1").arg(uploadErr));
                    }
                    if (q4g1id0 > 0) {
                        viewport_->removeImportedMesh(q4g1id0);
                    }
                    if (q4g1id1 > 0) {
                        viewport_->removeImportedMesh(q4g1id1);
                    }
                    if (q4g1id2 > 0) {
                        viewport_->removeImportedMesh(q4g1id2);
                    }
                    if (q4g1id3 > 0) {
                        viewport_->removeImportedMesh(q4g1id3);
                    }
                } else {
                    layersTree_->blockSignals(true);
                    auto* demoG1Four = new QTreeWidgetItem(fourPatchRoot, QStringList{QStringLiteral("demo_g1_const")});
                    setDemoRadioGroupItem(demoG1Four, Qt::Unchecked, kRoleDemoSubDemoRadio);

                    auto* g1w0 = new QTreeWidgetItem(
                        demoG1Four,
                        QStringList{QStringLiteral("G1 patch 0：区域 [0,1]×[0,1]（α=γ=1, β=0）")});
                    setItemCheckable(g1w0, Qt::Checked, kRoleImportSolid, q4g1id0);
                    auto* g1e0 = new QTreeWidgetItem(demoG1Four, QStringList{QStringLiteral("G1 patch 0 边")});
                    setItemCheckable(g1e0, Qt::Checked, kRoleImportEdges, q4g1id0);

                    auto* g1w1 = new QTreeWidgetItem(
                        demoG1Four,
                        QStringList{QStringLiteral("G1 patch 1：区域 [-1,0]×[0,1]（α=γ=1, β=0）")});
                    setItemCheckable(g1w1, Qt::Checked, kRoleImportSolid, q4g1id1);
                    auto* g1e1 = new QTreeWidgetItem(demoG1Four, QStringList{QStringLiteral("G1 patch 1 边")});
                    setItemCheckable(g1e1, Qt::Checked, kRoleImportEdges, q4g1id1);

                    auto* g1w2 = new QTreeWidgetItem(
                        demoG1Four,
                        QStringList{QStringLiteral("G1 patch 2：区域 [-1,0]×[-1,0]（α=γ=1, β=0）")});
                    setItemCheckable(g1w2, Qt::Checked, kRoleImportSolid, q4g1id2);
                    auto* g1e2 = new QTreeWidgetItem(demoG1Four, QStringList{QStringLiteral("G1 patch 2 边")});
                    setItemCheckable(g1e2, Qt::Checked, kRoleImportEdges, q4g1id2);

                    auto* g1w3 = new QTreeWidgetItem(
                        demoG1Four,
                        QStringList{QStringLiteral("G1 patch 3：区域 [0,1]×[-1,0]（α=γ=1, β=0）")});
                    setItemCheckable(g1w3, Qt::Checked, kRoleImportSolid, q4g1id3);
                    auto* g1e3 = new QTreeWidgetItem(demoG1Four, QStringList{QStringLiteral("G1 patch 3 边")});
                    setItemCheckable(g1e3, Qt::Checked, kRoleImportEdges, q4g1id3);
                    layersTree_->blockSignals(false);

                    viewport_->setImportedMeshSolidVisible(q4g1id0, g1w0->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4g1id0, g1e0->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4g1id1, g1w1->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4g1id1, g1e1->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4g1id2, g1w2->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4g1id2, g1e2->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4g1id3, g1w3->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4g1id3, g1e3->checkState(0) == Qt::Checked);

                    demoG1Four->setExpanded(true);

                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g1_const] 已加载四片 G1（α_i=γ_i=1, β_i=0）mesh id=%1, %2, %3, %4")
                                                      .arg(q4g1id0)
                                                      .arg(q4g1id1)
                                                      .arg(q4g1id2)
                                                      .arg(q4g1id3));
                    }
                }
            }

            ObjMeshCpu q4nz0;
            ObjMeshCpu q4nz1;
            ObjMeshCpu q4nz2;
            ObjMeshCpu q4nz3;
            QString q4nzErr;
            if (!demoG1ConstFourPatchNonZeroBetaBuild(q4nz0, q4nz1, q4nz2, q4nz3, &q4nzErr)) {
                if (logEdit_) {
                    logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g1_const_non0][error] %1").arg(q4nzErr));
                }
            } else {
                int q4nzid0 = viewport_->uploadObjMeshCpu(q4nz0, &uploadErr, false);
                int q4nzid1 = viewport_->uploadObjMeshCpu(q4nz1, &uploadErr, false);
                int q4nzid2 = viewport_->uploadObjMeshCpu(q4nz2, &uploadErr, false);
                int q4nzid3 = viewport_->uploadObjMeshCpu(q4nz3, &uploadErr, false);
                if (q4nzid0 < 0 || q4nzid1 < 0 || q4nzid2 < 0 || q4nzid3 < 0) {
                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g1_const_non0][error] 上传失败：%1").arg(uploadErr));
                    }
                    if (q4nzid0 > 0) {
                        viewport_->removeImportedMesh(q4nzid0);
                    }
                    if (q4nzid1 > 0) {
                        viewport_->removeImportedMesh(q4nzid1);
                    }
                    if (q4nzid2 > 0) {
                        viewport_->removeImportedMesh(q4nzid2);
                    }
                    if (q4nzid3 > 0) {
                        viewport_->removeImportedMesh(q4nzid3);
                    }
                } else {
                    layersTree_->blockSignals(true);
                    auto* demoG1Nz = new QTreeWidgetItem(fourPatchRoot, QStringList{QStringLiteral("demo_g1_const_non0")});
                    setDemoRadioGroupItem(demoG1Nz, Qt::Unchecked, kRoleDemoSubDemoRadio);

                    auto* nzw0 = new QTreeWidgetItem(
                        demoG1Nz,
                        QStringList{QStringLiteral("G1(non0) patch 0：[0,1]×[0,1]（α₁=2,α₃=½,γ∏=α₀α₂,β₁β₃≠0）")});
                    setItemCheckable(nzw0, Qt::Checked, kRoleImportSolid, q4nzid0);
                    auto* nze0 = new QTreeWidgetItem(demoG1Nz, QStringList{QStringLiteral("G1(non0) patch 0 边")});
                    setItemCheckable(nze0, Qt::Checked, kRoleImportEdges, q4nzid0);

                    auto* nzw1 = new QTreeWidgetItem(
                        demoG1Nz,
                        QStringList{QStringLiteral("G1(non0) patch 1：[-1,0]×[0,1]")});
                    setItemCheckable(nzw1, Qt::Checked, kRoleImportSolid, q4nzid1);
                    auto* nze1 = new QTreeWidgetItem(demoG1Nz, QStringList{QStringLiteral("G1(non0) patch 1 边")});
                    setItemCheckable(nze1, Qt::Checked, kRoleImportEdges, q4nzid1);

                    auto* nzw2 = new QTreeWidgetItem(
                        demoG1Nz,
                        QStringList{QStringLiteral("G1(non0) patch 2：[-1,0]×[-1,0]")});
                    setItemCheckable(nzw2, Qt::Checked, kRoleImportSolid, q4nzid2);
                    auto* nze2 = new QTreeWidgetItem(demoG1Nz, QStringList{QStringLiteral("G1(non0) patch 2 边")});
                    setItemCheckable(nze2, Qt::Checked, kRoleImportEdges, q4nzid2);

                    auto* nzw3 = new QTreeWidgetItem(
                        demoG1Nz,
                        QStringList{QStringLiteral("G1(non0) patch 3：[0,1]×[-1,0]")});
                    setItemCheckable(nzw3, Qt::Checked, kRoleImportSolid, q4nzid3);
                    auto* nze3 = new QTreeWidgetItem(demoG1Nz, QStringList{QStringLiteral("G1(non0) patch 3 边")});
                    setItemCheckable(nze3, Qt::Checked, kRoleImportEdges, q4nzid3);
                    layersTree_->blockSignals(false);

                    viewport_->setImportedMeshSolidVisible(q4nzid0, nzw0->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4nzid0, nze0->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4nzid1, nzw1->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4nzid1, nze1->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4nzid2, nzw2->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4nzid2, nze2->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshSolidVisible(q4nzid3, nzw3->checkState(0) == Qt::Checked);
                    viewport_->setImportedMeshEdgesVisible(q4nzid3, nze3->checkState(0) == Qt::Checked);

                    demoG1Nz->setExpanded(true);

                    if (logEdit_) {
                        logEdit_->appendPlainText(QStringLiteral(
                            "[4patch/demo_g1_const_non0] 已加载（α=[1.5,2,1.2,0.5], γ=[1,0.9,1,2], β=[0,-0.36,0,0.15]）mesh id=%1, %2, %3, %4")
                                                      .arg(q4nzid0)
                                                      .arg(q4nzid1)
                                                      .arg(q4nzid2)
                                                      .arg(q4nzid3));
                    }
                }
            }

            fourPatchRoot->setExpanded(true);
            demoG0Four->setExpanded(true);

            if (logEdit_) {
                logEdit_->appendPlainText(QStringLiteral("[4patch/demo_g0] 已加载四片 G0（[-1,1]² 分四域）mesh id=%1, %2, %3, %4")
                                              .arg(q4id0)
                                              .arg(q4id1)
                                              .arg(q4id2)
                                              .arg(q4id3));
            }
        }
    }

    syncDemoTreeVisibilityToViewport(viewport_, demoTop);

    viewport_->refitCameraToUnionOfAllImportedCpuMeshes();
    viewport_->update();

    demoTop->setExpanded(true);
    twoPatchRoot->setExpanded(true);
    demoG0->setExpanded(true);
    if (demoG1Root != nullptr) {
        demoG1Root->setExpanded(true);
    }
    if (demoG1LinearBetaRoot != nullptr) {
        demoG1LinearBetaRoot->setExpanded(true);
    }

    demoTwoPatchLayersDone_ = true;
    if (logEdit_) {
        logEdit_->appendPlainText(QStringLiteral("[demo_g0] 已加载两片 Bezier（双 5 次） mesh id=%1, %2")
                                      .arg(g0id01)
                                      .arg(g0id12));
        if (g1id01 > 0 && g1id12 > 0) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g1_const] 已加载（C0+G1 硬约束最小二乘）mesh id=%1, %2")
                                          .arg(g1id01)
                                          .arg(g1id12));
        }
        if (glbid01 > 0 && glbid12 > 0) {
            logEdit_->appendPlainText(QStringLiteral("[demo_g1_linear] 已加载（C0+G1，β 线性）mesh id=%1, %2")
                                          .arg(glbid01)
                                          .arg(glbid12));
        }
    }
}
