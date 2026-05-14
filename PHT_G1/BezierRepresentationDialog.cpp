#include "BezierRepresentationDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QScrollArea>
#include <QSpinBox>
#include <QVBoxLayout>

BezierRepresentationDialog::BezierRepresentationDialog(int sourceMeshId,
                                                     const QString& modelTitle,
                                                     const std::vector<BezierParamUvLayerInfo>& paramUvLayers,
                                                     QWidget* parent)
    : QDialog(parent)
    , sourceMeshId_(sourceMeshId)
    , paramUvLayers_(paramUvLayers)
{
    setWindowTitle(QStringLiteral("贝塞尔表示 — 参数配置"));
    setModal(true);
    resize(540, 480);

    auto* root = new QVBoxLayout(this);

    infoTop_ = new QLabel(
        QStringLiteral(
            "模型：%1\n源网格 id：%2\n\n"
            "使用 **张量积 Bezier 片** 在参数域 [0,1]^2 上对源网格顶点做 **最小二乘拟合**（法方程 A^T A + λI，λ=1e-5 固定），"
            "生成 **拟合曲面三角网格**（与源网格同拓扑，顶点为 Bezier 在参数化 UV 处的取值）与 **三维控制点四边形网格**。\n"
            "**角点** 与边界语义由所选 UV 结果对应的 **Barycentric 参数化配置** 决定（固定四角或自动弧长四分）；此处不再选择角点。\n"
            "「次数」n 表示 Bernstein 阶数为 **n+1**（控制点数为 n+1）；双三次对应 U、V 次数均为 3。")
            .arg(modelTitle)
            .arg(sourceMeshId_),
        this);
    infoTop_->setWordWrap(true);
    root->addWidget(infoTop_);

    cornerInfo_ = new QLabel(this);
    cornerInfo_->setWordWrap(true);
    root->addWidget(cornerInfo_);

    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    auto* scrollInner = new QWidget();
    scroll->setWidget(scrollInner);
    auto* scrollLay = new QVBoxLayout(scrollInner);

    auto* grp = new QGroupBox(QStringLiteral("Bezier 拟合参数"), this);
    auto* form = new QFormLayout(grp);

    comboParamUv_ = new QComboBox(grp);
    for (const auto& L : paramUvLayers_) {
        const QString line = QStringLiteral("UV 网格 id=%1 — %2").arg(L.meshId).arg(L.title);
        comboParamUv_->addItem(line, L.meshId);
    }
    if (comboParamUv_->count() > 0) {
        comboParamUv_->setCurrentIndex(0);
    }
    form->addRow(QStringLiteral("使用的 UV 结果："), comboParamUv_);

    spinUDegree_ = new QSpinBox(grp);
    spinUDegree_->setRange(1, 15);
    spinUDegree_->setValue(3);
    form->addRow(QStringLiteral("U 方向次数 n_u："), spinUDegree_);

    spinVDegree_ = new QSpinBox(grp);
    spinVDegree_->setRange(1, 15);
    spinVDegree_->setValue(3);
    form->addRow(QStringLiteral("V 方向次数 n_v："), spinVDegree_);

    editNotes_ = new QLineEdit(grp);
    editNotes_->setPlaceholderText(QStringLiteral("备注（可选）"));
    form->addRow(QStringLiteral("备注："), editNotes_);

    scrollLay->addWidget(grp);
    scrollLay->addStretch();
    root->addWidget(scroll, 1);

    connect(comboParamUv_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &BezierRepresentationDialog::onParamUvComboChanged);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &BezierRepresentationDialog::tryAccept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    root->addWidget(buttons);

    refreshCornerDescription(comboParamUv_ ? comboParamUv_->currentIndex() : 0);
}

void BezierRepresentationDialog::onParamUvComboChanged(int index)
{
    refreshCornerDescription(index);
}

void BezierRepresentationDialog::refreshCornerDescription(int index)
{
    if (!cornerInfo_) {
        return;
    }
    if (index < 0 || index >= static_cast<int>(paramUvLayers_.size())) {
        cornerInfo_->setText(QStringLiteral("（无 UV 层信息）"));
        return;
    }
    const BezierParamUvLayerInfo& L = paramUvLayers_[static_cast<size_t>(index)];
    QString t;
    if (L.paramUsed.fixCorners) {
        t = QStringLiteral(
            "**角点（来自参数化「固定四角」）**：\n"
            "顶点 idx 依次为 v%1 → v%2 → v%3 → v%4（与 Square_border 角点顺序一致，对应 UV (0,0),(1,0),(1,1),(0,1)）。")
            .arg(L.paramUsed.cornerVertexIdx[0])
            .arg(L.paramUsed.cornerVertexIdx[1])
            .arg(L.paramUsed.cornerVertexIdx[2])
            .arg(L.paramUsed.cornerVertexIdx[3]);
    } else {
        t = QStringLiteral(
            "**角点（来自参数化「自动」）**：\n"
            "由主边界环弧长四分之一处自动选取四个边界顶点，与 CGAL `Square_border_arc_length_parameterizer_3` 一致。");
    }
    cornerInfo_->setText(t);
}

BezierRepresentationRequest BezierRepresentationDialog::buildRequest() const
{
    BezierRepresentationRequest r;
    r.sourceMeshId = sourceMeshId_;
    if (comboParamUv_) {
        const QVariant v = comboParamUv_->currentData();
        r.paramUvMeshId = v.isValid() ? v.toInt() : 0;
    }
    r.uDegree = spinUDegree_ ? spinUDegree_->value() : 3;
    r.vDegree = spinVDegree_ ? spinVDegree_->value() : 3;
    r.notes = editNotes_ ? editNotes_->text() : QString();
    return r;
}

bool BezierRepresentationDialog::validateInput(QString* errorOut) const
{
    if (paramUvLayers_.empty() || !comboParamUv_ || comboParamUv_->count() <= 0) {
        if (errorOut) {
            *errorOut = QStringLiteral("未找到可用的 UV 参数化结果。");
        }
        return false;
    }
    const int mid = comboParamUv_->currentData().toInt();
    if (mid <= 0) {
        if (errorOut) {
            *errorOut = QStringLiteral("请选择有效的 UV 网格。");
        }
        return false;
    }
    if (!spinUDegree_ || spinUDegree_->value() < 1 || !spinVDegree_ || spinVDegree_->value() < 1) {
        if (errorOut) {
            *errorOut = QStringLiteral("U / V 方向次数须 >= 1。");
        }
        return false;
    }
    return true;
}

void BezierRepresentationDialog::tryAccept()
{
    QString err;
    if (!validateInput(&err)) {
        QMessageBox::warning(this, QStringLiteral("贝塞尔表示"), err);
        return;
    }
    accept();
}
