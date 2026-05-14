#include "ParameterizationDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QScrollArea>
#include <QVBoxLayout>

#include <algorithm>

namespace {

static void fillBoundaryVertexCombo(QComboBox* cb, const std::vector<int>& bidx)
{
    cb->clear();
    cb->setEditable(true);
    const int n = static_cast<int>(bidx.size());
    if (n <= 0) {
        cb->addItem(QStringLiteral("-"));
        cb->setEnabled(false);
        if (QLineEdit* le = cb->lineEdit()) {
            le->clear();
            le->setReadOnly(true);
        }
        return;
    }
    cb->setEnabled(true);
    constexpr int kMaxPresetItems = 10000;
    const int cap = std::min(n, kMaxPresetItems);
    for (int i = 0; i < cap; ++i) {
        cb->addItem(QString::number(bidx[static_cast<size_t>(i)]));
    }
    cb->setCurrentIndex(0);
    if (QLineEdit* le = cb->lineEdit()) {
        le->setReadOnly(false);
        le->setValidator(nullptr);
        if (n > cap) {
            le->setPlaceholderText(
                QStringLiteral("仅边界顶点 idx；下拉前 %1 项，输入须为边界集合中的值").arg(cap));
        } else {
            le->setPlaceholderText(QStringLiteral("仅边界顶点 idx（与视口 v 编号一致）"));
        }
    }
}

} // namespace

ParameterizationDialog::ParameterizationDialog(int meshId, const QString& modelTitle, int totalVertexCount,
                                             const std::vector<int>& boundaryVertexIdxSorted,
                                             const std::vector<int>& orderedBorderVertexIdx, QWidget* parent)
    : QDialog(parent)
    , meshId_(meshId)
    , totalVertexCount_(totalVertexCount)
    , boundaryVertexIdx_(boundaryVertexIdxSorted)
    , orderedBorderVertexIdx_(orderedBorderVertexIdx)
{
    setWindowTitle(QStringLiteral("参数化设置"));
    setModal(true);
    resize(520, 480);

    auto* root = new QVBoxLayout(this);

    auto* info = new QLabel(
        QStringLiteral(
            "模型：%1\n内部 id：%2\n顶点总数：%3\n边界顶点数：%4\n\n"
            "方法固定为 **Barycentric mapping**（CGAL SMP），与 Square_border 四角 UV (0,0),(1,0),(1,1),(0,1) 对应。\n"
            "勾选「固定四角点」后，四个角点必须为 **边界顶点** 的 idx（与 CGAL `Vertex_index::idx()` 及视口「鼠标下显示顶/面索引」的 **v** 一致）；"
            "且须沿主边界环依次对应 v0→v1→v2→v3（**顺时针或逆时针**遍历该环均可）；下拉框仅列出边界顶点。\n"
            "U / V 参数长度为缩放系数；**U/V 平移量**在缩放之后施加（正数沿 +x/+y 方向平移 UV 平面结果）。")
            .arg(modelTitle)
            .arg(meshId)
            .arg(totalVertexCount)
            .arg(static_cast<int>(boundaryVertexIdx_.size())),
        this);
    info->setWordWrap(true);
    root->addWidget(info);

    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    auto* scrollInner = new QWidget();
    scroll->setWidget(scrollInner);
    auto* scrollLay = new QVBoxLayout(scrollInner);

    auto* grp = new QGroupBox(QStringLiteral("Barycentric 参数化"), this);
    auto* form = new QFormLayout(grp);

    auto* methodLbl = new QLabel(QStringLiteral("Barycentric mapping（SMP::Barycentric_mapping_parameterizer_3）"), grp);
    methodLbl->setWordWrap(true);
    form->addRow(QStringLiteral("方法："), methodLbl);

    chkFixCorners_ = new QCheckBox(QStringLiteral("固定四角点（仅边界顶点 idx，对应 v0..v3）"), grp);
    chkFixCorners_->setChecked(false);
    form->addRow(QStringLiteral("角点："), chkFixCorners_);
    if (boundaryVertexIdx_.size() < 4) {
        chkFixCorners_->setEnabled(false);
        chkFixCorners_->setToolTip(QStringLiteral("边界顶点少于 4 个，无法手动固定四角点。"));
    }

    cornerPanel_ = new QWidget(grp);
    auto* cornerLay = new QVBoxLayout(cornerPanel_);
    cornerLay->setContentsMargins(0, 0, 0, 0);

    static const QString kCornerHint[4] = {
        QStringLiteral("角点 0 → UV (0,0)"),
        QStringLiteral("角点 1 → UV (1,0)"),
        QStringLiteral("角点 2 → UV (1,1)"),
        QStringLiteral("角点 3 → UV (0,1)"),
    };

    for (int i = 0; i < 4; ++i) {
        auto* row = new QWidget(cornerPanel_);
        auto* h = new QHBoxLayout(row);
        h->setContentsMargins(0, 0, 0, 0);
        h->addWidget(new QLabel(kCornerHint[i], row));

        cornerNotes_[i] = new QLineEdit(row);
        cornerNotes_[i]->setPlaceholderText(QStringLiteral("备注（可选）"));
        h->addWidget(cornerNotes_[i], 1);

        h->addWidget(new QLabel(QStringLiteral("idx"), row));
        cornerIdxCombo_[i] = new QComboBox(row);
        fillBoundaryVertexCombo(cornerIdxCombo_[i], boundaryVertexIdx_);
        h->addWidget(cornerIdxCombo_[i], 1);

        cornerLay->addWidget(row);
    }
    cornerPanel_->setEnabled(false);
    form->addRow(cornerPanel_);

    spinULen_ = new QDoubleSpinBox(grp);
    spinULen_->setRange(1e-12, 1.0e12);
    spinULen_->setDecimals(8);
    spinULen_->setValue(1.0);
    spinULen_->setSingleStep(0.1);
    form->addRow(QStringLiteral("U 方向参数长度："), spinULen_);

    spinVLen_ = new QDoubleSpinBox(grp);
    spinVLen_->setRange(1e-12, 1.0e12);
    spinVLen_->setDecimals(8);
    spinVLen_->setValue(1.0);
    spinVLen_->setSingleStep(0.1);
    form->addRow(QStringLiteral("V 方向参数长度："), spinVLen_);

    spinUTrans_ = new QDoubleSpinBox(grp);
    spinUTrans_->setRange(-1.0e12, 1.0e12);
    spinUTrans_->setDecimals(8);
    spinUTrans_->setValue(0.0);
    spinUTrans_->setSingleStep(0.1);
    form->addRow(QStringLiteral("U 方向平移量："), spinUTrans_);

    spinVTrans_ = new QDoubleSpinBox(grp);
    spinVTrans_->setRange(-1.0e12, 1.0e12);
    spinVTrans_->setDecimals(8);
    spinVTrans_->setValue(0.0);
    spinVTrans_->setSingleStep(0.1);
    form->addRow(QStringLiteral("V 方向平移量："), spinVTrans_);

    scrollLay->addWidget(grp);
    scrollLay->addStretch();
    root->addWidget(scroll, 1);

    connect(chkFixCorners_, &QCheckBox::toggled, this, &ParameterizationDialog::onFixCornersToggled);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &ParameterizationDialog::tryAccept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    root->addWidget(buttons);
}

void ParameterizationDialog::onFixCornersToggled(bool on)
{
    if (cornerPanel_) {
        cornerPanel_->setEnabled(on && boundaryVertexIdx_.size() >= 4);
    }
}

int ParameterizationDialog::readVertexIndexFromCombo(const QComboBox* cb, bool* ok)
{
    if (!cb) {
        if (ok) {
            *ok = false;
        }
        return 0;
    }
    return cb->currentText().trimmed().toInt(ok);
}

bool ParameterizationDialog::validateInput(QString* errorOut) const
{
    if (spinULen_->value() <= 0.0 || spinVLen_->value() <= 0.0) {
        if (errorOut) {
            *errorOut = QStringLiteral("U / V 参数长度必须为正数。");
        }
        return false;
    }
    if (!chkFixCorners_->isChecked()) {
        return true;
    }
    if (boundaryVertexIdx_.size() < 4) {
        if (errorOut) {
            *errorOut = QStringLiteral("边界顶点少于 4 个，无法固定四角点。");
        }
        return false;
    }
    int idx[4];
    for (int i = 0; i < 4; ++i) {
        bool ok = false;
        idx[i] = readVertexIndexFromCombo(cornerIdxCombo_[i], &ok);
        if (!ok || idx[i] < 0) {
            if (errorOut) {
                *errorOut = QStringLiteral("角点 %1 的顶点索引格式无效。").arg(i);
            }
            return false;
        }
        if (!isBoundaryVertexIndex(idx[i])) {
            if (errorOut) {
                *errorOut = QStringLiteral("角点 %1 的索引 %2 不是边界顶点（须从边界顶点集合中选择）。").arg(i).arg(idx[i]);
            }
            return false;
        }
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            if (idx[i] == idx[j]) {
                if (errorOut) {
                    *errorOut = QStringLiteral("四个角点顶点索引必须互不相同。");
                }
                return false;
            }
        }
    }
    if (static_cast<int>(orderedBorderVertexIdx_.size()) < 4) {
        if (errorOut) {
            *errorOut = QStringLiteral("无法获取主边界环的有序顶点序列，无法校验角点沿边顺序。");
        }
        return false;
    }
    if (!cornersFormCyclicQuadrupleAlongBorder(orderedBorderVertexIdx_, idx)) {
        if (errorOut) {
            *errorOut = QStringLiteral(
                "四个角点须沿主边界环按角点 0→1→2→3 依次出现（该环顺、逆时针两种遍历方向均接受）；"
                "当前顺序与 CGAL 提取的边界遍历不一致，或角点不在该主边界环上。");
        }
        return false;
    }
    return true;
}

void ParameterizationDialog::tryAccept()
{
    QString err;
    if (!validateInput(&err)) {
        QMessageBox::warning(this, QStringLiteral("参数化设置"), err);
        return;
    }
    accept();
}

BarycentricParameterizationRequest ParameterizationDialog::buildRequest() const
{
    BarycentricParameterizationRequest r;
    r.meshId = meshId_;
    r.fixCorners = chkFixCorners_ && chkFixCorners_->isChecked();
    r.paramULength = spinULen_ ? spinULen_->value() : 1.0;
    r.paramVLength = spinVLen_ ? spinVLen_->value() : 1.0;
    r.paramUTranslate = spinUTrans_ ? spinUTrans_->value() : 0.0;
    r.paramVTranslate = spinVTrans_ ? spinVTrans_->value() : 0.0;
    for (int i = 0; i < 4; ++i) {
        bool ok = false;
        const int v = readVertexIndexFromCombo(cornerIdxCombo_[i], &ok);
        r.cornerVertexIdx[i] = ok ? v : 0;
        r.cornerNotes[i] = cornerNotes_[i] ? cornerNotes_[i]->text() : QString();
    }
    return r;
}

bool ParameterizationDialog::isBoundaryVertexIndex(int idx) const
{
    return std::binary_search(boundaryVertexIdx_.begin(), boundaryVertexIdx_.end(), idx);
}

bool ParameterizationDialog::cornersFormCyclicQuadrupleAlongBorder(const std::vector<int>& borderOrdered,
                                                                   const int c[4])
{
    const int n = static_cast<int>(borderOrdered.size());
    if (n < 4 || !c) {
        return false;
    }
    int p[4];
    for (int i = 0; i < 4; ++i) {
        p[i] = -1;
        for (int k = 0; k < n; ++k) {
            if (borderOrdered[static_cast<size_t>(k)] == c[i]) {
                p[i] = k;
                break;
            }
        }
        if (p[i] < 0) {
            return false;
        }
    }
    const auto cyclicQuad = [n](int a, int b, int c, int d) -> bool {
        const auto step = [n](int x, int y) { return (y - x + n) % n; };
        const int s01 = step(a, b);
        const int s12 = step(b, c);
        const int s23 = step(c, d);
        const int s30 = step(d, a);
        return s01 > 0 && s12 > 0 && s23 > 0 && s30 > 0 && (s01 + s12 + s23 + s30 == n);
    };
    // 与 CGAL 外法线时边界半边方向（顺/逆）无关：正向环 v0→v1→v2→v3 或反向环 v0→v3→v2→v1 均接受。
    return cyclicQuad(p[0], p[1], p[2], p[3]) || cyclicQuad(p[0], p[3], p[2], p[1]);
}
