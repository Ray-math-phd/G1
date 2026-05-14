#pragma once

#include "BarycentricParameterizationRequest.h"

#include <QDialog>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QWidget;

/// Barycentric 参数化设置：仅该方法；可选固定四角点（仅边界顶点 idx）+ U/V 参数域长度与平移，供后端计算使用。
class ParameterizationDialog final : public QDialog
{
    Q_OBJECT

public:
    /// `boundaryVertexIdxSorted` 为网格边界顶点 `Vertex_index::idx()` 升序去重；与视口拾取的 v 号一致。
    /// `orderedBorderVertexIdx` 为沿一条主边界环（与 CGAL 参数化所用 `next` 遍历一致）的有序 idx，用于校验四角点顺序。
    explicit ParameterizationDialog(int meshId, const QString& modelTitle, int totalVertexCount,
                                    const std::vector<int>& boundaryVertexIdxSorted,
                                    const std::vector<int>& orderedBorderVertexIdx, QWidget* parent = nullptr);

    /// 从当前 UI 组装请求（调用方应在 Accepted 后使用）。
    BarycentricParameterizationRequest buildRequest() const;

private slots:
    void onFixCornersToggled(bool on);
    void tryAccept();

private:
    bool validateInput(QString* errorOut = nullptr) const;
    static int readVertexIndexFromCombo(const QComboBox* cb, bool* ok);
    bool isBoundaryVertexIndex(int idx) const;
    static bool cornersFormCyclicQuadrupleAlongBorder(const std::vector<int>& borderOrdered, const int c[4]);

    int meshId_ = 0;
    int totalVertexCount_ = 0;
    std::vector<int> boundaryVertexIdx_;
    std::vector<int> orderedBorderVertexIdx_;

    QCheckBox* chkFixCorners_ = nullptr;
    QWidget* cornerPanel_ = nullptr;
    QLineEdit* cornerNotes_[4] = {};
    QComboBox* cornerIdxCombo_[4] = {};

    QDoubleSpinBox* spinULen_ = nullptr;
    QDoubleSpinBox* spinVLen_ = nullptr;
    QDoubleSpinBox* spinUTrans_ = nullptr;
    QDoubleSpinBox* spinVTrans_ = nullptr;
};
