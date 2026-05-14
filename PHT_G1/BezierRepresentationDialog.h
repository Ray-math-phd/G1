#pragma once

#include "BarycentricParameterizationRequest.h"
#include "BezierRepresentationRequest.h"

#include <QDialog>
#include <QString>
#include <vector>

class QComboBox;
class QLabel;
class QLineEdit;
class QSpinBox;

/// 与某次 UV 参数化结果绑定的元数据（供角点说明与下拉项对应）。
struct BezierParamUvLayerInfo {
    int meshId = 0;
    QString title;
    BarycentricParameterizationRequest paramUsed;
};

/// 在已有 Barycentric UV 结果前提下配置 Bezier 片次数并触发后续拟合。
class BezierRepresentationDialog final : public QDialog
{
    Q_OBJECT

public:
    explicit BezierRepresentationDialog(int sourceMeshId,
                                        const QString& modelTitle,
                                        const std::vector<BezierParamUvLayerInfo>& paramUvLayers,
                                        QWidget* parent = nullptr);

    BezierRepresentationRequest buildRequest() const;

private slots:
    void tryAccept();
    void onParamUvComboChanged(int index);

private:
    void refreshCornerDescription(int index);
    bool validateInput(QString* errorOut = nullptr) const;

    int sourceMeshId_ = 0;
    std::vector<BezierParamUvLayerInfo> paramUvLayers_;

    QLabel* infoTop_ = nullptr;
    QLabel* cornerInfo_ = nullptr;
    QComboBox* comboParamUv_ = nullptr;
    QSpinBox* spinUDegree_ = nullptr;
    QSpinBox* spinVDegree_ = nullptr;
    QLineEdit* editNotes_ = nullptr;
};
