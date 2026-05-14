#pragma once

#include <QString>

/// 提交给后端的 Barycentric 参数化输入（与 CGAL SMP::Barycentric_mapping + Square_border 四角一致）。
struct BarycentricParameterizationRequest {
    int meshId = 0;
    /// 是否使用用户指定的四个边界角点（对应 Border_param(v0..v3)，UV 角 (0,0),(1,0),(1,1),(0,1)）。
    bool fixCorners = false;
    /// 四个角点顶点索引，与 `Surface_mesh::Vertex_index::idx()` 一致。
    int cornerVertexIdx[4] = {0, 0, 0, 0};
    /// 每角可选文字备注（仅 UI，后端可选用）。
    QString cornerNotes[4];
    /// 参数域沿 u、v 方向的尺度（double）；具体语义由后端解释（例如对边界弧长或 UV 缩放）。
    double paramULength = 1.0;
    double paramVLength = 1.0;
    /// 在 u、v 缩放之后施加的平移量：正值沿正方向平移，负值沿负方向平移（与平面网格 x/y 一致）。
    double paramUTranslate = 0.0;
    double paramVTranslate = 0.0;
};
