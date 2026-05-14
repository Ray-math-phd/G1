#pragma once

#include <QString>

/// 张量积 Bezier 片最小二乘拟合请求（角点语义由所选 UV 结果对应的参数化配置决定，不在此重复选择）。
struct BezierRepresentationRequest {
    int sourceMeshId = 0;
    int paramUvMeshId = 0;
    /// U 方向次数 n_u（Bernstein 阶数为 n_u+1）；双三次时取 3。
    int uDegree = 3;
    /// V 方向次数 n_v（Bernstein 阶数为 n_v+1）；双三次时取 3。
    int vDegree = 3;
    QString notes;
};
