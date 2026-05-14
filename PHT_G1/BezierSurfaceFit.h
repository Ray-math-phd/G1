#pragma once

#include "CgalMeshToObjMesh.h"

#include <QString>
#include <utility>
#include <vector>

/// 单张张量积 Bezier 片：在 [0,1]^2 上用 Bernstein 基对 `src` 顶点做岭回归最小二乘（λ 固定），
/// 得到控制点四边形网格；**拟合曲面**与 `src` **同拓扑**，顶点为 Bezier 在参数化 UV 处的值（参数化即采样）。
bool bezierTensorPatchLeastSquaresFit(const CgalEpickSurfaceMesh& src,
                                      const std::vector<std::pair<double, double>>& uv01ByVertexIdx,
                                      int uDegree,
                                      int vDegree,
                                      double lambda,
                                      ObjMeshCpu& outFittedSurface,
                                      ObjMeshCpu& outControlNet,
                                      QString* errorMessage = nullptr);
