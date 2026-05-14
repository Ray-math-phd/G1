#pragma once

#include "BarycentricParameterizationRequest.h"
#include "CgalMeshToObjMesh.h"

#include <QString>
#include <utility>
#include <vector>

/// 对 `src` 的副本执行 Barycentric + Square_border_arc_length 参数化，生成 UV 平面网格的 ObjMeshCpu，
/// 并可选输出同拓扑的 `Surface_mesh`（顶点为 (u*Ulen, v*Vlen, 0)）。
/// `outRawUv01ByVertexIdx` 若非空，则写入 CGAL 参数域 [0,1]^2 下的 (u,v)，下标为 `Vertex_index::idx()`。
bool barycentricParameterizeToObjMeshCpu(const CgalEpickSurfaceMesh& src,
                                         const BarycentricParameterizationRequest& req,
                                         ObjMeshCpu& outObj,
                                         CgalEpickSurfaceMesh& outPlaneMesh,
                                         QString* errorMessage = nullptr,
                                         std::vector<std::pair<double, double>>* outRawUv01ByVertexIdx = nullptr);
