#pragma once

// CGAL::Surface_mesh 与 ObjMeshCpu / 视口上传链。
// OBJ 等格式由 CGAL::Polygon_mesh_processing::IO::read_polygon_mesh 读入，再转为 ObjMeshCpu。

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>

#include "ObjLoader.h"

#include <QString>
#include <vector>

using CgalEpickSurfaceMesh = CGAL::Surface_mesh<CGAL::Exact_predicates_inexact_constructions_kernel::Point_3>;

/// 使用 CGAL（polygon soup → repair → mesh）读取文件，支持扩展名：.obj / .off / .ply / .stl 等。
bool readPolygonMeshFile(const QString& filePath, CgalEpickSurfaceMesh& outMesh, QString* errorMessage = nullptr);

/// 读文件并转为 ObjMeshCpu（内部不保留 Surface_mesh 副本）。
bool loadObjMeshCpuViaCgal(const QString& filePath, ObjMeshCpu& out, QString* errorMessage = nullptr);

bool cgalSurfaceMeshToObjMeshCpu(const CgalEpickSurfaceMesh& sm, ObjMeshCpu& out, QString* errorMessage = nullptr);

/// 收集位于网格边界上的顶点 `Vertex_index::idx()`，升序去重，供参数化 UI 等使用。
void cgalMeshCollectBoundaryVertexIndicesSorted(const CgalEpickSurfaceMesh& sm, std::vector<int>* outSortedUnique);

/// 沿一条主边界环（`is_border` 半边 + `next` 遍历）输出顶点 idx 的有序序列（闭合，长度≥3）；无边界则返回 false。
bool cgalMeshCollectOrderedBorderVertexIndices(const CgalEpickSurfaceMesh& sm, std::vector<int>* outOrderedIdx);
