#include "BarycentricParameterization.h"

#include <CGAL/Surface_mesh/Surface_mesh.h>
#include <CGAL/Surface_mesh/Properties.h>
#include <CGAL/number_utils.h>
#include <CGAL/surface_mesh_parameterization.h>

#include <algorithm>
#include <map>
#include <utility>
#include <vector>

namespace {

using Mesh = CgalEpickSurfaceMesh;
using Vertex_index = Mesh::Vertex_index;
using Halfedge_index = Mesh::Halfedge_index;
using Face_index = Mesh::Face_index;
using Epick = CGAL::Exact_predicates_inexact_constructions_kernel;

bool vertexOnBorder(const Mesh& mesh, Vertex_index v)
{
  for (Halfedge_index h : mesh.halfedges_around_target(mesh.halfedge(v))) {
    if (mesh.is_border(h))
      return true;
  }
  return false;
}

Halfedge_index findBorderHalfedge(const Mesh& mesh)
{
  for (Halfedge_index h : mesh.halfedges()) {
    if (mesh.is_border(h))
      return h;
  }
  return Halfedge_index();
}

/// 沿边界半边行走一圈，收集顶点序列（每个顶点按边界顺序出现一次）。
bool collectBorderVertices(const Mesh& mesh, Halfedge_index startH, std::vector<Vertex_index>* outVerts)
{
  outVerts->clear();
  if (startH == Halfedge_index())
    return false;

  Halfedge_index h = startH;
  std::size_t guard = 0;
  const std::size_t maxSteps = mesh.number_of_halfedges() + 2;
  do {
    if (++guard > maxSteps)
      return false;
    Vertex_index v = mesh.target(h);
    outVerts->push_back(v);
    h = mesh.next(h);
  } while (h != startH);

  return outVerts->size() >= 3;
}

/// 从 `borderVerts[0]` 起沿闭合边界累计弧长 `distAlong`，取首次到达/越过该距离时的「到达顶点」
///（`distAlong==0` 为 `borderVerts[0]`）。`segLen[i]` 为 `borderVerts[i]`→`borderVerts[i+1]` 的边长。
Vertex_index vertexAtBoundaryArcLength(const std::vector<Vertex_index>& borderVerts,
                                       const std::vector<double>& segLen,
                                       double total,
                                       double distAlong)
{
  const std::size_t n = borderVerts.size();
  if (n == 0)
    return Vertex_index();
  if (!(total > 0.0) || distAlong <= 0.0)
    return borderVerts[0];

  double d = distAlong;
  while (d > total)
    d -= total;
  if (d <= 0.0)
    return borderVerts[0];

  double acc = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double len = segLen[i];
    if (d <= acc + len + 1e-15)
      return borderVerts[(i + 1) % n];
    acc += len;
  }
  return borderVerts[0];
}

bool buildPlaneMeshFromUv(const Mesh& srcMesh,
                          const std::map<Vertex_index, Epick::Point_2>& uvByVertex,
                          double uLen,
                          double vLen,
                          double uTrans,
                          double vTrans,
                          Mesh& outPlane)
{
  outPlane.clear();
  std::map<Vertex_index, Vertex_index> old2new;

  for (Vertex_index v : srcMesh.vertices()) {
    auto it = uvByVertex.find(v);
    if (it == uvByVertex.end())
      return false;
    const Epick::Point_2& uv = it->second;
    const Epick::Point_3 p3(uv.x() * uLen + uTrans, uv.y() * vLen + vTrans, 0.0);
    old2new[v] = outPlane.add_vertex(p3);
  }

  for (Face_index f : srcMesh.faces()) {
    Halfedge_index h0 = srcMesh.halfedge(f);
    Halfedge_index h = h0;
    std::vector<Vertex_index> ring;
    ring.reserve(3);
    do {
      ring.push_back(old2new[srcMesh.target(h)]);
      h = srcMesh.next(h);
    } while (h != h0);

    if (ring.size() < 3)
      return false;
    outPlane.add_face(ring);
  }

  return outPlane.is_valid();
}

} // namespace

bool barycentricParameterizeToObjMeshCpu(const CgalEpickSurfaceMesh& src,
                                         const BarycentricParameterizationRequest& req,
                                         ObjMeshCpu& outObj,
                                         CgalEpickSurfaceMesh& outPlaneMesh,
                                         QString* errorMessage,
                                         std::vector<std::pair<double, double>>* outRawUv01ByVertexIdx)
{
  if (errorMessage)
    errorMessage->clear();

  Mesh mesh = src;

  if (mesh.is_empty()) {
    if (errorMessage)
      *errorMessage = QStringLiteral("网格为空");
    return false;
  }

  Halfedge_index bhd = findBorderHalfedge(mesh);
  if (bhd == Halfedge_index()) {
    if (errorMessage)
      *errorMessage = QStringLiteral("未找到边界半边（网格可能无边界）");
    return false;
  }

  using K = CGAL::Epick;
  using Point_2 = K::Point_2;

  auto uvmap = mesh.add_property_map<Vertex_index, Point_2>("v:pht_uv", Point_2(0, 0)).first;

  if (req.fixCorners) {
    std::size_t maxVid = 0;
    for (auto vxi : mesh.vertices()) {
      maxVid = (std::max)(maxVid, static_cast<std::size_t>(vxi.idx()));
    }
    Vertex_index corners[4];
    for (int i = 0; i < 4; ++i) {
      if (req.cornerVertexIdx[i] < 0) {
        if (errorMessage)
          *errorMessage = QStringLiteral("角点顶点索引无效（为负）");
        return false;
      }
      const std::size_t u = static_cast<std::size_t>(req.cornerVertexIdx[i]);
      if (u > maxVid) {
        if (errorMessage)
          *errorMessage = QStringLiteral("角点顶点索引超出顶点数量");
        return false;
      }
      const Vertex_index vi(u);
      if (!vertexOnBorder(mesh, vi)) {
        if (errorMessage)
          *errorMessage = QStringLiteral("角点顶点不在网格边界上");
        return false;
      }
      corners[i] = vi;
    }

    CGAL::Surface_mesh_parameterization::Square_border_arc_length_parameterizer_3<Mesh> border(
        corners[0], corners[1], corners[2], corners[3]);
    CGAL::Surface_mesh_parameterization::Barycentric_mapping_parameterizer_3<Mesh, decltype(border)> parameterizer(border);

    const CGAL::Surface_mesh_parameterization::Error_code ec =
        CGAL::Surface_mesh_parameterization::parameterize(mesh, parameterizer, bhd, uvmap);
    if (ec != CGAL::Surface_mesh_parameterization::OK) {
      if (errorMessage)
        *errorMessage = QString::fromUtf8(
            CGAL::Surface_mesh_parameterization::get_error_message(static_cast<int>(ec)));
      return false;
    }
  } else {
    std::vector<Vertex_index> borderVerts;
    if (!collectBorderVertices(mesh, bhd, &borderVerts)) {
      if (errorMessage)
        *errorMessage = QStringLiteral("无法沿边界收集顶点序列");
      return false;
    }

    const std::size_t n = borderVerts.size();
    std::vector<double> segLen(n, 0.0);
    double total = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const Vertex_index a = borderVerts[i];
      const Vertex_index b = borderVerts[(i + 1) % n];
      const double d = CGAL::sqrt(CGAL::squared_distance(mesh.point(a), mesh.point(b)));
      segLen[i] = d;
      total += d;
    }
    if (!(total > 0.0)) {
      if (errorMessage)
        *errorMessage = QStringLiteral("边界总弧长为零");
      return false;
    }

    const Vertex_index c0 = vertexAtBoundaryArcLength(borderVerts, segLen, total, 0.0);
    const Vertex_index c1 = vertexAtBoundaryArcLength(borderVerts, segLen, total, 0.25 * total);
    const Vertex_index c2 = vertexAtBoundaryArcLength(borderVerts, segLen, total, 0.5 * total);
    const Vertex_index c3 = vertexAtBoundaryArcLength(borderVerts, segLen, total, 0.75 * total);

    CGAL::Surface_mesh_parameterization::Square_border_arc_length_parameterizer_3<Mesh> border(c0, c1, c2, c3);
    CGAL::Surface_mesh_parameterization::Barycentric_mapping_parameterizer_3<Mesh, decltype(border)> parameterizer(border);

    const CGAL::Surface_mesh_parameterization::Error_code ec =
        CGAL::Surface_mesh_parameterization::parameterize(mesh, parameterizer, bhd, uvmap);
    if (ec != CGAL::Surface_mesh_parameterization::OK) {
      if (errorMessage)
        *errorMessage = QString::fromUtf8(
            CGAL::Surface_mesh_parameterization::get_error_message(static_cast<int>(ec)));
      return false;
    }
  }

  std::map<Vertex_index, Point_2> uvByVertex;
  for (Vertex_index v : mesh.vertices())
    uvByVertex[v] = uvmap[v];

  if (outRawUv01ByVertexIdx) {
    outRawUv01ByVertexIdx->clear();
    std::size_t maxIdx = 0;
    for (auto vxi : mesh.vertices()) {
      maxIdx = (std::max)(maxIdx, static_cast<std::size_t>(vxi.idx()));
    }
    outRawUv01ByVertexIdx->assign(maxIdx + 1, std::make_pair(0.0, 0.0));
    for (auto vxi : mesh.vertices()) {
      const Point_2& p2 = uvmap[vxi];
      const std::size_t ix = static_cast<std::size_t>(vxi.idx());
      (*outRawUv01ByVertexIdx)[ix] = std::make_pair(CGAL::to_double(p2.x()), CGAL::to_double(p2.y()));
    }
  }

  if (!buildPlaneMeshFromUv(mesh, uvByVertex, req.paramULength, req.paramVLength, req.paramUTranslate,
                            req.paramVTranslate, outPlaneMesh)) {
    if (errorMessage)
      *errorMessage = QStringLiteral("构建 UV 平面网格失败");
    return false;
  }

  if (!cgalSurfaceMeshToObjMeshCpu(outPlaneMesh, outObj, errorMessage)) {
    if (errorMessage && errorMessage->isEmpty())
      *errorMessage = QStringLiteral("转换为 ObjMeshCpu 失败");
    return false;
  }

  return true;
}
