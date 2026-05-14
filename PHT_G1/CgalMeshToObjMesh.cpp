#include "CgalMeshToObjMesh.h"

#include <CGAL/Polygon_mesh_processing/IO/polygon_mesh_io.h>

#include <QByteArray>

#include <algorithm>
#include <map>
#include <string>

namespace {

static void appendTriangulatedFace(const std::vector<int>& corner, std::vector<unsigned int>& tris,
                                   std::vector<unsigned int>& edges)
{
    if (corner.size() < 3) {
        return;
    }
    for (size_t k = 1; k + 1 < corner.size(); ++k) {
        tris.push_back(static_cast<unsigned int>(corner[0]));
        tris.push_back(static_cast<unsigned int>(corner[k]));
        tris.push_back(static_cast<unsigned int>(corner[k + 1]));
    }
    for (size_t k = 0; k < corner.size(); ++k) {
        const unsigned int a = static_cast<unsigned int>(corner[k]);
        const unsigned int b = static_cast<unsigned int>(corner[(k + 1) % corner.size()]);
        edges.push_back(a);
        edges.push_back(b);
    }
}

} // namespace

bool readPolygonMeshFile(const QString& filePath, CgalEpickSurfaceMesh& outMesh, QString* errorMessage)
{
    const QByteArray pathUtf8 = filePath.toUtf8();
    const std::string fname(pathUtf8.constData(), static_cast<std::size_t>(pathUtf8.size()));

    if (!CGAL::Polygon_mesh_processing::IO::read_polygon_mesh(fname, outMesh)) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("CGAL 读取失败（Polygon_mesh_processing::IO::read_polygon_mesh）。");
        }
        return false;
    }
    if (outMesh.is_empty()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("CGAL 读入的网格为空。");
        }
        return false;
    }
    return true;
}

bool loadObjMeshCpuViaCgal(const QString& filePath, ObjMeshCpu& out, QString* errorMessage)
{
    out = ObjMeshCpu{};
    CgalEpickSurfaceMesh mesh;
    if (!readPolygonMeshFile(filePath, mesh, errorMessage)) {
        return false;
    }
    return cgalSurfaceMeshToObjMeshCpu(mesh, out, errorMessage);
}

bool cgalSurfaceMeshToObjMeshCpu(const CgalEpickSurfaceMesh& sm, ObjMeshCpu& out, QString* errorMessage)
{
    out = ObjMeshCpu{};
    if (sm.is_empty()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Surface_mesh 为空");
        }
        return false;
    }

    std::size_t maxIdx = 0;
    for (auto vi : sm.vertices()) {
        maxIdx = (std::max)(maxIdx, static_cast<std::size_t>(vi.idx()));
    }
    const std::size_t slotCount = maxIdx + 1;

    std::map<CgalEpickSurfaceMesh::Vertex_index, unsigned> vid;
    std::vector<float> interleaved(slotCount * 6u, 0.f);
    const QVector3D meshRgb(0.62f, 0.72f, 0.88f);

    for (auto vi : sm.vertices()) {
        const unsigned slot = static_cast<unsigned>(vi.idx());
        if (static_cast<std::size_t>(slot) >= slotCount) {
            if (errorMessage) {
                *errorMessage = QStringLiteral("Surface_mesh 顶点 idx 超出预期范围");
            }
            return false;
        }
        vid[vi] = slot;
        const auto& p = sm.point(vi);
        const size_t o = static_cast<size_t>(slot) * 6u;
        interleaved[o + 0] = static_cast<float>(p.x());
        interleaved[o + 1] = static_cast<float>(p.y());
        interleaved[o + 2] = static_cast<float>(p.z());
        interleaved[o + 3] = meshRgb.x();
        interleaved[o + 4] = meshRgb.y();
        interleaved[o + 5] = meshRgb.z();
    }

    std::vector<unsigned int> tris;
    std::vector<unsigned int> edges;

    for (auto fi : sm.faces()) {
        const CgalEpickSurfaceMesh::Halfedge_index h0 = sm.halfedge(fi);
        std::vector<int> corner;
        CgalEpickSurfaceMesh::Halfedge_index hi = h0;
        do {
            const CgalEpickSurfaceMesh::Vertex_index v = sm.target(hi);
            const auto it = vid.find(v);
            if (it == vid.end()) {
                if (errorMessage) {
                    *errorMessage = QStringLiteral("Surface_mesh 面引用了无效顶点");
                }
                return false;
            }
            corner.push_back(static_cast<int>(it->second));
            hi = sm.next(hi);
        } while (hi != h0);
        appendTriangulatedFace(corner, tris, edges);
    }

    if (tris.empty()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Surface_mesh 中无三角面");
        }
        return false;
    }

    QVector3D mn;
    QVector3D mx;
    bool havePt = false;
    for (auto vi : sm.vertices()) {
        const auto& p = sm.point(vi);
        const QVector3D q(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
        if (!havePt) {
            mn = mx = q;
            havePt = true;
        } else {
            mn.setX(std::min(mn.x(), q.x()));
            mn.setY(std::min(mn.y(), q.y()));
            mn.setZ(std::min(mn.z(), q.z()));
            mx.setX(std::max(mx.x(), q.x()));
            mx.setY(std::max(mx.y(), q.y()));
            mx.setZ(std::max(mx.z(), q.z()));
        }
    }
    if (!havePt) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Surface_mesh 无顶点");
        }
        return false;
    }

    out.interleaved = std::move(interleaved);
    out.triIndices = std::move(tris);
    out.edgeIndices = std::move(edges);
    out.minCorner = mn;
    out.maxCorner = mx;
    out.valid = true;
    return true;
}

static bool cgalVertexOnBorder(const CgalEpickSurfaceMesh& mesh, CgalEpickSurfaceMesh::Vertex_index v)
{
    for (auto h : mesh.halfedges_around_target(mesh.halfedge(v))) {
        if (mesh.is_border(h)) {
            return true;
        }
    }
    return false;
}

void cgalMeshCollectBoundaryVertexIndicesSorted(const CgalEpickSurfaceMesh& sm, std::vector<int>* outSortedUnique)
{
    if (!outSortedUnique) {
        return;
    }
    outSortedUnique->clear();
    for (auto vi : sm.vertices()) {
        if (cgalVertexOnBorder(sm, vi)) {
            outSortedUnique->push_back(static_cast<int>(vi.idx()));
        }
    }
    std::sort(outSortedUnique->begin(), outSortedUnique->end());
    outSortedUnique->erase(std::unique(outSortedUnique->begin(), outSortedUnique->end()), outSortedUnique->end());
}

bool cgalMeshCollectOrderedBorderVertexIndices(const CgalEpickSurfaceMesh& sm, std::vector<int>* outOrderedIdx)
{
    if (!outOrderedIdx) {
        return false;
    }
    outOrderedIdx->clear();
    using Vertex_index = CgalEpickSurfaceMesh::Vertex_index;
    using Halfedge_index = CgalEpickSurfaceMesh::Halfedge_index;

    Halfedge_index startH;
    bool foundStart = false;
    for (Halfedge_index h : sm.halfedges()) {
        if (sm.is_border(h)) {
            startH = h;
            foundStart = true;
            break;
        }
    }
    if (!foundStart) {
        return false;
    }

    Halfedge_index h = startH;
    std::size_t guard = 0;
    const std::size_t maxSteps = sm.number_of_halfedges() + 2;
    do {
        if (++guard > maxSteps) {
            return false;
        }
        const Vertex_index v = sm.target(h);
        outOrderedIdx->push_back(static_cast<int>(v.idx()));
        h = sm.next(h);
    } while (h != startH);

    return outOrderedIdx->size() >= 3;
}
