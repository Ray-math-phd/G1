#include "BezierSurfaceFit.h"
#include "CgalMeshToObjMesh.h"

#include <CGAL/number_utils.h>

#include <QVector3D>

#include <Eigen/Cholesky>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

using Mesh = CgalEpickSurfaceMesh;
using Vertex_index = Mesh::Vertex_index;

static double binomialDouble(int n, int k)
{
    if (k < 0 || k > n) {
        return 0.0;
    }
    if (k > n - k) {
        k = n - k;
    }
    double r = 1.0;
    for (int i = 1; i <= k; ++i) {
        r *= static_cast<double>(n - k + i) / static_cast<double>(i);
    }
    return r;
}

static void bernsteinBasis(int degree, double t, std::vector<double>& out)
{
    const int n = degree;
    out.resize(static_cast<size_t>(n) + 1);
    const double u = std::clamp(t, 0.0, 1.0);
    for (int j = 0; j <= n; ++j) {
        const double c = binomialDouble(n, j);
        out[static_cast<size_t>(j)] =
            c * std::pow(1.0 - u, static_cast<double>(n - j)) * std::pow(u, static_cast<double>(j));
    }
}

static void fillPhiRow(int nu, int nv, double u, double v, Eigen::VectorXd& phi)
{
    std::vector<double> bu, bv;
    bernsteinBasis(nu, u, bu);
    bernsteinBasis(nv, v, bv);
    const int cu = nu + 1;
    const int cv = nv + 1;
    phi.resize(cu * cv);
    int c = 0;
    for (int j = 0; j <= nu; ++j) {
        for (int k = 0; k <= nv; ++k) {
            phi[c++] = bu[static_cast<size_t>(j)] * bv[static_cast<size_t>(k)];
        }
    }
}

static bool buildObjFromQuadGrid3d(const std::vector<std::array<double, 3>>& grid,
                                   int nuVerts,
                                   int nvVerts,
                                   const QVector3D& faceRgb,
                                   ObjMeshCpu& out,
                                   QString* errorMessage)
{
    if (nuVerts < 2 || nvVerts < 2) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Bezier 网格分辨率不足");
        }
        return false;
    }
    const int nuv = nuVerts * nvVerts;
    if (static_cast<int>(grid.size()) < nuv) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Bezier 顶点缓冲尺寸不足");
        }
        return false;
    }

    std::vector<float> interleaved(static_cast<size_t>(nuv) * 6u, 0.f);
    QVector3D mn;
    QVector3D mx;
    bool have = false;
    for (int i = 0; i < nuv; ++i) {
        const size_t o = static_cast<size_t>(i) * 6u;
        const double x = grid[static_cast<size_t>(i)][0];
        const double y = grid[static_cast<size_t>(i)][1];
        const double z = grid[static_cast<size_t>(i)][2];
        interleaved[o + 0] = static_cast<float>(x);
        interleaved[o + 1] = static_cast<float>(y);
        interleaved[o + 2] = static_cast<float>(z);
        interleaved[o + 3] = faceRgb.x();
        interleaved[o + 4] = faceRgb.y();
        interleaved[o + 5] = faceRgb.z();
        const QVector3D q(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        if (!have) {
            mn = mx = q;
            have = true;
        } else {
            mn.setX(std::min(mn.x(), q.x()));
            mn.setY(std::min(mn.y(), q.y()));
            mn.setZ(std::min(mn.z(), q.z()));
            mx.setX(std::max(mx.x(), q.x()));
            mx.setY(std::max(mx.y(), q.y()));
            mx.setZ(std::max(mx.z(), q.z()));
        }
    }

    auto vid = [&](int iu, int iv) -> unsigned int {
        return static_cast<unsigned int>(iu * nvVerts + iv);
    };

    std::vector<unsigned int> tris;
    std::vector<unsigned int> edges;
    tris.reserve(static_cast<size_t>(nuVerts - 1) * (nvVerts - 1) * 6u);
    edges.reserve(static_cast<size_t>(nuVerts - 1) * nvVerts * 2u + static_cast<size_t>(nvVerts - 1) * nuVerts * 2u);

    for (int iu = 0; iu < nuVerts - 1; ++iu) {
        for (int iv = 0; iv < nvVerts - 1; ++iv) {
            const unsigned int a = vid(iu, iv);
            const unsigned int b = vid(iu + 1, iv);
            const unsigned int c = vid(iu + 1, iv + 1);
            const unsigned int d = vid(iu, iv + 1);
            tris.push_back(a);
            tris.push_back(b);
            tris.push_back(c);
            tris.push_back(a);
            tris.push_back(c);
            tris.push_back(d);
        }
    }
    for (int iu = 0; iu < nuVerts - 1; ++iu) {
        for (int iv = 0; iv < nvVerts; ++iv) {
            edges.push_back(vid(iu, iv));
            edges.push_back(vid(iu + 1, iv));
        }
    }
    for (int iu = 0; iu < nuVerts; ++iu) {
        for (int iv = 0; iv < nvVerts - 1; ++iv) {
            edges.push_back(vid(iu, iv));
            edges.push_back(vid(iu, iv + 1));
        }
    }

    out.interleaved = std::move(interleaved);
    out.triIndices = std::move(tris);
    out.edgeIndices = std::move(edges);
    out.minCorner = mn;
    out.maxCorner = mx;
    out.valid = true;
    return true;
}

static void evalBezierPatch(const Eigen::MatrixXd& Px,
                            const Eigen::MatrixXd& Py,
                            const Eigen::MatrixXd& Pz,
                            int nu,
                            int nv,
                            double u,
                            double v,
                            double& ox,
                            double& oy,
                            double& oz)
{
    std::vector<double> bu, bv;
    bernsteinBasis(nu, u, bu);
    bernsteinBasis(nv, v, bv);
    ox = oy = oz = 0.0;
    for (int j = 0; j <= nu; ++j) {
        for (int k = 0; k <= nv; ++k) {
            const double w = bu[static_cast<size_t>(j)] * bv[static_cast<size_t>(k)];
            ox += w * Px(j, k);
            oy += w * Py(j, k);
            oz += w * Pz(j, k);
        }
    }
}

} // namespace

bool bezierTensorPatchLeastSquaresFit(const CgalEpickSurfaceMesh& src,
                                      const std::vector<std::pair<double, double>>& uv01ByVertexIdx,
                                      int uDegree,
                                      int vDegree,
                                      double lambda,
                                      ObjMeshCpu& outFittedSurface,
                                      ObjMeshCpu& outControlNet,
                                      QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }
    outFittedSurface = ObjMeshCpu{};
    outControlNet = ObjMeshCpu{};

    if (src.is_empty()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("源网格为空");
        }
        return false;
    }
    if (uDegree < 1 || vDegree < 1) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Bezier 次数须 >= 1");
        }
        return false;
    }
    if (!(lambda > 0.0)) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("正则系数 lambda 须为正");
        }
        return false;
    }

    const int nu = uDegree;
    const int nv = vDegree;
    const int c = (nu + 1) * (nv + 1);

    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(c, c);
    Eigen::VectorXd bx = Eigen::VectorXd::Zero(c);
    Eigen::VectorXd by = Eigen::VectorXd::Zero(c);
    Eigen::VectorXd bz = Eigen::VectorXd::Zero(c);

    Eigen::VectorXd phi(c);
    int usedVerts = 0;
    for (Vertex_index vh : src.vertices()) {
        const int idx = static_cast<int>(vh.idx());
        if (idx < 0 || static_cast<std::size_t>(idx) >= uv01ByVertexIdx.size()) {
            if (errorMessage) {
                *errorMessage = QStringLiteral("UV 缓存与源网格顶点索引不一致（请重新计算参数化）");
            }
            return false;
        }
        const double u0 = uv01ByVertexIdx[static_cast<std::size_t>(idx)].first;
        const double v0 = uv01ByVertexIdx[static_cast<std::size_t>(idx)].second;
        const double u = std::clamp(u0, 0.0, 1.0);
        const double v = std::clamp(v0, 0.0, 1.0);
        fillPhiRow(nu, nv, u, v, phi);
        G.noalias() += phi * phi.transpose();
        const auto& p3 = src.point(vh);
        const double x = CGAL::to_double(p3.x());
        const double y = CGAL::to_double(p3.y());
        const double z = CGAL::to_double(p3.z());
        bx.noalias() += phi * x;
        by.noalias() += phi * y;
        bz.noalias() += phi * z;
        ++usedVerts;
    }

    if (usedVerts < c) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("顶点数少于控制点数，无法稳定拟合");
        }
        return false;
    }

    const Eigen::MatrixXd Gaug = G + lambda * Eigen::MatrixXd::Identity(c, c);
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(Gaug);
    if (ldlt.info() != Eigen::Success) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("岭回归线性系统分解失败");
        }
        return false;
    }
    const Eigen::VectorXd px = ldlt.solve(bx);
    const Eigen::VectorXd py = ldlt.solve(by);
    const Eigen::VectorXd pz = ldlt.solve(bz);
    if (!px.allFinite() || !py.allFinite() || !pz.allFinite()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("控制点求解出现非有限值");
        }
        return false;
    }

    Eigen::MatrixXd Px(nu + 1, nv + 1);
    Eigen::MatrixXd Py(nu + 1, nv + 1);
    Eigen::MatrixXd Pz(nu + 1, nv + 1);
    int t = 0;
    for (int j = 0; j <= nu; ++j) {
        for (int k = 0; k <= nv; ++k) {
            Px(j, k) = px[t];
            Py(j, k) = py[t];
            Pz(j, k) = pz[t];
            ++t;
        }
    }

    std::vector<std::array<double, 3>> ctrlPts(static_cast<size_t>(c));
    t = 0;
    for (int j = 0; j <= nu; ++j) {
        for (int k = 0; k <= nv; ++k) {
            ctrlPts[static_cast<size_t>(t)] = {Px(j, k), Py(j, k), Pz(j, k)};
            ++t;
        }
    }

    const QVector3D kCtrlFace(0.35f, 0.85f, 0.95f);
    if (!buildObjFromQuadGrid3d(ctrlPts, nu + 1, nv + 1, kCtrlFace, outControlNet, errorMessage)) {
        return false;
    }

    // 拟合曲面：与源网格同拓扑，顶点位置为 Bezier 片在参数化 (u,v) 处的值（参数化即采样点）。
    Mesh fittedSm = src;
    for (Vertex_index vh : fittedSm.vertices()) {
        const int idx = static_cast<int>(vh.idx());
        if (idx < 0 || static_cast<std::size_t>(idx) >= uv01ByVertexIdx.size()) {
            if (errorMessage) {
                *errorMessage = QStringLiteral("UV 缓存与源网格顶点索引不一致（请重新计算参数化）");
            }
            return false;
        }
        const double u0 = uv01ByVertexIdx[static_cast<std::size_t>(idx)].first;
        const double v0 = uv01ByVertexIdx[static_cast<std::size_t>(idx)].second;
        const double u = std::clamp(u0, 0.0, 1.0);
        const double v = std::clamp(v0, 0.0, 1.0);
        double ox, oy, oz;
        evalBezierPatch(Px, Py, Pz, nu, nv, u, v, ox, oy, oz);
        fittedSm.point(vh) = Mesh::Point(ox, oy, oz);
    }
    if (!cgalSurfaceMeshToObjMeshCpu(fittedSm, outFittedSurface, errorMessage)) {
        return false;
    }
    const QVector3D kFitFace(0.95f, 0.82f, 0.28f);
    const size_t nvCount = outFittedSurface.interleaved.size() / 6u;
    for (size_t vi = 0; vi < nvCount; ++vi) {
        const size_t o = vi * 6u;
        outFittedSurface.interleaved[o + 3] = kFitFace.x();
        outFittedSurface.interleaved[o + 4] = kFitFace.y();
        outFittedSurface.interleaved[o + 5] = kFitFace.z();
    }

    return true;
}
