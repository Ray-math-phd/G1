#include "DemoBezierG0.h"

#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kDeg = kDemoTwoPatchBezierDegree;
constexpr int kCp = kDemoTwoPatchBezierCpPerEdge;
static_assert(kCp == kDeg + 1, "kCp");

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

static void bernsteinBasis(int degree, double t, double* out /* degree+1 */)
{
    const int n = degree;
    const double u = std::clamp(t, 0.0, 1.0);
    for (int j = 0; j <= n; ++j) {
        const double c = binomialDouble(n, j);
        out[j] = c * std::pow(1.0 - u, static_cast<double>(n - j)) * std::pow(u, static_cast<double>(j));
    }
}

static void evalTensor(const double P[kCp][kCp][3], double u, double v, double out[3])
{
    double bu[kCp], bv[kCp];
    bernsteinBasis(kDeg, u, bu);
    bernsteinBasis(kDeg, v, bv);
    out[0] = out[1] = out[2] = 0.0;
    for (int i = 0; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double w = bu[i] * bv[j];
            out[0] += w * P[i][j][0];
            out[1] += w * P[i][j][1];
            out[2] += w * P[i][j][2];
        }
    }
}

static bool buildObjFromUvGrid(const std::vector<std::array<double, 3>>& grid,
                               int nu,
                               int nv,
                               const QVector3D& faceRgb,
                               ObjMeshCpu& out,
                               QString* errorMessage,
                               const char* contextTag)
{
    if (nu < 2 || nv < 2) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("%1：网格分辨率不足").arg(QString::fromUtf8(contextTag));
        }
        return false;
    }
    const int nuv = nu * nv;
    if (static_cast<int>(grid.size()) < nuv) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("%1：顶点数不足").arg(QString::fromUtf8(contextTag));
        }
        return false;
    }

    std::vector<float> interleaved(static_cast<size_t>(nuv) * 6u, 0.f);
    QVector3D mn;
    QVector3D mx;
    bool have = false;
    for (int t = 0; t < nuv; ++t) {
        const size_t o = static_cast<size_t>(t) * 6u;
        const double x = grid[static_cast<size_t>(t)][0];
        const double y = grid[static_cast<size_t>(t)][1];
        const double z = grid[static_cast<size_t>(t)][2];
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
        return static_cast<unsigned int>(iu * nv + iv);
    };

    std::vector<unsigned int> tris;
    std::vector<unsigned int> edges;
    tris.reserve(static_cast<size_t>(nu - 1) * (nv - 1) * 6u);
    edges.reserve(static_cast<size_t>(nu - 1) * nv * 2u + static_cast<size_t>(nv - 1) * nu * 2u);

    for (int iu = 0; iu < nu - 1; ++iu) {
        for (int iv = 0; iv < nv - 1; ++iv) {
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
    for (int iu = 0; iu < nu - 1; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            edges.push_back(vid(iu, iv));
            edges.push_back(vid(iu + 1, iv));
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv - 1; ++iv) {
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

} // namespace

bool demoG0TwoPatchFillControlNet(double outPatch01[kCp][kCp][3], double outPatch12[kCp][kCp][3], QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double (*P1)[kCp][3] = outPatch01;
    double (*P2)[kCp][3] = outPatch12;

    for (int i = 0; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double ui = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vj = static_cast<double>(j) / static_cast<double>(kDeg);
            const double z =
                0.38 * std::sin(0.85 * kPi * ui) * std::cos(0.75 * kPi * vj) + 0.14 * ui * vj + 0.06 * std::sin(1.9 * kPi * vj);
            P1[i][j][0] = ui;
            P1[i][j][1] = vj;
            P1[i][j][2] = z;
        }
    }

    for (int j = 0; j < kCp; ++j) {
        P2[0][j][0] = P1[kDeg][j][0];
        P2[0][j][1] = P1[kDeg][j][1];
        P2[0][j][2] = P1[kDeg][j][2];
    }

    for (int i = 1; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double ui = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vj = static_cast<double>(j) / static_cast<double>(kDeg);
            const double baseZ = P2[0][j][2];
            const double bump =
                0.22 * std::sin(1.1 * kPi * ui) * std::sin(0.9 * kPi * vj) + 0.11 * std::cos(1.4 * kPi * vj + 0.3 * ui);
            P2[i][j][0] = 1.0 + ui + 0.04 * std::sin(1.7 * kPi * vj + static_cast<double>(i));
            P2[i][j][1] = vj + 0.03 * std::sin(1.2 * kPi * ui);
            P2[i][j][2] = baseZ + 0.26 * ui + bump;
        }
    }

    return true;
}

bool demoG0TwoPatchSampleToObjMeshes(const double patch01[kCp][kCp][3],
                                     const double patch12[kCp][kCp][3],
                                     ObjMeshCpu& outPatch01,
                                     ObjMeshCpu& outPatch12,
                                     QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }
    outPatch01 = ObjMeshCpu{};
    outPatch12 = ObjMeshCpu{};

    constexpr int kNs = 40;
    const int nu = kNs;
    const int nv = kNs;
    std::vector<std::array<double, 3>> g1(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g2(static_cast<size_t>(nu * nv));

    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch01, u, v, p);
            g1[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch12, u, v, p);
            g2[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }

    const QVector3D kRgb1(0.92f, 0.55f, 0.18f);
    const QVector3D kRgb2(0.28f, 0.72f, 0.42f);
    if (!buildObjFromUvGrid(g1, nu, nv, kRgb1, outPatch01, errorMessage, "demo_g0")) {
        return false;
    }
    if (!buildObjFromUvGrid(g2, nu, nv, kRgb2, outPatch12, errorMessage, "demo_g0")) {
        return false;
    }

    return true;
}

bool demoG0TwoPatchBuildTwoBezierPatches(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch12, QString* errorMessage)
{
    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    if (!demoG0TwoPatchFillControlNet(P1, P2, errorMessage)) {
        return false;
    }
    return demoG0TwoPatchSampleToObjMeshes(P1, P2, outPatch01, outPatch12, errorMessage);
}

bool demoG0ThreePatchFillControlNet(double outPatch01[kCp][kCp][3],
                                    double outPatch12[kCp][kCp][3],
                                    double outPatch13[kCp][kCp][3],
                                    QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }
    if (!demoG0TwoPatchFillControlNet(outPatch01, outPatch12, errorMessage)) {
        return false;
    }
    double (*P1)[kCp][3] = outPatch01;
    double (*P3)[kCp][3] = outPatch13;

    for (int i = 0; i < kCp; ++i) {
        for (int c = 0; c < 3; ++c) {
            P3[i][0][c] = P1[i][kDeg][c];
        }
    }
    for (int i = 0; i < kCp; ++i) {
        for (int j = 1; j < kCp; ++j) {
            const double ui = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vjp = static_cast<double>(j) / static_cast<double>(kDeg);
            const double baseZ = P3[i][0][2];
            const double bump =
                0.20 * std::sin(1.05 * kPi * ui) * std::sin(0.95 * kPi * vjp) + 0.10 * std::cos(1.35 * kPi * vjp + 0.25 * ui);
            P3[i][j][0] = P3[i][0][0] + 0.03 * std::sin(1.5 * kPi * vjp + static_cast<double>(j));
            P3[i][j][1] = 1.0 + vjp + 0.025 * std::sin(1.1 * kPi * ui + static_cast<double>(j));
            P3[i][j][2] = baseZ + 0.24 * vjp + bump;
        }
    }
    return true;
}

bool demoG0ThreePatchSampleToObjMeshes(const double patch01[kCp][kCp][3],
                                      const double patch12[kCp][kCp][3],
                                      const double patch13[kCp][kCp][3],
                                      ObjMeshCpu& outPatch01,
                                      ObjMeshCpu& outPatch12,
                                      ObjMeshCpu& outPatch13,
                                      QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }
    outPatch01 = ObjMeshCpu{};
    outPatch12 = ObjMeshCpu{};
    outPatch13 = ObjMeshCpu{};

    constexpr int kNs = 40;
    const int nu = kNs;
    const int nv = kNs;
    std::vector<std::array<double, 3>> g1(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g2(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g3(static_cast<size_t>(nu * nv));

    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch01, u, v, p);
            g1[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch12, u, v, p);
            g2[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch13, u, v, p);
            g3[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }

    const QVector3D kRgb1(0.92f, 0.55f, 0.18f);
    const QVector3D kRgb2(0.28f, 0.72f, 0.42f);
    const QVector3D kRgb3(0.52f, 0.42f, 0.88f);
    if (!buildObjFromUvGrid(g1, nu, nv, kRgb1, outPatch01, errorMessage, "demo_g0_3patch")) {
        return false;
    }
    if (!buildObjFromUvGrid(g2, nu, nv, kRgb2, outPatch12, errorMessage, "demo_g0_3patch")) {
        return false;
    }
    if (!buildObjFromUvGrid(g3, nu, nv, kRgb3, outPatch13, errorMessage, "demo_g0_3patch")) {
        return false;
    }
    return true;
}

bool demoG0ThreePatchBuildThreeBezierPatches(ObjMeshCpu& outPatch01,
                                            ObjMeshCpu& outPatch12,
                                            ObjMeshCpu& outPatch13,
                                            QString* errorMessage)
{
    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    double P3[kCp][kCp][3];
    if (!demoG0ThreePatchFillControlNet(P1, P2, P3, errorMessage)) {
        return false;
    }
    return demoG0ThreePatchSampleToObjMeshes(P1, P2, P3, outPatch01, outPatch12, outPatch13, errorMessage);
}

bool demoG0FourPatchFillControlNet(double outPatch0[kCp][kCp][3],
                                   double outPatch1[kCp][kCp][3],
                                   double outPatch2[kCp][kCp][3],
                                   double outPatch3[kCp][kCp][3],
                                   QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double (*P0)[kCp][3] = outPatch0;
    double (*P1)[kCp][3] = outPatch1;
    double (*P2)[kCp][3] = outPatch2;
    double (*P3)[kCp][3] = outPatch3;

    for (int i = 0; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double ui = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vj = static_cast<double>(j) / static_cast<double>(kDeg);
            const double z =
                0.38 * std::sin(0.85 * kPi * ui) * std::cos(0.75 * kPi * vj) + 0.14 * ui * vj + 0.06 * std::sin(1.9 * kPi * vj);
            P0[i][j][0] = ui;
            P0[i][j][1] = vj;
            P0[i][j][2] = z;
        }
    }

    for (int j = 0; j < kCp; ++j) {
        P1[kDeg][j][0] = P0[0][j][0];
        P1[kDeg][j][1] = P0[0][j][1];
        P1[kDeg][j][2] = P0[0][j][2];
    }

    for (int i = 0; i < kDeg; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double alpha = static_cast<double>(kDeg - i) / static_cast<double>(kDeg);
            const double vj = static_cast<double>(j) / static_cast<double>(kDeg);
            const double baseZ = P1[kDeg][j][2];
            const double bump =
                0.22 * std::sin(1.1 * kPi * alpha) * std::sin(0.9 * kPi * vj) + 0.11 * std::cos(1.4 * kPi * vj + 0.3 * static_cast<double>(i));
            P1[i][j][0] = -1.0 + static_cast<double>(i) / static_cast<double>(kDeg) + 0.04 * std::sin(1.7 * kPi * vj + static_cast<double>(i));
            P1[i][j][1] = vj + 0.03 * std::sin(1.2 * kPi * alpha);
            P1[i][j][2] = baseZ + 0.26 * alpha + bump;
        }
    }

    for (int i = 0; i < kCp; ++i) {
        P2[i][kDeg][0] = P1[i][0][0];
        P2[i][kDeg][1] = P1[i][0][1];
        P2[i][kDeg][2] = P1[i][0][2];
    }

    for (int i = 0; i < kCp; ++i) {
        for (int j = 0; j < kDeg; ++j) {
            const double ui = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vjp = static_cast<double>(j) / static_cast<double>(kDeg);
            const double beta = static_cast<double>(kDeg - j) / static_cast<double>(kDeg);
            const double baseZ = P2[i][kDeg][2];
            const double bump =
                0.20 * std::sin(1.05 * kPi * ui) * std::sin(0.95 * kPi * vjp) + 0.10 * std::cos(1.35 * kPi * vjp + 0.25 * ui);
            P2[i][j][0] = P2[i][kDeg][0] + 0.03 * std::sin(1.5 * kPi * vjp + static_cast<double>(j));
            P2[i][j][1] = -1.0 + vjp + 0.025 * std::sin(1.1 * kPi * ui + static_cast<double>(j));
            P2[i][j][2] = baseZ + 0.24 * beta + bump;
        }
    }

    for (int j = 0; j < kCp; ++j) {
        P3[0][j][0] = P2[kDeg][j][0];
        P3[0][j][1] = P2[kDeg][j][1];
        P3[0][j][2] = P2[kDeg][j][2];
    }

    for (int i = 1; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double seamU = static_cast<double>(i) / static_cast<double>(kDeg);
            const double vj = static_cast<double>(j) / static_cast<double>(kDeg);
            const double baseZ = P3[0][j][2];
            const double bump =
                0.21 * std::sin(1.08 * kPi * seamU) * std::sin(0.92 * kPi * vj) + 0.105 * std::cos(1.38 * kPi * vj + 0.28 * static_cast<double>(i));
            P3[i][j][0] = static_cast<double>(i) / static_cast<double>(kDeg) + 0.035 * std::sin(1.65 * kPi * vj + static_cast<double>(i));
            P3[i][j][1] = -1.0 + vj + 0.028 * std::sin(1.15 * kPi * seamU);
            P3[i][j][2] = baseZ + 0.25 * seamU + bump;
        }
    }

    for (int i = 0; i < kCp; ++i) {
        for (int c = 0; c < 3; ++c) {
            P0[i][0][c] = P3[i][kDeg][c];
        }
    }

    for (int c = 0; c < 3; ++c) {
        const double cc = P0[0][0][c];
        P1[kDeg][0][c] = cc;
        P2[kDeg][kDeg][c] = cc;
        P3[0][kDeg][c] = cc;
    }

    return true;
}

bool demoG0FourPatchSampleToObjMeshes(const double patch0[kCp][kCp][3],
                                      const double patch1[kCp][kCp][3],
                                      const double patch2[kCp][kCp][3],
                                      const double patch3[kCp][kCp][3],
                                      ObjMeshCpu& outPatch0,
                                      ObjMeshCpu& outPatch1,
                                      ObjMeshCpu& outPatch2,
                                      ObjMeshCpu& outPatch3,
                                      QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }
    outPatch0 = ObjMeshCpu{};
    outPatch1 = ObjMeshCpu{};
    outPatch2 = ObjMeshCpu{};
    outPatch3 = ObjMeshCpu{};

    constexpr int kNs = 40;
    const int nu = kNs;
    const int nv = kNs;
    std::vector<std::array<double, 3>> g0(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g1(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g2(static_cast<size_t>(nu * nv));
    std::vector<std::array<double, 3>> g3(static_cast<size_t>(nu * nv));

    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch0, u, v, p);
            g0[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch1, u, v, p);
            g1[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch2, u, v, p);
            g2[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(patch3, u, v, p);
            g3[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }

    const QVector3D kRgb0(0.92f, 0.55f, 0.18f);
    const QVector3D kRgb1(0.28f, 0.72f, 0.42f);
    const QVector3D kRgb2(0.52f, 0.42f, 0.88f);
    const QVector3D kRgb3(0.35f, 0.68f, 0.82f);
    if (!buildObjFromUvGrid(g0, nu, nv, kRgb0, outPatch0, errorMessage, "demo_g0_4patch")) {
        return false;
    }
    if (!buildObjFromUvGrid(g1, nu, nv, kRgb1, outPatch1, errorMessage, "demo_g0_4patch")) {
        return false;
    }
    if (!buildObjFromUvGrid(g2, nu, nv, kRgb2, outPatch2, errorMessage, "demo_g0_4patch")) {
        return false;
    }
    if (!buildObjFromUvGrid(g3, nu, nv, kRgb3, outPatch3, errorMessage, "demo_g0_4patch")) {
        return false;
    }
    return true;
}

bool demoG0FourPatchBuildFourBezierPatches(ObjMeshCpu& outPatch0,
                                           ObjMeshCpu& outPatch1,
                                           ObjMeshCpu& outPatch2,
                                           ObjMeshCpu& outPatch3,
                                           QString* errorMessage)
{
    double P0[kCp][kCp][3];
    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    double P3[kCp][kCp][3];
    if (!demoG0FourPatchFillControlNet(P0, P1, P2, P3, errorMessage)) {
        return false;
    }
    return demoG0FourPatchSampleToObjMeshes(P0, P1, P2, P3, outPatch0, outPatch1, outPatch2, outPatch3, errorMessage);
}
