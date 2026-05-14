#include "MeshViewport.h"

#include "BarycentricParameterization.h"
#include "BezierRepresentationRequest.h"
#include "BezierSurfaceFit.h"

#include <QColor>
#include <QEvent>
#include <QFont>
#include <QFontMetrics>
#include <QMouseEvent>
#include <QPainter>
#include <QQuaternion>
#include <QVector4D>
#include <QWheelEvent>
#include <QtGlobal>
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace {

// 部分环境下 glDrawElements 异常而 glDrawArrays 正常：Demo 与导入网格的三角/边改为展开顶点用 drawArrays。
static const char* kVsSolidSrc = R"glsl(
#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 color;
uniform mat4 mvp;
out vec3 v_color;
void main() {
    gl_Position = mvp * vec4(position, 1.0);
    v_color = color;
}
)glsl";

static const char* kVsPointsSrc = R"glsl(
#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 color;
uniform mat4 mvp;
uniform float u_pointSize;
out vec3 v_color;
void main() {
    gl_Position = mvp * vec4(position, 1.0);
    v_color = color;
    gl_PointSize = u_pointSize;
}
)glsl";

static const char* kFsSrc = R"glsl(
#version 330 core
in vec3 v_color;
uniform float u_alpha;
out vec4 fragColor;
void main() {
    fragColor = vec4(v_color, u_alpha);
}
)glsl";

static void appendInterleavedVertex(const std::vector<float>& src, unsigned vertIndex, std::vector<float>& dst)
{
    const size_t o = static_cast<size_t>(vertIndex) * 6;
    if (o + 5 >= src.size()) {
        return;
    }
    for (int j = 0; j < 6; ++j) {
        dst.push_back(src[o + static_cast<size_t>(j)]);
    }
}

static void appendPositionWithColor(const std::vector<float>& src, size_t vertIndex, const QVector3D& rgb,
                                    std::vector<float>& dst)
{
    constexpr size_t kStride = 6;
    if (src.size() < kStride) {
        return;
    }
    const size_t nVerts = src.size() / kStride;
    if (vertIndex >= nVerts) {
        return;
    }
    const size_t o = vertIndex * kStride;
    dst.push_back(src[o + 0]);
    dst.push_back(src[o + 1]);
    dst.push_back(src[o + 2]);
    dst.push_back(rgb.x());
    dst.push_back(rgb.y());
    dst.push_back(rgb.z());
}

static void appendLine(std::vector<float>& buf, const QVector3D& a, const QVector3D& b,
                       const QVector3D& ca, const QVector3D& cb)
{
    buf.push_back(a.x());
    buf.push_back(a.y());
    buf.push_back(a.z());
    buf.push_back(ca.x());
    buf.push_back(ca.y());
    buf.push_back(ca.z());
    buf.push_back(b.x());
    buf.push_back(b.y());
    buf.push_back(b.z());
    buf.push_back(cb.x());
    buf.push_back(cb.y());
    buf.push_back(cb.z());
}

/// 默认「正」视角：从 (+X,+Y,+Z) 等倾向看向焦点，无随意 yaw/pitch；与 `updateViewMatrix` 中世界 Y 作 up 投影一致，避免画面滚转。
static void setDefaultOrbitAxisAlignedView(QVector3D* orbitDir, QVector3D* cameraScreenRightPrev, QVector3D* lookStableUpWorld)
{
    QVector3D dir(1.f, 1.15f, 1.f);
    const float s2 = dir.lengthSquared();
    if (s2 > 1e-20f) {
        dir /= qSqrt(s2);
    } else {
        dir = QVector3D(0.f, 0.f, 1.f);
    }
    *orbitDir = dir;
    const QVector3D worldY(0.f, 1.f, 0.f);
    const QVector3D fwd = -dir;
    QVector3D right = QVector3D::crossProduct(fwd, worldY);
    float r2 = right.lengthSquared();
    if (r2 < 1e-14f) {
        right = QVector3D::crossProduct(fwd, QVector3D(0.f, 0.f, 1.f));
        r2 = right.lengthSquared();
    }
    if (r2 > 1e-20f) {
        right /= qSqrt(r2);
    } else {
        right = QVector3D(1.f, 0.f, 0.f);
    }
    if (cameraScreenRightPrev && QVector3D::dotProduct(right, *cameraScreenRightPrev) < 0.f) {
        right = -right;
    }
    if (cameraScreenRightPrev) {
        *cameraScreenRightPrev = right;
    }
    if (lookStableUpWorld) {
        QVector3D up = worldY - fwd * QVector3D::dotProduct(worldY, fwd);
        const float u2 = up.lengthSquared();
        if (u2 > 1e-20f) {
            *lookStableUpWorld = up / qSqrt(u2);
        } else {
            *lookStableUpWorld = QVector3D(0.f, 0.f, 1.f);
        }
    }
}

} // namespace

MeshViewport::MeshViewport(QWidget* parent)
    : QOpenGLWidget(parent)
{
    setDefaultOrbitAxisAlignedView(&orbitDir_, &cameraScreenRightPrev_, &lookStableUpWorld_);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setContextMenuPolicy(Qt::NoContextMenu);
    statsTimer_.start();
}

void MeshViewport::ImportedMeshGl::destroy()
{
    triVao_.destroy();
    edgeVao_.destroy();
    pointsVao_.destroy();
    pointsVbo_.destroy();
    triSoupVbo_.destroy();
    edgeSoupVbo_.destroy();
    triDrawVerts_ = 0;
    edgeDrawVerts_ = 0;
    pointCount_ = 0;
    id = -1;
}

MeshViewport::ImportedMeshGl* MeshViewport::findImport(int meshId)
{
    for (auto& up : imports_) {
        if (up && up->id == meshId) {
            return up.get();
        }
    }
    return nullptr;
}

void MeshViewport::destroyAllImportedGl()
{
    for (auto& up : imports_) {
        if (up) {
            up->destroy();
        }
    }
    imports_.clear();
    cgalMeshes_.clear();
    importPickMeshes_.clear();
    paramUvMeta_.clear();
    paramUv01ByMeshId_.clear();
}

MeshViewport::~MeshViewport()
{
    makeCurrent();
    destroyAllImportedGl();
    pickHiliteVao_.destroy();
    pickHiliteVbo_.destroy();
    meshVao_.destroy();
    gridVao_.destroy();
    axesVao_.destroy();
    meshVbo_.destroy();
    gridVbo_.destroy();
    axesVbo_.destroy();
    programSolid_.removeAllShaders();
    programPoints_.removeAllShaders();
    doneCurrent();
}

void MeshViewport::setWireframe(bool on)
{
    wireframe_ = on;
    update();
}

void MeshViewport::resetCamera()
{
    setDefaultOrbitAxisAlignedView(&orbitDir_, &cameraScreenRightPrev_, &lookStableUpWorld_);
    stableRefAxisIdx_ = 0;
    distance_ = 12.f;
    focus_ = QVector3D(0.f, 0.f, 0.f);
    update();
}

int MeshViewport::appendBarycentricParameterization(int sourceMeshId,
                                                    const BarycentricParameterizationRequest& req,
                                                    QString* errorMessage)
{
    const auto it = cgalMeshes_.find(sourceMeshId);
    if (it == cgalMeshes_.end() || !it->second) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("找不到源模型的 CGAL Surface_mesh（请重新导入该文件）。");
        }
        return -1;
    }

    ObjMeshCpu obj;
    auto plane = std::make_unique<CgalEpickSurfaceMesh>();
    BarycentricParameterizationRequest r = req;
    r.meshId = sourceMeshId;

    std::vector<std::pair<double, double>> uv01;
    if (!barycentricParameterizeToObjMeshCpu(*it->second, r, obj, *plane, errorMessage, &uv01)) {
        return -1;
    }

    const int newId = uploadObjMeshCpu(obj, errorMessage, false);
    if (newId < 0) {
        return -1;
    }
    refitCameraToUnionOfAllImportedCpuMeshes();
    cgalMeshes_[newId] = std::move(plane);
    paramUvMeta_[newId] = req;
    paramUv01ByMeshId_[newId] = std::move(uv01);
    update();
    return newId;
}

bool MeshViewport::appendBezierTensorRepresentation(const BezierRepresentationRequest& req,
                                                    int* outFitMeshId,
                                                    int* outCtrlMeshId,
                                                    QString* errorMessage)
{
    if (!outFitMeshId || !outCtrlMeshId) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("内部错误：输出参数为空");
        }
        return false;
    }
    *outFitMeshId = -1;
    *outCtrlMeshId = -1;
    if (errorMessage) {
        errorMessage->clear();
    }

    const auto itSrc = cgalMeshes_.find(req.sourceMeshId);
    if (itSrc == cgalMeshes_.end() || !itSrc->second) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("找不到源模型的 CGAL 网格。");
        }
        return false;
    }
    const auto itUv = paramUv01ByMeshId_.find(req.paramUvMeshId);
    if (itUv == paramUv01ByMeshId_.end()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("找不到所选 UV 结果对应的参数缓存，请对该模型重新执行参数化。");
        }
        return false;
    }

    ObjMeshCpu fitObj;
    ObjMeshCpu ctrlObj;
    constexpr double kBezierLsLambda = 1e-5;
    if (!bezierTensorPatchLeastSquaresFit(*itSrc->second, itUv->second, req.uDegree, req.vDegree, kBezierLsLambda, fitObj,
                                          ctrlObj, errorMessage)) {
        return false;
    }

    const int idFit = uploadObjMeshCpu(fitObj, errorMessage, false);
    if (idFit < 0) {
        return false;
    }
    const int idCtrl = uploadObjMeshCpu(ctrlObj, errorMessage, false);
    if (idCtrl < 0) {
        removeImportedMesh(idFit);
        return false;
    }
    refitCameraToUnionOfAllImportedCpuMeshes();
    update();
    *outFitMeshId = idFit;
    *outCtrlMeshId = idCtrl;
    return true;
}

bool MeshViewport::barycentricRequestForParamUvMesh(int paramMeshId, BarycentricParameterizationRequest* out) const
{
    if (!out) {
        return false;
    }
    const auto it = paramUvMeta_.find(paramMeshId);
    if (it == paramUvMeta_.end()) {
        return false;
    }
    *out = it->second;
    return true;
}

int MeshViewport::loadObjFile(const QString& path, QString* errorMessage)
{
    auto sm = std::make_unique<CgalEpickSurfaceMesh>();
    if (!readPolygonMeshFile(path, *sm, errorMessage)) {
        return -1;
    }
    ObjMeshCpu mesh;
    if (!cgalSurfaceMeshToObjMeshCpu(*sm, mesh, errorMessage)) {
        return -1;
    }
    const int id = uploadObjMeshCpu(mesh, errorMessage);
    if (id < 0) {
        return -1;
    }
    cgalMeshes_[id] = std::move(sm);
    return id;
}

int MeshViewport::uploadObjMeshCpu(const ObjMeshCpu& mesh, QString* errorMessage, bool refitCamera)
{
    if (mesh.triIndices.empty() || mesh.interleaved.size() < 18) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("网格数据无效（无三角形或顶点过少）");
        }
        return -1;
    }

    const size_t vertCount = mesh.interleaved.size() / 6;
    if (vertCount == 0 || mesh.interleaved.size() != vertCount * 6) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("顶点交错缓冲尺寸无效");
        }
        return -1;
    }

    const QVector3D kImpFaceColor(1.f, 0.9f, 0.12f);
    const QVector3D kImpEdgeColor(0.95f, 0.18f, 0.18f);
    const QVector3D kImpPointColor(0.15f, 0.88f, 0.38f);

    std::vector<float> pointBuf = mesh.interleaved;
    for (size_t vi = 0; vi < vertCount; ++vi) {
        pointBuf[vi * 6 + 3] = kImpPointColor.x();
        pointBuf[vi * 6 + 4] = kImpPointColor.y();
        pointBuf[vi * 6 + 5] = kImpPointColor.z();
    }

    std::vector<float> triSoup;
    triSoup.reserve(mesh.triIndices.size() * 6);
    for (unsigned int vi : mesh.triIndices) {
        appendPositionWithColor(mesh.interleaved, static_cast<size_t>(vi), kImpFaceColor, triSoup);
    }
    if (triSoup.size() != mesh.triIndices.size() * 6) {
        if (errorMessage) {
            *errorMessage = QStringLiteral(
                "三角索引与顶点不一致：部分面顶点索引超出范围，或 CPU 顶点表与索引表不匹配。"
                " 请检查 OBJ 是否含非法 f 行、行续接是否完整，以及导出器是否写入一致的几何。");
        }
        return -1;
    }

    std::vector<float> edgeSoup;
    if (!mesh.edgeIndices.empty()) {
        edgeSoup.reserve(mesh.edgeIndices.size() * 6);
        for (unsigned int vi : mesh.edgeIndices) {
            appendPositionWithColor(mesh.interleaved, static_cast<size_t>(vi), kImpEdgeColor, edgeSoup);
        }
        if (edgeSoup.size() != mesh.edgeIndices.size() * 6) {
            if (errorMessage) {
                *errorMessage = QStringLiteral("边线索引与顶点不一致");
            }
            return -1;
        }
    }

    auto uploadBytesOk = [&](size_t numBytes) -> bool {
        if (numBytes > static_cast<size_t>(std::numeric_limits<int>::max())) {
            if (errorMessage) {
                *errorMessage = QStringLiteral("模型数据超过单次 OpenGL 缓冲上传上限 (2GB)。");
            }
            return false;
        }
        return true;
    };
    if (!uploadBytesOk(pointBuf.size() * sizeof(float)) || !uploadBytesOk(triSoup.size() * sizeof(float))
        || (!edgeSoup.empty() && !uploadBytesOk(edgeSoup.size() * sizeof(float)))) {
        return -1;
    }

    makeCurrent();
    if (!isValid()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("OpenGL 上下文无效");
        }
        doneCurrent();
        return -1;
    }
    if (!glReady_ || !programSolid_.isLinked() || !programPoints_.isLinked()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("OpenGL 尚未初始化完成");
        }
        doneCurrent();
        return -1;
    }

    const int newId = nextImportId_++;
    auto im = std::make_unique<ImportedMeshGl>();
    im->id = newId;
    im->showSolid = true;
    im->showEdges = true;
    im->showPoints = false;

    im->pointsVbo_.create();
    im->pointsVbo_.bind();
    im->pointsVbo_.allocate(pointBuf.data(), static_cast<int>(pointBuf.size() * sizeof(float)));

    im->triSoupVbo_.create();
    im->triSoupVbo_.bind();
    im->triSoupVbo_.allocate(triSoup.data(), static_cast<int>(triSoup.size() * sizeof(float)));

    im->triVao_.create();
    im->triVao_.bind();
    im->triSoupVbo_.bind();
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    im->triVao_.release();
    im->triSoupVbo_.release();

    im->edgeSoupVbo_.create();
    im->edgeSoupVbo_.bind();
    if (!edgeSoup.empty()) {
        im->edgeSoupVbo_.allocate(edgeSoup.data(), static_cast<int>(edgeSoup.size() * sizeof(float)));
    } else {
        static const float kDummyLine[12] = {0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1};
        im->edgeSoupVbo_.allocate(kDummyLine, static_cast<int>(sizeof(kDummyLine)));
    }

    im->edgeVao_.create();
    im->edgeVao_.bind();
    im->edgeSoupVbo_.bind();
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    im->edgeVao_.release();
    im->edgeSoupVbo_.release();

    im->pointsVao_.create();
    im->pointsVao_.bind();
    im->pointsVbo_.bind();
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    im->pointsVao_.release();

    im->pointsVbo_.release();

    im->triDrawVerts_ = static_cast<GLsizei>(triSoup.size() / 6);
    im->edgeDrawVerts_ = static_cast<GLsizei>(mesh.edgeIndices.empty() ? 0 : edgeSoup.size() / 6);
    im->pointCount_ = static_cast<GLsizei>(vertCount);

    imports_.push_back(std::move(im));

    importPickMeshes_[newId] = mesh;

    if (refitCamera) {
        fitCameraToAabb(mesh.minCorner, mesh.maxCorner);
    }

    doneCurrent();
    update();
    return newId;
}

void MeshViewport::setShowDemoMesh(bool on)
{
    showDemoMesh_ = on;
    update();
}

void MeshViewport::removeImportedMesh(int meshId)
{
    for (auto it = imports_.begin(); it != imports_.end(); ++it) {
        auto& up = *it;
        if (!up || up->id != meshId) {
            continue;
        }
        makeCurrent();
        up->destroy();
        imports_.erase(it);
        cgalMeshes_.erase(meshId);
        importPickMeshes_.erase(meshId);
        paramUvMeta_.erase(meshId);
        paramUv01ByMeshId_.erase(meshId);
        doneCurrent();
        update();
        return;
    }
}

void MeshViewport::setImportedMeshSolidVisible(int meshId, bool on)
{
    if (ImportedMeshGl* m = findImport(meshId)) {
        m->showSolid = on;
        update();
    }
}

void MeshViewport::setImportedMeshEdgesVisible(int meshId, bool on)
{
    if (ImportedMeshGl* m = findImport(meshId)) {
        m->showEdges = on;
        update();
    }
}

void MeshViewport::setImportedMeshPointsVisible(int meshId, bool on)
{
    if (ImportedMeshGl* m = findImport(meshId)) {
        m->showPoints = on;
        update();
    }
}

bool MeshViewport::importedMeshOrderedBorderVertexIndices(int meshId, std::vector<int>* outOrderedIdx) const
{
    if (!outOrderedIdx) {
        return false;
    }
    outOrderedIdx->clear();
    const auto it = cgalMeshes_.find(meshId);
    if (it == cgalMeshes_.end() || !it->second) {
        return false;
    }
    return cgalMeshCollectOrderedBorderVertexIndices(*it->second, outOrderedIdx);
}

bool MeshViewport::importedMeshHasBoundary(int meshId) const
{
    const auto it = cgalMeshes_.find(meshId);
    if (it == cgalMeshes_.end() || !it->second) {
        return false;
    }
    const CgalEpickSurfaceMesh& sm = *it->second;
    for (auto h : sm.halfedges()) {
        if (sm.is_border(h)) {
            return true;
        }
    }
    return false;
}

int MeshViewport::importedMeshVertexCount(int meshId) const
{
    const auto it = cgalMeshes_.find(meshId);
    if (it == cgalMeshes_.end() || !it->second) {
        return 0;
    }
    const CgalEpickSurfaceMesh& sm = *it->second;
    std::size_t maxIdx = 0;
    for (auto vi : sm.vertices()) {
        maxIdx = (std::max)(maxIdx, static_cast<std::size_t>(vi.idx()));
    }
    /// 与 `cgalSurfaceMeshToObjMeshCpu` 使用 `Vertex_index::idx()` 一致，供参数化对话框校验上界。
    return static_cast<int>(maxIdx + 1);
}

bool MeshViewport::importedMeshBoundaryVertexIndices(int meshId, std::vector<int>* outSortedUnique) const
{
    if (!outSortedUnique) {
        return false;
    }
    outSortedUnique->clear();
    const auto it = cgalMeshes_.find(meshId);
    if (it == cgalMeshes_.end() || !it->second) {
        return false;
    }
    cgalMeshCollectBoundaryVertexIndicesSorted(*it->second, outSortedUnique);
    return true;
}

void MeshViewport::fitCameraToAabb(const QVector3D& mn, const QVector3D& mx)
{
    const QVector3D center = (mn + mx) * 0.5f;
    const QVector3D ext = mx - mn;
    float radius = ext.length() * 0.5f;
    if (!std::isfinite(radius) || radius < 1e-4f) {
        radius = 1.f;
    }
    focus_ = center;
    distance_ = qBound(0.5f, radius * 2.8f, 500.f);
    setDefaultOrbitAxisAlignedView(&orbitDir_, &cameraScreenRightPrev_, &lookStableUpWorld_);
    stableRefAxisIdx_ = 0;
}

QVector3D MeshViewport::cameraEye() const
{
    return focus_ + orbitDir_ * distance_;
}

void MeshViewport::pickStableWorldRefAxis(const QVector3D& forwardUnit, QVector3D* outRef)
{
    if (!outRef) {
        return;
    }
    static const QVector3D refs[3] = {
        QVector3D(0.f, 0.f, 1.f),
        QVector3D(0.f, 1.f, 0.f),
        QVector3D(1.f, 0.f, 0.f),
    };
    int cur = qBound(0, stableRefAxisIdx_, 2);
    int best = 0;
    float bestAd = 1e10f;
    for (int k = 0; k < 3; ++k) {
        const float ad = qAbs(QVector3D::dotProduct(forwardUnit, refs[k]));
        if (ad < bestAd) {
            bestAd = ad;
            best = k;
        }
    }
    const float curAd = qAbs(QVector3D::dotProduct(forwardUnit, refs[cur]));
    // 仅当另一轴明显更不平行于视线时才切换，避免两轴得分接近时来回换轴导致 right / lookAt up 跳变。
    constexpr float kAxisSwitchMargin = 0.04f;
    if (best != cur && bestAd < curAd - kAxisSwitchMargin) {
        cur = best;
    }
    stableRefAxisIdx_ = cur;
    *outRef = refs[cur];
}

void MeshViewport::computeScreenBasisFromEye(const QVector3D& eye, QVector3D* outRight, QVector3D* outUp)
{
    if (!outRight || !outUp) {
        return;
    }
    QVector3D forward = focus_ - eye;
    const float f2 = forward.lengthSquared();
    if (f2 < 1e-20f) {
        *outRight = cameraScreenRightPrev_;
        *outUp = QVector3D(0.f, 1.f, 0.f);
        return;
    }
    forward /= qSqrt(f2);

    QVector3D ref;
    pickStableWorldRefAxis(forward, &ref);
    QVector3D right = QVector3D::crossProduct(forward, ref);
    float r2 = right.lengthSquared();
    if (r2 < 1e-14f) {
        ref = QVector3D(0.f, 0.f, 1.f);
        right = QVector3D::crossProduct(forward, ref);
        r2 = right.lengthSquared();
    }
    if (r2 < 1e-14f) {
        *outRight = cameraScreenRightPrev_;
        *outUp = QVector3D(0.f, 1.f, 0.f);
        return;
    }
    right /= qSqrt(r2);
    if (QVector3D::dotProduct(right, cameraScreenRightPrev_) < 0.f) {
        right = -right;
    }
    cameraScreenRightPrev_ = right;

    QVector3D up = QVector3D::crossProduct(right, forward);
    const float u2 = up.lengthSquared();
    if (u2 > 1e-20f) {
        up /= qSqrt(u2);
    } else {
        up = QVector3D(0.f, 1.f, 0.f);
    }
    *outRight = right;
    *outUp = up;
}

void MeshViewport::updateViewMatrix()
{
    const QVector3D eye = cameraEye();
    QVector3D forward = focus_ - eye;
    const float fl2 = forward.lengthSquared();
    if (fl2 > 1e-20f) {
        forward /= qSqrt(fl2);
    } else {
        forward = QVector3D(0.f, 0.f, 1.f);
    }
    // 世界 Y 在像平面上的投影作为 up：屏幕竖直与「上」一致，坐标轴呈正交正视感，无绕视线滚转累积。
    const QVector3D worldY(0.f, 1.f, 0.f);
    QVector3D stableUp = worldY - forward * QVector3D::dotProduct(worldY, forward);
    if (stableUp.lengthSquared() < 1e-12f) {
        const QVector3D worldZ(0.f, 0.f, 1.f);
        stableUp = worldZ - forward * QVector3D::dotProduct(worldZ, forward);
        if (stableUp.lengthSquared() < 1e-12f) {
            const QVector3D worldX(1.f, 0.f, 0.f);
            stableUp = worldX - forward * QVector3D::dotProduct(worldX, forward);
        }
    }
    stableUp.normalize();
    lookStableUpWorld_ = stableUp;
    view_.setToIdentity();
    view_.lookAt(eye, focus_, stableUp);
}

void MeshViewport::updateProjection(int w, int h)
{
    proj_.setToIdentity();
    if (h <= 0) {
        return;
    }
    const float aspect = static_cast<float>(w) / static_cast<float>(h);
    proj_.perspective(45.f, aspect, 0.05f, 500.f);
}

void MeshViewport::initializeGL()
{
    initializeOpenGLFunctions();
    for (int i = 0; i < 32 && glGetError() != GL_NO_ERROR; ++i) {
    }
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glDisable(GL_CULL_FACE);
    glClearColor(0.12f, 0.13f, 0.15f, 1.f);

    programSolid_.addCacheableShaderFromSourceCode(QOpenGLShader::Vertex, kVsSolidSrc);
    programSolid_.addCacheableShaderFromSourceCode(QOpenGLShader::Fragment, kFsSrc);
    if (!programSolid_.link()) {
        qWarning("Solid shader link failed: %s\n", qPrintable(programSolid_.log()));
        return;
    }
    programSolid_.bind();
    programSolid_.setUniformValue("u_alpha", 1.0f);
    programSolid_.release();
    programPoints_.addCacheableShaderFromSourceCode(QOpenGLShader::Vertex, kVsPointsSrc);
    programPoints_.addCacheableShaderFromSourceCode(QOpenGLShader::Fragment, kFsSrc);
    if (!programPoints_.link()) {
        qWarning("Point shader link failed: %s\n", qPrintable(programPoints_.log()));
        return;
    }
    programPoints_.bind();
    programPoints_.setUniformValue("u_alpha", 1.0f);
    programPoints_.release();

    const QVector3D meshColor(0.45f, 0.78f, 1.f);
    const float s = 2.5f;
    const float octPos[6][3] = {
        {s, 0, 0}, {-s, 0, 0}, {0, s, 0}, {0, -s, 0}, {0, 0, s}, {0, 0, -s},
    };
    std::vector<float> baseInterleaved;
    baseInterleaved.reserve(6 * 6);
    for (int i = 0; i < 6; ++i) {
        baseInterleaved.push_back(octPos[i][0]);
        baseInterleaved.push_back(octPos[i][1]);
        baseInterleaved.push_back(octPos[i][2]);
        baseInterleaved.push_back(meshColor.x());
        baseInterleaved.push_back(meshColor.y());
        baseInterleaved.push_back(meshColor.z());
    }
    const unsigned short octIdx[] = {
        0, 2, 4, 0, 4, 3, 0, 3, 5, 0, 5, 2,
        1, 4, 2, 1, 2, 5, 1, 5, 3, 1, 3, 4,
    };
    std::vector<float> demoSoup;
    demoSoup.reserve(sizeof(octIdx) / sizeof(octIdx[0]) * 6);
    for (unsigned short idx : octIdx) {
        appendInterleavedVertex(baseInterleaved, static_cast<unsigned>(idx), demoSoup);
    }
    meshTriDrawVerts_ = static_cast<GLsizei>(demoSoup.size() / 6);

    meshVao_.create();
    meshVao_.bind();
    meshVbo_.create();
    meshVbo_.bind();
    meshVbo_.allocate(demoSoup.data(), static_cast<int>(demoSoup.size() * sizeof(float)));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    meshVao_.release();
    meshVbo_.release();

    std::vector<float> gridData;
    const QVector3D gridColor(0.35f, 0.38f, 0.42f);
    const float g = 12.f;
    for (int i = -12; i <= 12; ++i) {
        const float fi = static_cast<float>(i);
        appendLine(gridData, QVector3D(-g, 0.f, fi), QVector3D(g, 0.f, fi), gridColor, gridColor);
        appendLine(gridData, QVector3D(fi, 0.f, -g), QVector3D(fi, 0.f, g), gridColor, gridColor);
    }
    gridVertexCount_ = static_cast<GLsizei>(gridData.size() / 6);

    gridVao_.create();
    gridVao_.bind();
    gridVbo_.create();
    gridVbo_.bind();
    gridVbo_.allocate(gridData.data(), static_cast<int>(gridData.size() * sizeof(float)));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    gridVao_.release();
    gridVbo_.release();

    std::vector<float> axesData;
    const float L = 4.f;
    appendLine(axesData, QVector3D(0, 0, 0), QVector3D(L, 0, 0), QVector3D(0.95f, 0.25f, 0.25f),
               QVector3D(0.95f, 0.25f, 0.25f));
    appendLine(axesData, QVector3D(0, 0, 0), QVector3D(0, L, 0), QVector3D(0.35f, 0.85f, 0.35f),
               QVector3D(0.35f, 0.85f, 0.35f));
    appendLine(axesData, QVector3D(0, 0, 0), QVector3D(0, 0, L), QVector3D(0.35f, 0.55f, 1.f),
               QVector3D(0.35f, 0.55f, 1.f));
    axesVertexCount_ = static_cast<GLsizei>(axesData.size() / 6);

    axesVao_.create();
    axesVao_.bind();
    axesVbo_.create();
    axesVbo_.bind();
    axesVbo_.allocate(axesData.data(), static_cast<int>(axesData.size() * sizeof(float)));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    axesVao_.release();
    axesVbo_.release();

    pickHiliteVao_.create();
    pickHiliteVbo_.create();
    pickHiliteVao_.bind();
    pickHiliteVbo_.bind();
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(6 * sizeof(float)),
                          reinterpret_cast<const void*>(3 * sizeof(float)));
    pickHiliteVao_.release();
    pickHiliteVbo_.release();

    glReady_ = true;
}

void MeshViewport::resizeGL(int w, int h)
{
    glViewport(0, 0, w, h);
    updateProjection(w, h);
    if (showPrimitiveIdUnderMouse_) {
        refreshPickAt(pickQueryPos_);
    }
}

void MeshViewport::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    for (int i = 0; i < 32 && glGetError() != GL_NO_ERROR; ++i) {
    }
    if (!glReady_ || !programSolid_.isLinked() || !programPoints_.isLinked()) {
        return;
    }

    updateViewMatrix();
    const QMatrix4x4 model;
    const QMatrix4x4 mvp = proj_ * view_ * model;

    if (pickHlDirty_) {
        pickHlDirty_ = false;
        if (pickValid_ && pickHiliteVbo_.isCreated()) {
            float buf[18];
            const QVector3D hc(1.f, 0.22f, 0.16f);
            for (int i = 0; i < 3; ++i) {
                const QVector3D& p = pickHlWorld_[i];
                buf[i * 6 + 0] = p.x();
                buf[i * 6 + 1] = p.y();
                buf[i * 6 + 2] = p.z();
                buf[i * 6 + 3] = hc.x();
                buf[i * 6 + 4] = hc.y();
                buf[i * 6 + 5] = hc.z();
            }
            pickHiliteVbo_.bind();
            pickHiliteVbo_.allocate(buf, static_cast<int>(sizeof(buf)));
            pickHiliteVbo_.release();
            pickHiliteVertCount_ = 3;
        } else {
            pickHiliteVertCount_ = 0;
        }
    }

    programSolid_.bind();
    programSolid_.setUniformValue("mvp", mvp);
    programSolid_.setUniformValue("u_alpha", 1.0f);

    gridVao_.bind();
    glDrawArrays(GL_LINES, 0, gridVertexCount_);
    gridVao_.release();

    axesVao_.bind();
    glLineWidth(2.f);
    glDrawArrays(GL_LINES, 0, axesVertexCount_);
    axesVao_.release();

    if (showDemoMesh_) {
        meshVao_.bind();
        if (wireframe_) {
            glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        }
        glDrawArrays(GL_TRIANGLES, 0, meshTriDrawVerts_);
        meshVao_.release();
        if (wireframe_) {
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        }
    }

    for (auto& up : imports_) {
        if (!up || up->id < 0) {
            continue;
        }
        ImportedMeshGl& im = *up;
        if (im.showSolid && im.triDrawVerts_ > 0) {
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(0.5f, 0.5f);
            im.triVao_.bind();
            glDrawArrays(GL_TRIANGLES, 0, im.triDrawVerts_);
            im.triVao_.release();
            glDisable(GL_POLYGON_OFFSET_FILL);
        }
        if (im.showEdges && im.edgeDrawVerts_ > 0) {
            im.edgeVao_.bind();
            glLineWidth(1.5f);
            glDrawArrays(GL_LINES, 0, im.edgeDrawVerts_);
            im.edgeVao_.release();
        }
        if (im.showPoints && im.pointCount_ > 0) {
            programSolid_.release();
            programPoints_.bind();
            programPoints_.setUniformValue("mvp", mvp);
            programPoints_.setUniformValue("u_alpha", 1.0f);
            programPoints_.setUniformValue("u_pointSize", 14.0f);
            im.pointsVao_.bind();
            glDrawArrays(GL_POINTS, 0, im.pointCount_);
            im.pointsVao_.release();
            programPoints_.release();
            programSolid_.bind();
            programSolid_.setUniformValue("mvp", mvp);
            programSolid_.setUniformValue("u_alpha", 1.0f);
        }
    }

    if (showPrimitiveIdUnderMouse_ && pickValid_ && pickHiliteVertCount_ > 0 && pickHiliteVao_.isCreated()) {
        programSolid_.setUniformValue("u_alpha", 0.48f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1.0f, -1.0f);
        pickHiliteVao_.bind();
        glDrawArrays(GL_TRIANGLES, 0, pickHiliteVertCount_);
        pickHiliteVao_.release();
        glPolygonOffset(0.f, 0.f);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        programSolid_.setUniformValue("u_alpha", 1.0f);
    }

    programSolid_.release();

    if (showPrimitiveIdUnderMouse_ && pickValid_) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::TextAntialiasing);
        QFont ft = painter.font();
        ft.setPointSize(10);
        ft.setBold(true);
        painter.setFont(ft);

        const int w = width();
        const int h = height();
        const QVector3D centroid = (pickHlWorld_[0] + pickHlWorld_[1] + pickHlWorld_[2]) * (1.f / 3.f);
        const QPoint pf = MeshViewport::projectToWidget(mvp, w, h, centroid);
        if (pf.x() > -9000) {
            painter.setPen(QColor(50, 230, 90));
            painter.drawText(pf + QPoint(6, -4), QStringLiteral("f%1").arg(pickFaceIdx_));
        }
        painter.setPen(QColor(70, 150, 255));
        for (int k = 0; k < 3; ++k) {
            const QPoint pv = MeshViewport::projectToWidget(mvp, w, h, pickHlWorld_[k]);
            if (pv.x() > -9000) {
                painter.drawText(pv + QPoint(6, -6 - k * 2),
                                 QStringLiteral("v%1").arg(static_cast<int>(pickVertIdx_[k])));
            }
        }
    }

    ++statsFrames_;
    const qint64 elapsed = statsTimer_.elapsed();
    if (elapsed >= 500) {
        const double fps = (statsFrames_ * 1000.0) / static_cast<double>(elapsed);
        emit frameStatsUpdated(fps);
        statsFrames_ = 0;
        statsTimer_.restart();
    }
}

void MeshViewport::mousePressEvent(QMouseEvent* e)
{
    lastPos_ = e->pos();
    if (e->button() == Qt::LeftButton) {
        if (e->modifiers() & Qt::ShiftModifier) {
            panning_ = true;
        } else {
            rotating_ = true;
        }
    } else if (e->button() == Qt::MiddleButton) {
        panning_ = true;
    } else if (e->button() == Qt::RightButton) {
        rightPanning_ = true;
    }
}

void MeshViewport::mouseMoveEvent(QMouseEvent* e)
{
    if (showPrimitiveIdUnderMouse_) {
        pickQueryPos_ = e->pos();
    }

    const QPoint prevPos = lastPos_;
    lastPos_ = e->pos();
    const QPoint delta = lastPos_ - prevPos;

    if (rotating_) {
        if (delta.x() != 0 || delta.y() != 0) {
            // 常见轨道相机：水平拖动绕世界竖直轴，垂直拖动绕当前屏幕水平轴（right），按像素角速度连续旋转，无轨迹球。
            constexpr float kRadPerPx = 0.003f;
            constexpr float kRadToDeg = 180.f / 3.14159265f;
            constexpr float kWorldUpParallelEps = 0.995f;
            constexpr float kPitchClampDot = 0.999f;
            const QVector3D worldUp(0.f, 0.f, 1.f);

            const float yawRad = static_cast<float>(delta.x()) * kRadPerPx;
            if (qAbs(QVector3D::dotProduct(orbitDir_, worldUp)) < kWorldUpParallelEps) {
                const QQuaternion qYaw = QQuaternion::fromAxisAndAngle(worldUp, yawRad * kRadToDeg);
                orbitDir_ = qYaw.rotatedVector(orbitDir_);
                const float y2 = orbitDir_.lengthSquared();
                if (y2 > 1e-20f) {
                    orbitDir_ /= qSqrt(y2);
                }
            }

            const QVector3D eye = cameraEye();
            QVector3D right;
            QVector3D upScr;
            computeScreenBasisFromEye(eye, &right, &upScr);
            (void)upScr;
            const float pitchRad = -static_cast<float>(delta.y()) * kRadPerPx;
            const QQuaternion qPitch = QQuaternion::fromAxisAndAngle(right, pitchRad * kRadToDeg);
            QVector3D next = qPitch.rotatedVector(orbitDir_);
            float n2 = next.lengthSquared();
            if (n2 > 1e-20f) {
                next /= qSqrt(n2);
            } else {
                next = orbitDir_;
            }
            if (qAbs(QVector3D::dotProduct(next, worldUp)) < kPitchClampDot) {
                orbitDir_ = next;
            } else {
                const float od2 = orbitDir_.lengthSquared();
                if (od2 > 1e-20f) {
                    orbitDir_ /= qSqrt(od2);
                }
            }
        }
        update();
    } else if (rightPanning_) {
        const QVector3D eye = cameraEye();
        QVector3D right;
        QVector3D up;
        computeScreenBasisFromEye(eye, &right, &up);
        const float panScale = 0.0025f * distance_;
        focus_ += (-right * static_cast<float>(delta.x()) + up * static_cast<float>(delta.y())) * panScale;
        update();
    } else if (panning_) {
        const QVector3D eye = cameraEye();
        QVector3D right;
        QVector3D up;
        computeScreenBasisFromEye(eye, &right, &up);
        const float panScale = 0.0025f * distance_;
        focus_ += (-right * static_cast<float>(delta.x()) + up * static_cast<float>(delta.y())) * panScale;
        update();
    }

    if (showPrimitiveIdUnderMouse_ && !rotating_ && !panning_ && !rightPanning_) {
        if (refreshPickAt(pickQueryPos_)) {
            update();
        }
    }
}

void MeshViewport::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button() == Qt::RightButton) {
        rightPanning_ = false;
    }
    if (e->button() == Qt::LeftButton) {
        rotating_ = false;
        panning_ = false;
    }
    if (e->button() == Qt::MiddleButton) {
        panning_ = false;
    }
    if (showPrimitiveIdUnderMouse_) {
        pickQueryPos_ = e->pos();
        if (refreshPickAt(pickQueryPos_)) {
            update();
        }
    }
}

void MeshViewport::wheelEvent(QWheelEvent* e)
{
    // 每 120° 一档：指数越小单次缩放越强（0.9≈10%/档，0.82≈18%/档）。
    const float steps = static_cast<float>(e->angleDelta().y()) / 120.f;
    distance_ *= std::pow(0.82f, steps);
    distance_ = qBound(0.02f, distance_, 500.f);
    if (showPrimitiveIdUnderMouse_) {
        refreshPickAt(pickQueryPos_);
    }
    update();
}

void MeshViewport::leaveEvent(QEvent* e)
{
    QOpenGLWidget::leaveEvent(e);
    if (showPrimitiveIdUnderMouse_ && pickValid_) {
        clearPick();
        update();
    }
}

void MeshViewport::setShowPrimitiveIdUnderMouse(bool on)
{
    showPrimitiveIdUnderMouse_ = on;
    if (!on) {
        clearPick();
        update();
        return;
    }
    pickQueryPos_ = QPoint(qMax(0, width() / 2), qMax(0, height() / 2));
    refreshPickAt(pickQueryPos_);
    update();
}

void MeshViewport::clearPick()
{
    const bool wasValid = pickValid_;
    pickValid_ = false;
    pickMeshId_ = -1;
    pickFaceIdx_ = -1;
    pickVertIdx_[0] = pickVertIdx_[1] = pickVertIdx_[2] = 0;
    pickHiliteVertCount_ = 0;
    if (wasValid) {
        pickHlDirty_ = true;
    }
}

bool MeshViewport::refreshPickAt(const QPoint& widgetPos)
{
    if (!showPrimitiveIdUnderMouse_) {
        return false;
    }
    if (importPickMeshes_.empty()) {
        if (pickValid_) {
            clearPick();
            return true;
        }
        return false;
    }

    const int iw = width();
    const int ih = height();
    if (iw < 2 || ih < 2) {
        return false;
    }

    updateViewMatrix();
    const QMatrix4x4 mvp = proj_ * view_;

    const QVector3D eye = cameraEye();
    const float ndcX = (2.0f * static_cast<float>(widgetPos.x()) / static_cast<float>(iw)) - 1.0f;
    const float ndcY = 1.0f - (2.0f * static_cast<float>(widgetPos.y()) / static_cast<float>(ih));
    const QMatrix4x4 inv = mvp.inverted();
    QVector4D pNear = inv * QVector4D(ndcX, ndcY, -1.f, 1.f);
    QVector4D pFar = inv * QVector4D(ndcX, ndcY, 1.f, 1.f);
    if (qAbs(pNear.w()) < 1e-8f || qAbs(pFar.w()) < 1e-8f) {
        return false;
    }
    pNear /= pNear.w();
    pFar /= pFar.w();
    const QVector3D rayDir = (pFar.toVector3D() - pNear.toVector3D()).normalized();
    if (rayDir.lengthSquared() < 1e-12f) {
        return false;
    }
    const QVector3D rayOrig = eye;

    const bool prevValid = pickValid_;
    const int prevMesh = pickMeshId_;
    const int prevFace = pickFaceIdx_;
    const unsigned prevV0 = pickVertIdx_[0];
    const unsigned prevV1 = pickVertIdx_[1];
    const unsigned prevV2 = pickVertIdx_[2];

    float bestT = std::numeric_limits<float>::infinity();
    int bestMesh = -1;
    int bestFace = -1;
    unsigned bestVi[3] = {0, 0, 0};
    QVector3D bestP[3];

    for (const auto& kv : importPickMeshes_) {
        const int meshId = kv.first;
        const ObjMeshCpu& m = kv.second;
        if (m.triIndices.size() < 3) {
            continue;
        }
        const std::vector<float>& il = m.interleaved;
        for (size_t ti = 0; ti + 2 < m.triIndices.size(); ti += 3) {
            const unsigned ia = m.triIndices[ti];
            const unsigned ib = m.triIndices[ti + 1];
            const unsigned ic = m.triIndices[ti + 2];
            const QVector3D v0 = vertexPositionFromInterleaved(il, ia);
            const QVector3D v1 = vertexPositionFromInterleaved(il, ib);
            const QVector3D v2 = vertexPositionFromInterleaved(il, ic);
            float t = 0.f;
            if (!rayIntersectTriangle(rayOrig, rayDir, v0, v1, v2, t)) {
                continue;
            }
            if (t > 0.f && t < bestT) {
                bestT = t;
                bestMesh = meshId;
                bestFace = static_cast<int>(ti / 3);
                bestVi[0] = ia;
                bestVi[1] = ib;
                bestVi[2] = ic;
                bestP[0] = v0;
                bestP[1] = v1;
                bestP[2] = v2;
            }
        }
    }

    const bool nowValid = (bestMesh >= 0 && bestT < std::numeric_limits<float>::infinity());
    if (!nowValid) {
        if (prevValid) {
            clearPick();
            return true;
        }
        return false;
    }

    const bool changed = !prevValid || prevMesh != bestMesh || prevFace != bestFace || prevV0 != bestVi[0]
                           || prevV1 != bestVi[1] || prevV2 != bestVi[2];
    if (!changed) {
        return false;
    }

    pickValid_ = true;
    pickMeshId_ = bestMesh;
    pickFaceIdx_ = bestFace;
    pickVertIdx_[0] = bestVi[0];
    pickVertIdx_[1] = bestVi[1];
    pickVertIdx_[2] = bestVi[2];
    pickHlWorld_[0] = bestP[0];
    pickHlWorld_[1] = bestP[1];
    pickHlWorld_[2] = bestP[2];
    pickHlDirty_ = true;
    return true;
}

bool MeshViewport::rayIntersectTriangle(const QVector3D& orig, const QVector3D& dir, const QVector3D& v0,
                                        const QVector3D& v1, const QVector3D& v2, float& outT)
{
    const float eps = 1e-7f;
    const QVector3D e1 = v1 - v0;
    const QVector3D e2 = v2 - v0;
    const QVector3D pvec = QVector3D::crossProduct(dir, e2);
    const float det = QVector3D::dotProduct(e1, pvec);
    if (std::abs(det) < eps) {
        return false;
    }
    const float invDet = 1.f / det;
    const QVector3D tvec = orig - v0;
    const float u = QVector3D::dotProduct(tvec, pvec) * invDet;
    if (u < 0.f || u > 1.f) {
        return false;
    }
    const QVector3D qvec = QVector3D::crossProduct(tvec, e1);
    const float v = QVector3D::dotProduct(dir, qvec) * invDet;
    if (v < 0.f || u + v > 1.f) {
        return false;
    }
    const float t = QVector3D::dotProduct(e2, qvec) * invDet;
    if (t <= eps) {
        return false;
    }
    outT = t;
    return true;
}

QVector3D MeshViewport::vertexPositionFromInterleaved(const std::vector<float>& interleaved, unsigned vertIndex)
{
    const size_t o = static_cast<size_t>(vertIndex) * 6u;
    if (o + 2 >= interleaved.size()) {
        return QVector3D();
    }
    return QVector3D(interleaved[o], interleaved[o + 1], interleaved[o + 2]);
}

QPoint MeshViewport::projectToWidget(const QMatrix4x4& mvp, int w, int h, const QVector3D& world)
{
    if (w < 1 || h < 1) {
        return QPoint(-10000, -10000);
    }
    const QVector4D clip = mvp * QVector4D(world, 1.f);
    if (qAbs(clip.w()) < 1e-8f) {
        return QPoint(-10000, -10000);
    }
    const float invW = 1.f / clip.w();
    const float ndcX = clip.x() * invW;
    const float ndcY = clip.y() * invW;
    const float ndcZ = clip.z() * invW;
    if (ndcZ < -1.f || ndcZ > 1.f) {
        return QPoint(-10000, -10000);
    }
    const int sx = static_cast<int>((ndcX * 0.5f + 0.5f) * static_cast<float>(w));
    const int sy = static_cast<int>((1.f - (ndcY * 0.5f + 0.5f)) * static_cast<float>(h));
    return QPoint(sx, sy);
}
