#pragma once

#include <QElapsedTimer>
#include <QEvent>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QString>
#include <QVector3D>
#include <QtGlobal>
#include <memory>
#include <unordered_map>
#include <vector>

#include "CgalMeshToObjMesh.h" // ObjMeshCpu, CgalEpickSurfaceMesh

#include "BarycentricParameterizationRequest.h"
#include "BezierRepresentationRequest.h"

class MeshViewport final : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT

public:
    explicit MeshViewport(QWidget* parent = nullptr);
    ~MeshViewport() override;

    /// 成功返回新网格 id（>=1），失败返回 -1。
    int loadObjFile(const QString& path, QString* errorMessage = nullptr);
    /// 成功返回新网格 id（>=1），失败返回 -1。不会移除已有导入模型。
    /// `refitCamera` 为 true 时仅按本网格 AABB 重置相机；为 false 时不改相机（由调用方自行决定，例如按场景并集拟合）。
    int uploadObjMeshCpu(const ObjMeshCpu& mesh, QString* errorMessage = nullptr, bool refitCamera = true);
    void removeImportedMesh(int meshId);
    void setImportedMeshSolidVisible(int meshId, bool on);
    void setImportedMeshEdgesVisible(int meshId, bool on);
    void setImportedMeshPointsVisible(int meshId, bool on);

    /// 将相机拟合到当前所有已导入 `ObjMeshCpu` 的 AABB 并集。
    void refitCameraToUnionOfAllImportedCpuMeshes()
    {
        bool have = false;
        QVector3D mn;
        QVector3D mx;
        for (const auto& kv : importPickMeshes_) {
            const ObjMeshCpu& m = kv.second;
            if (!m.valid || m.triIndices.empty()) {
                continue;
            }
            if (!have) {
                mn = m.minCorner;
                mx = m.maxCorner;
                have = true;
            } else {
                mn.setX(qMin(mn.x(), m.minCorner.x()));
                mn.setY(qMin(mn.y(), m.minCorner.y()));
                mn.setZ(qMin(mn.z(), m.minCorner.z()));
                mx.setX(qMax(mx.x(), m.maxCorner.x()));
                mx.setY(qMax(mx.y(), m.maxCorner.y()));
                mx.setZ(qMax(mx.z(), m.maxCorner.z()));
            }
        }
        if (have) {
            fitCameraToAabb(mn, mx);
        }
    }

    /// 是否存在与 meshId 关联的 CGAL Surface_mesh，且该网格带边界（存在 border 半边）。
    bool importedMeshHasBoundary(int meshId) const;
    /// 与 meshId 关联的 Surface_mesh 顶点数；无则 0。
    int importedMeshVertexCount(int meshId) const;

    /// 边界顶点 `Vertex_index::idx()` 升序去重；无 CGAL 网格则 `out` 清空并返回 false。
    bool importedMeshBoundaryVertexIndices(int meshId, std::vector<int>* outSortedUnique) const;

    /// 沿一条主边界环（与参数化所用 `next` 遍历一致）的顶点 idx 有序序列；失败则 `out` 清空并返回 false。
    bool importedMeshOrderedBorderVertexIndices(int meshId, std::vector<int>* outOrderedIdx) const;

    /// 对 `sourceMeshId` 关联的 CGAL 网格做 Barycentric 参数化，上传 UV 平面三角网格；成功返回新 mesh id。
    int appendBarycentricParameterization(int sourceMeshId,
                                          const BarycentricParameterizationRequest& req,
                                          QString* errorMessage = nullptr);

    /// 基于已缓存的 UV（`paramUvMeshId`）对 `req.sourceMeshId` 做张量积 Bezier 片最小二乘拟合；成功返回 true 并写入两个新网格 id。
    bool appendBezierTensorRepresentation(const BezierRepresentationRequest& req,
                                          int* outFitMeshId,
                                          int* outCtrlMeshId,
                                          QString* errorMessage = nullptr);

    /// 读取某次 UV 结果网格对应的 Barycentric 请求快照（角点、尺度等）；无记录则返回 false。
    bool barycentricRequestForParamUvMesh(int paramMeshId, BarycentricParameterizationRequest* out) const;

public slots:
    void setWireframe(bool on);
    void resetCamera();
    void setShowDemoMesh(bool on);
    /// 开启后在导入网格面上移动鼠标，显示当前三角形面索引与三个顶点索引（参考 Mapple 类功能）。
    void setShowPrimitiveIdUnderMouse(bool on);
    /// 在实体三角面上叠加世界空间等宽条纹（网格线/边线不受影响）。
    void setZebraStripe(bool on);

signals:
    void frameStatsUpdated(double fps);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void leaveEvent(QEvent* e) override;

private:
    struct ImportedMeshGl {
        int id = -1;
        bool showSolid = true;
        bool showEdges = true;
        bool showPoints = false;
        QOpenGLVertexArrayObject triVao_;
        QOpenGLVertexArrayObject edgeVao_;
        QOpenGLVertexArrayObject pointsVao_;
        QOpenGLBuffer pointsVbo_;
        QOpenGLBuffer triSoupVbo_;
        QOpenGLBuffer edgeSoupVbo_;
        GLsizei triDrawVerts_ = 0;
        GLsizei edgeDrawVerts_ = 0;
        GLsizei pointCount_ = 0;
        void destroy();
    };

    std::vector<std::unique_ptr<ImportedMeshGl>> imports_;

    void updateProjection(int w, int h);
    void updateViewMatrix();
    QVector3D cameraEye() const;
    /// 在与视线正交的世界轴中选参考方向；带滞回避免 `min|dot|` 平局时在 Y/Z/X 间来回切换导致画面跳变。
    void pickStableWorldRefAxis(const QVector3D& forwardUnit, QVector3D* outRef);
    void computeScreenBasisFromEye(const QVector3D& eye, QVector3D* outRight, QVector3D* outUp);
    /// 与 backup 一致：由 yaw_/pitch_ 写回 `orbitDir_`，并刷新 `cameraScreenRightPrev_`（供平移用）。
    void applyYawPitchToOrbitAndRefreshScreenRight();
    void destroyAllImportedGl();
    void fitCameraToAabb(const QVector3D& mn, const QVector3D& mx);

    ImportedMeshGl* findImport(int meshId);

    /// @return 拾取状态是否相对上次发生变化（用于决定是否 request repaint）
    bool refreshPickAt(const QPoint& widgetPos);
    void clearPick();
    static bool rayIntersectTriangle(const QVector3D& orig, const QVector3D& dir, const QVector3D& v0,
                                     const QVector3D& v1, const QVector3D& v2, float& outT);
    static QVector3D vertexPositionFromInterleaved(const std::vector<float>& interleaved, unsigned vertIndex);
    static QPoint projectToWidget(const QMatrix4x4& mvp, int w, int h, const QVector3D& world);

    QOpenGLShaderProgram programSolid_;
    QOpenGLShaderProgram programPoints_;
    QOpenGLVertexArrayObject meshVao_;
    QOpenGLVertexArrayObject gridVao_;
    QOpenGLVertexArrayObject axesVao_;
    QOpenGLBuffer meshVbo_;
    QOpenGLBuffer gridVbo_;
    QOpenGLBuffer axesVbo_;

    GLsizei meshTriDrawVerts_ = 0;
    GLsizei gridVertexCount_ = 0;
    GLsizei axesVertexCount_ = 0;

    int nextImportId_ = 1;

    std::unordered_map<int, std::unique_ptr<CgalEpickSurfaceMesh>> cgalMeshes_;
    /// 与导入 mesh id 对应的 CPU 几何，用于鼠标射线拾取（与 triIndices 一致）。
    std::unordered_map<int, ObjMeshCpu> importPickMeshes_;
    /// UV 结果 mesh id → 生成该结果时使用的 Barycentric 请求（含角点配置）。
    std::unordered_map<int, BarycentricParameterizationRequest> paramUvMeta_;
    /// UV 结果 mesh id → CGAL 参数域 [0,1]^2 下每顶点 (u,v)，下标为 `Vertex_index::idx()`。
    std::unordered_map<int, std::vector<std::pair<double, double>>> paramUv01ByMeshId_;

    bool wireframe_ = false;
    bool zebraStripe_ = false;
    bool glReady_ = false;
    bool showDemoMesh_ = false;
    bool showPrimitiveIdUnderMouse_ = false;

    bool pickValid_ = false;
    int pickMeshId_ = -1;
    int pickFaceIdx_ = -1;
    unsigned pickVertIdx_[3] = {0, 0, 0};
    QPoint pickQueryPos_;

    QOpenGLBuffer pickHiliteVbo_;
    QOpenGLVertexArrayObject pickHiliteVao_;
    GLsizei pickHiliteVertCount_ = 0;
    bool pickHlDirty_ = false;
    QVector3D pickHlWorld_[3];

    /// 从 `focus_` 指向 `cameraEye()` 的单位方向；由 yaw_/pitch_ 同步（与 backup 球坐标一致）。
    QVector3D orbitDir_{0.f, 0.f, 1.f};
    float yaw_ = 0.35f;
    float pitch_ = 0.25f;
    float distance_ = 12.f;
    QVector3D focus_{0.f, 0.f, 0.f};
    QVector3D cameraScreenRightPrev_{1.f, 0.f, 0.f};
    /// `pickStableWorldRefAxis` 当前选用的世界轴索引：0=Z, 1=Y, 2=X（候选顺序 Z,Y,X）。
    int stableRefAxisIdx_ = 0;
    /// `lookAt` 的 up 与 `updateViewMatrix` 同步：由世界 Y（及退化时 Z/X）投影得到，使默认视角下坐标轴与屏幕边正交、无滚转。
    QVector3D lookStableUpWorld_{0.f, 1.f, 0.f};

    QMatrix4x4 proj_;
    QMatrix4x4 view_;

    QPoint lastPos_;
    bool rotating_ = false;
    bool panning_ = false;
    bool rightPanning_ = false;

    QElapsedTimer statsTimer_;
    int statsFrames_ = 0;
};
