#pragma once

#include "ObjLoader.h"

#include <QString>

/// 双片张量积 Bezier 演示的阶数与每边控制点数（双 5 次 → 6×6 控制网）。
constexpr int kDemoTwoPatchBezierDegree = 5;
constexpr int kDemoTwoPatchBezierCpPerEdge = kDemoTwoPatchBezierDegree + 1;

/// 构造 demo_g0_two_patch：两片双 5 次张量积 Bezier，参数域 [0,1]² 与 [1,2]×[0,1]（第二片局部 u'∈[0,1]），
/// 在拼接线 u=1 处 **u 向最后一排与第一排控制顶点完全相同**（G0）；曲面光滑且非平面。
bool demoG0TwoPatchBuildTwoBezierPatches(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch12, QString* errorMessage = nullptr);

/// 仅生成与 demo_g0_two_patch 相同的 G0 控制网（行主 u：(0,v)…(5,v) 与 (5,v)…(10,v) 的全局命名与两片局部存储一致：片二第 0 行即全局 u=5）。
bool demoG0TwoPatchFillControlNet(double outPatch01[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                  double outPatch12[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                  QString* errorMessage = nullptr);

/// 由给定控制网按均匀参数采样生成 Obj 三角网格（与 demo_g0_two_patch 相同采样密度）。
bool demoG0TwoPatchSampleToObjMeshes(const double patch01[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                     const double patch12[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                     ObjMeshCpu& outPatch01,
                                     ObjMeshCpu& outPatch12,
                                     QString* errorMessage = nullptr);

/// 三片 G0：前两片与 `demoG0TwoPatchFillControlNet` 相同；第三片参数域 [0,1]×[1,2]（局部 v'∈[0,1]），
/// 与第一片在 **v=1**（第一片 j=kDeg 行）处控制点完全相同。
bool demoG0ThreePatchFillControlNet(double outPatch01[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                    double outPatch12[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                    double outPatch13[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                    QString* errorMessage = nullptr);

bool demoG0ThreePatchSampleToObjMeshes(const double patch01[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                       const double patch12[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                       const double patch13[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                       ObjMeshCpu& outPatch01,
                                       ObjMeshCpu& outPatch12,
                                       ObjMeshCpu& outPatch13,
                                       QString* errorMessage = nullptr);

/// 构造三片双 5 次 Bézier 演示网格（G0：片一与片二沿 u=1；片一与片三沿 v=1）。
bool demoG0ThreePatchBuildThreeBezierPatches(ObjMeshCpu& outPatch01,
                                             ObjMeshCpu& outPatch12,
                                             ObjMeshCpu& outPatch13,
                                             QString* errorMessage = nullptr);

/// 四片 G0：参数域按 patch0…3 分别为 [0,1]×[0,1]、[-1,0]×[0,1]、[-1,0]×[-1,0]、[0,1]×[-1,0]（每片局部 (u,v)∈[0,1]²），
/// 沿 s=0、t=0 等公共边控制网一致（G0）。
bool demoG0FourPatchFillControlNet(double outPatch0[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                   double outPatch1[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                   double outPatch2[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                   double outPatch3[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                   QString* errorMessage = nullptr);

bool demoG0FourPatchSampleToObjMeshes(const double patch0[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                      const double patch1[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                      const double patch2[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                      const double patch3[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
                                      ObjMeshCpu& outPatch0,
                                      ObjMeshCpu& outPatch1,
                                      ObjMeshCpu& outPatch2,
                                      ObjMeshCpu& outPatch3,
                                      QString* errorMessage = nullptr);

/// 构造四片双 5 次 Bézier 演示网格（demo_g0，G0 闭合环）。
bool demoG0FourPatchBuildFourBezierPatches(ObjMeshCpu& outPatch0,
                                           ObjMeshCpu& outPatch1,
                                           ObjMeshCpu& outPatch2,
                                           ObjMeshCpu& outPatch3,
                                           QString* errorMessage = nullptr);
