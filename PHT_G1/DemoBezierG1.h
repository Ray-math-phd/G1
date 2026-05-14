#pragma once

#include "DemoBezierG0.h"

#include <QString>

/// 以 demo G0 控制网为初值，在 C0 + 常系数 G1（控制点形式）硬约束下做最小范数修正，再采样为 Obj。
/// 常数：α=2, β=-1, γ=0（实现见 DemoBezierG1.cpp）。
bool demoG1TwoPatchConstrainedLeastSquaresBuild(ObjMeshCpu& outPatch01,
                                               ObjMeshCpu& outPatch12,
                                               QString* errorMessage = nullptr);

/// 与 `demoG1TwoPatchConstrainedLeastSquaresBuild` 相同的 u 向 C0+G1 投影，仅写回控制网（输入须已由 G0 填充且与双片布局一致）。
bool demoG1TwoPatchConstrainedLeastSquaresApplyToControlNets(
    double outPatch01[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
    double outPatch12[kDemoTwoPatchBezierCpPerEdge][kDemoTwoPatchBezierCpPerEdge][3],
    QString* errorMessage = nullptr);
