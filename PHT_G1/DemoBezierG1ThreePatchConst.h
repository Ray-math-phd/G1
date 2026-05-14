#pragma once

#include "ObjLoader.h"

#include <QString>

/// 3patch 下常系数 G1：α=2, γ=−1, β=0（与 2patch `demo_g1_const` 相同参数）。
/// 片 [0,1]² 与 [1,2]×[0,1] 在 **u 向** 拼接线处的 G1（与双片 `demoG1TwoPatchConstrainedLeastSquaresBuild` 等价，初值为三片 G0 前两片）。
bool demoG1ConstThreePatchSeamUBuild(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch12, QString* errorMessage = nullptr);

/// 片 [0,1]² 与 [0,1]×[1,2] 在 **v 向** 拼接：先完成片一与片二的 u 向 G1；再将公共边做 C0（第三片 j=0 列拷贝第一片 j=p 列）；
/// 片一上 (4,5)(5,5)(4,4)(5,4) 四控制点在 u 向 G1 后视为常量，不进入 v 向最小二乘未知量；在 C0+G1 齐次约束下对其余控制点做最小范数修正（α,γ,β 与双片 demo 相同）。
bool demoG1ConstThreePatchSeamVBuild(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch13, QString* errorMessage = nullptr);
