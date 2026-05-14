#pragma once

#include "ObjLoader.h"

#include <QString>

/// 以 demo G0 控制网为初值，在 C0 + G1（α、γ 常数，β(t)=β₀(1−t)−β₁t）硬约束下做最小范数修正，再采样为 Obj。
/// 约束形式见 core.md「α(t),γ(t)为常数，β(t)为线性函数」：pγ(cⱼ−a_{p−1,j})+pα(b_{1,j}−cⱼ)−Θⱼ=0。
/// 系数：α=2, γ=−1, β₀=1, β₁=1（α 与 γ 异号，β₀,β₁>0）。
bool demoG1LinearBetaTwoPatchConstrainedLeastSquaresBuild(ObjMeshCpu& outPatch01,
                                                           ObjMeshCpu& outPatch12,
                                                           QString* errorMessage = nullptr);
