#pragma once

#include "ObjLoader.h"

#include <QString>

/// 4patch 常系数 G1（控制点形式，与 core.md「α,β,γ 均为常数」四片幅边约定一致）。
/// 连接系数：α_i = γ_i = 1，β_i = 0（i = 0,1,2,3）；在标准 (u,v) 张量索引下对四条幅边写出
/// p γ_i d^{patch_i} + p α_i d^{patch_{i−1}} − β_i E^{spoke_i} = 0（β=0 无切向 E 项）。
/// 初值为 `demoG0FourPatchFillControlNet`；在齐次 C0+G1 约束下做最小范数投影后重同步 C0，再采样为 Obj。
bool demoG1ConstFourPatchBuild(ObjMeshCpu& outPatch0,
                               ObjMeshCpu& outPatch1,
                               ObjMeshCpu& outPatch2,
                               ObjMeshCpu& outPatch3,
                               QString* errorMessage = nullptr);

/// 4patch 常系数 G1，参数满足：α₁=a, α₃=1/a（取 a=2）, α₀,α₂>0；γ₀γ₁γ₂γ₃=α₀α₂；β 不全为 0，
/// 并取与 core.md 式 (112–114) 相容的一组（α₁α₃=1 ⇒ β₁β₂=0）：β₀=β₂=0，β₃>0，β₁=−α₁α₂β₃。
bool demoG1ConstFourPatchNonZeroBetaBuild(ObjMeshCpu& outPatch0,
                                          ObjMeshCpu& outPatch1,
                                          ObjMeshCpu& outPatch2,
                                          ObjMeshCpu& outPatch3,
                                          QString* errorMessage = nullptr);
