#include "pch.h"
#include "mesh_detail.h"
#include "stereo_view.h"
#include "cemu/cemu_host.h"

// these callers compute the view depth from the world-space bounding sphere in r7 and keep it there for the call
static constexpr std::array<uint32_t, 4> CALLERS_WITH_SPHERE = { 0x039ED038, 0x039EDA98, 0x039F0D10, 0x039E83F4 };

static std::optional<float> GetHeadDistance(PPCInterpreter_t* hCPU) {
    const uint32_t caller = hCPU->sprNew.LR - 4;
    if (!std::ranges::contains(CALLERS_WITH_SPHERE, caller)) {
        return std::nullopt;
    }

    const std::optional<glm::fvec3> eyeCentre = StereoView::GetEyeCentre();
    if (!eyeCentre.has_value()) {
        return std::nullopt;
    }

    // the shadow maps pick their meshes with their own view, so every view measures from the head to keep the same mesh
    const glm::fvec3 centre = Guest::Get<BEVec3>(hCPU->gpr[7]).getLE();
    return glm::length(centre - eyeCentre.value());
}

// 0x039F5E70: lfs f12, 0x10(r3) in gsys::ModelViewInfo::calcLodLevel, which picks the mesh by view depth and so swaps it as the head turns
static void hook_MeshDetailDepth(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = 0x039F5E74;

    float depth = Guest::Get<float>(hCPU->gpr[3] + 0x10).getLE();
    if (std::optional<float> distance = GetHeadDistance(hCPU)) {
        depth = -distance.value();
    }
    hCPU->fpr[12].fp0 = depth;
    hCPU->fpr[12].fp1 = depth;
}

void MeshDetail::RegisterHooks() {
    CemuHost::RegisterHook("hook_MeshDetailDepth", &hook_MeshDetailDepth);
}
