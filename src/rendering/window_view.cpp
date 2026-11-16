#include "pch.h"

#include "window_view.h"
#include "instance.h"
#include "game/game.h"
#include "utils/render_utils.h"

// steadying needs room to move the cut around in
static constexpr float kSteadyCropShare = 0.85f;
static constexpr float kSteadySeconds = 0.3f;

struct TanRect {
    float left;
    float right;
    float down;
    float up;
};

static std::optional<TanRect> GetImageRect(long frameIdx) {
    RND_Renderer* renderer = VRManager::instance().XR->GetRenderer();
    const std::optional<XrFovf> fov = RenderUtils::GetRenderFov(renderer->GetFOV(OpenXR::EyeSide::LEFT, frameIdx), renderer->m_widenedRenderAspectRatio);
    if (!fov.has_value()) {
        return std::nullopt;
    }
    const TanRect rect = { tanf(fov->angleLeft), tanf(fov->angleRight), tanf(fov->angleDown), tanf(fov->angleUp) };
    if (!(rect.right > rect.left) || !(rect.up > rect.down)) {
        return std::nullopt;
    }
    return rect;
}

static float WidestHalfWidth(const TanRect& image) {
    const float halfWidth = std::min(image.right - image.left, (image.up - image.down) * RenderUtils::WindowAspectRatio) * 0.5f;
    return GetSettings().steadyWindow ? halfWidth * kSteadyCropShare : halfWidth;
}

static std::optional<glm::fquat> s_steadyHead;
static std::chrono::steady_clock::time_point s_lastSteadyUpdate;

// eases the window's view towards the head, but never further behind than the image still covers
template <typename Fits>
static glm::fquat SteadyHead(const glm::fquat& head, Fits&& fits) {
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const float elapsed = std::chrono::duration<float>(now - s_lastSteadyUpdate).count();
    s_lastSteadyUpdate = now;
    if (!s_steadyHead.has_value() || elapsed > 0.5f) {
        s_steadyHead = head;
        return head;
    }

    glm::fquat steady = glm::slerp(*s_steadyHead, head, 1.0f - expf(-elapsed / kSteadySeconds));
    if (!fits(steady)) {
        float fitting = 0.0f;
        float overshooting = 1.0f;
        for (int i = 0; i < 8; i++) {
            const float middle = (fitting + overshooting) * 0.5f;
            (fits(glm::slerp(head, steady, middle)) ? fitting : overshooting) = middle;
        }
        steady = glm::slerp(head, steady, fitting);
    }
    s_steadyHead = steady;
    return steady;
}

float WindowView::GetWidestFov() {
    const std::optional<TanRect> image = GetImageRect(-1);
    return image.has_value() ? glm::degrees(2.0f * atanf(WidestHalfWidth(*image))) : 0.0f;
}

bool WindowView::Draw(ImDrawList* drawList, ImTextureID image, ImVec2 pos, ImVec2 end, long frameIdx, bool worldFrozen) {
    const std::optional<TanRect> rect = GetImageRect(frameIdx);
    if (!rect.has_value()) {
        return false;
    }

    // only the wider recording view has room to narrow, punching in always shows as much as fits
    const float wantedFov = Game::GetPresentation().recordingOutputMode != 0 ? std::min((float)GetSettings().windowFov, 170.0f) : 170.0f;
    const float wantedHalfWidth = tanf(glm::radians(wantedFov) * 0.5f);
    const float halfWidth = std::min(wantedHalfWidth, WidestHalfWidth(*rect));
    const float halfHeight = halfWidth / RenderUtils::WindowAspectRatio;
    // the image's sides differ per eye, so it's centered sideways but kept level with the eye vertically
    const float centerX = (rect->left + rect->right) * 0.5f;
    const float centerY = std::clamp(0.0f, rect->down + halfHeight, rect->up - halfHeight);

    // where a point of the window, 0 to 1 across and down, samples the image after turning the view
    auto toUv = [&](const glm::fquat& turn, float across, float down) {
        const glm::fvec3 ray = turn * glm::fvec3(centerX + (across * 2.0f - 1.0f) * halfWidth, centerY + (1.0f - down * 2.0f) * halfHeight, -1.0f);
        const float depth = std::max(-ray.z, 0.01f);
        return glm::fvec2((ray.x / depth - rect->left) / (rect->right - rect->left), (rect->up - ray.y / depth) / (rect->up - rect->down));
    };
    // the view from the steadied head, looked up in the image the real head rendered
    auto turnOf = [](const glm::fquat& head, const glm::fquat& steady) {
        return glm::inverse(head) * steady;
    };

    glm::fquat turn = glm::identity<glm::fquat>();
    const std::optional<std::array<XrView, 2>> views = VRManager::instance().XR->GetRenderer()->GetPoses(frameIdx);
    if (!GetSettings().steadyWindow || worldFrozen || !views.has_value()) {
        s_steadyHead.reset();
    }
    else {
        const glm::fquat head = ToGLM((*views)[OpenXR::EyeSide::LEFT].pose.orientation);
        // a turned rectangle stays a straight-edged shape in the image, so its corners decide if it fits
        turn = turnOf(head, SteadyHead(head, [&](const glm::fquat& candidate) {
            const glm::fquat candidateTurn = turnOf(head, candidate);
            return std::ranges::all_of(std::array{ toUv(candidateTurn, 0, 0), toUv(candidateTurn, 1, 0), toUv(candidateTurn, 1, 1), toUv(candidateTurn, 0, 1) }, [](const glm::fvec2& uv) { return uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f; });
        }));
    }

    // a turned view samples the image along a perspective warp, which two triangles would bend at their seam
    constexpr int columns = 16;
    constexpr int rows = 9;
    drawList->PushTextureID(image);
    drawList->PrimReserve(columns * rows * 6, (columns + 1) * (rows + 1));
    const ImDrawIdx firstVertex = (ImDrawIdx)drawList->_VtxCurrentIdx;
    for (int row = 0; row <= rows; row++) {
        for (int column = 0; column <= columns; column++) {
            const float across = (float)column / (float)columns;
            const float down = (float)row / (float)rows;
            const glm::fvec2 uv = toUv(turn, across, down);
            drawList->PrimWriteVtx(ImVec2(pos.x + (end.x - pos.x) * across, pos.y + (end.y - pos.y) * down), ImVec2(uv.x, uv.y), IM_COL32_WHITE);
        }
    }
    for (int row = 0; row < rows; row++) {
        for (int column = 0; column < columns; column++) {
            const ImDrawIdx topLeft = (ImDrawIdx)(firstVertex + row * (columns + 1) + column);
            const ImDrawIdx bottomLeft = (ImDrawIdx)(topLeft + columns + 1);
            drawList->PrimWriteIdx(topLeft);
            drawList->PrimWriteIdx((ImDrawIdx)(topLeft + 1));
            drawList->PrimWriteIdx((ImDrawIdx)(bottomLeft + 1));
            drawList->PrimWriteIdx(topLeft);
            drawList->PrimWriteIdx((ImDrawIdx)(bottomLeft + 1));
            drawList->PrimWriteIdx(bottomLeft);
        }
    }
    drawList->PopTextureID();
    return true;
}
