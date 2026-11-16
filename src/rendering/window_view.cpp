#include "pch.h"

#include "window_view.h"
#include "instance.h"
#include "game/game.h"
#include "utils/render_utils.h"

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
    return std::min(image.right - image.left, (image.up - image.down) * RenderUtils::WindowAspectRatio) * 0.5f;
}

float WindowView::GetWidestFov() {
    const std::optional<TanRect> image = GetImageRect(-1);
    return image.has_value() ? glm::degrees(2.0f * atanf(WidestHalfWidth(*image))) : 0.0f;
}

std::optional<WindowView::CornerUvs> WindowView::Update(long frameIdx) {
    const std::optional<TanRect> image = GetImageRect(frameIdx);
    if (!image.has_value()) {
        return std::nullopt;
    }

    // only the wider recording view has room to narrow, punching in always shows as much as fits
    const float wantedFov = Game::GetPresentation().recordingOutputMode != 0 ? std::min((float)GetSettings().windowFov, 170.0f) : 170.0f;
    const float wantedHalfWidth = tanf(glm::radians(wantedFov) * 0.5f);
    const float halfWidth = std::min(wantedHalfWidth, WidestHalfWidth(*image));
    const float halfHeight = halfWidth / RenderUtils::WindowAspectRatio;
    // the image's sides differ per eye, so it's centered sideways but kept level with the eye vertically
    const float centerX = (image->left + image->right) * 0.5f;
    const float centerY = std::clamp(0.0f, image->down + halfHeight, image->up - halfHeight);

    auto toUv = [&](float x, float y) {
        return glm::fvec2((x - image->left) / (image->right - image->left), (image->up - y) / (image->up - image->down));
    };
    return CornerUvs{
        toUv(centerX - halfWidth, centerY + halfHeight),
        toUv(centerX + halfWidth, centerY + halfHeight),
        toUv(centerX + halfWidth, centerY - halfHeight),
        toUv(centerX - halfWidth, centerY - halfHeight),
    };
}
