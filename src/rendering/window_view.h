#pragma once

// the 16:9 part of the eye image that Cemu's window shows
namespace WindowView {
    // top left, top right, bottom right, bottom left
    using CornerUvs = std::array<glm::fvec2, 4>;

    float GetWidestFov();
    std::optional<CornerUvs> Update(long frameIdx);
}
