#pragma once

// the 16:9 part of the eye image that Cemu's window shows
namespace WindowView {
    float GetWidestFov();
    // false when the whole image should be shown instead
    bool Draw(ImDrawList* drawList, ImTextureID image, ImVec2 pos, ImVec2 end, long frameIdx, bool worldFrozen);
}
