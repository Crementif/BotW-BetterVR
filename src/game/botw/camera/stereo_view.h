#pragma once

namespace StereoView {
    void RegisterHooks();

    uint32_t GetSharedMemoryAddress();
    void ResetFlatCameraFov();
    // the game's own camera, before the headset moves it
    std::optional<glm::mat4> GetGameCameraWorld();
    // the head position both eyes are placed around, empty while the game shows its own camera
    std::optional<glm::fvec3> GetEyeCentre();
}
