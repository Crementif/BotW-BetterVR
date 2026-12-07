#pragma once
#include "cemu/guest_memory.h"

using HookFunction = void (*)(PPCInterpreter_t* hCPU);

class CemuHost {
public:
    CemuHost();

    static uint64_t GetCurrentTitleId();
    static void RegisterHook(const char* name, HookFunction function);
    // 0,0 is the top left, 1,1 the bottom right
    static void SetFoveationCentres(const float left[2], const float right[2]);
    static void SetFoveatedShadingActive(bool active);
    // makes the foveation easy to see
    static void SetFoveationExaggerated(bool exaggerated);
    // 0 shows the whole image
    static void CropWindowToAspectRatio(float aspectRatio);
    // a new preset only applies after a restart
    static std::vector<std::string> GetGraphicsPresets(std::string_view category);
    static std::string GetGraphicsPreset(std::string_view category);
    static void SetGraphicsPreset(std::string_view category, std::string_view preset);
    static void OpenGraphicPacksWindow();
    static std::filesystem::path GetUserDataPath();
    static void WriteLog(std::string_view text, bool timestamp);
    static void FlushLog();
    struct GuestMemoryArea {
        uint8_t* host;
        uint32_t guest;
        uint32_t size;
    };
    static GuestMemoryArea GetGuestMemoryArea();
    // only call this while handling a host event
    static void AttachToNextSubmit(VkSemaphore wait, uint64_t waitValue, VkSemaphore signal, uint64_t signalValue);

private:
    static uint8_t* GetGuestMemoryBase();
};
