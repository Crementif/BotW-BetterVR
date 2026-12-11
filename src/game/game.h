#pragma once

namespace Game {
    struct Title {
        std::string_view name;
        // the EU, US and JP releases
        std::array<uint64_t, 3> titleIds;
        std::string_view vrPack;
        std::string_view graphicsPack;
        // a community pack the game needs in VR, applied after the VR pack
        std::string_view requiredPack;
        // the update the patches are made for
        uint16_t requiredVersion;
        // the 3D render targets before the graphics pack scales them to the eye resolution
        uint32_t renderWidth;
        uint32_t renderHeight;
    };
    std::span<const Title> GetTitles();
    const Title* FindTitle(uint64_t titleId);
    void RegisterHooks();

    // taken on the game's thread so presenting doesn't read guest memory while it changes
    struct Presentation {
        bool inGame;
        bool pauseMenuOpen;
        bool quickMenuOpen;
        bool mapOpen;
        bool fadeVisible;
        bool flatCamera;
        bool blackBars;
        bool moviePlaying;
        bool loadingScreenVisible;
        // the loading screens with a full-view white backdrop, FadeStatus_00 is the one shown while a save loads
        bool loadingBackdropVisible;
        bool aimingItemHeld;
        bool cutsceneActive;
        bool cutsceneCameraSwitchable;
        bool cutsceneFirstPerson;
        bool cutsceneShowsCameraPrompt;
        bool dialogVisible;
        uint32_t cutsceneCameraToggles;
        uint32_t recordingOutputMode;
    };
    Presentation GetPresentation();

    glm::mat4 GetTrackingOrigin();
    // blacks out the view while a snap turn happens
    float GetComfortFadeAmount();
    struct Vignette {
        float amount;
        glm::fvec3 color;
    };
    Vignette GetVignette();
    void QueueWorldOverlays(long presentedFrameIdx);
    void DrawDebugWindows();

    struct GuideImage {
        uint32_t width;
        uint32_t height;
        // premultiplied rgba8
        std::vector<uint8_t> pixels;
        // white shapes that take the guide's accent colour
        bool tinted;
        // swapped at runtime for the equipped item's icon, this image stands in until then
        bool replaceable = false;
        uint8_t fallback = 0;
        // drawn bigger than the item icons
        bool picture = false;
    };
    // indexed by GuideCard::images, empty until the game has loaded and they're decoded
    std::optional<std::vector<GuideImage>> GetGuideImages();

    inline constexpr size_t MaxGuideEquippedImages = 12;
    struct GuideEquippedImage {
        uint8_t image;
        // empty when nothing is equipped or the game has no icon for it
        std::shared_ptr<const GuideImage> pixels;
    };
    struct GuideEquipped {
        std::array<GuideEquippedImage, MaxGuideEquippedImages> images;
        uint64_t generation;
    };
    GuideEquipped GetGuideEquipped();

    // a grip held over a body slot, filling up until it opens that slot's menu
    struct GuideHold {
        bool active;
        float progress;
        uint8_t image;
        // what the same slot opens in the other case, shown faded so it's clear you won't get it
        uint8_t skipped;
        // counts up each time a hold opens its menu
        uint32_t completions;
        // more of what the menu holds, peeking out from behind the image
        std::array<uint8_t, 2> stack;
    };
    struct GuideLive {
        std::array<GuideHold, 2> holds;
        // what each hand holds, as a guide image
        std::array<uint8_t, 2> held;
        bool bowDrawn;
        bool weaponInHand;
    };
    GuideLive GetGuideLive();

    inline constexpr size_t MaxGuideCardImages = 4;
    enum class GuideWhen : uint8_t {
        Always,
        WeaponInHand,
        NoWeaponInHand,
        BowDrawn,
        NoBowDrawn
    };
    struct GuideCard {
        const char* icon;
        // 0 is none, the icon stands in until they're loaded
        std::array<uint8_t, MaxGuideCardImages> images;
        const char* title;
        const char* hint;
        glm::fvec3 cardOffset;
        // relative to the body, or to the hand it's anchored to
        glm::fvec3 zoneOffset;
        float zoneRadius;
        // the hand the zone follows, -1 for the body
        int8_t anchorHand = -1;
        // faded and not pointing anywhere unless this holds
        GuideWhen when = GuideWhen::Always;
        bool showZone = true;
        // the zone is behind your head, so the card points over the shoulder instead of drawing it
        bool behindHead = false;
    };
    inline constexpr size_t MaxGuideCards = 8;
    struct Guide {
        std::array<GuideCard, MaxGuideCards> cards;
        size_t count;
        uint64_t generation;
    };
    Guide GetGuide();

    struct ArrowCount {
        bool shown;
        float alpha;
        int32_t count;
        // bows that bring their own arrows hide the number
        bool countShown;
        bool outOfArrows;
    };
    ArrowCount GetArrowCount();

    bool IsCapturingMono();
    bool UsesBlackBars();
    uint32_t GetSharedMemoryAddress();
}
