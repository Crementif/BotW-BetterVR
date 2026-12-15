#include "pch.h"
#include "game_state.h"
#include "game/game.h"
#include "cemu/cemu_host.h"
#include "game/botw/camera/camera.h"
#include "game/botw/player/bow.h"
#include "game/botw/player/player.h"
#include "game/botw/player/flurry_rush.h"
#include "game/botw/player/weapon.h"
#include "instance.h"

static std::atomic_bool s_eventActive = false;
// the camera picked with the cutscene button, kept across events the game chains together
static std::atomic<EventMode> s_eventModeOverride = EventMode::NO_EVENT;
static std::atomic_uint32_t s_cameraToggles = 0;
static constexpr std::chrono::seconds ChainedEventGap = std::chrono::seconds(3);
static std::atomic<Events::Settings> s_currentEventSettings = Events::Settings{};
static std::unordered_map<std::string, Events::Settings> s_eventSettings;
static std::atomic_uint32_t s_recordingOutputMode = 0;
static std::atomic<Game::Presentation> s_presentation = Game::Presentation{};
static std::atomic<Game::ArrowCount> s_arrowCount = Game::ArrowCount{};

constexpr Events::Settings defaultFirstPersonSettings = {
    .firstPerson = true,
    .disablePlayerDrivenLinkHands = false,
    .ignoreCameraRotation = true
};

uint32_t Screens::GetAddress(ScreenId screen) {
    uint32_t screenManagerInstance = Guest::Get<uint32_t>(0x1047E650).getLE();
    if (screenManagerInstance == 0) {
        return 0;
    }

    uint32_t screenPtrs = Guest::Get<uint32_t>(screenManagerInstance + 0x18).getLE();
    return Guest::Get<uint32_t>(screenPtrs + (std::to_underlying(screen) * 4)).getLE();
}

bool Screens::HasInstance(ScreenId screen) {
    return GetAddress(screen) != 0;
}

bool Screens::IsVisible(ScreenId screen) {
    uint32_t screenPtr = GetAddress(screen);
    if (screenPtr == 0) {
        return false;
    }

    // true when the screen is open or transitioning to be closed/opened, the inverse of Screen::isClosed()
    const int8_t openPriority = (int8_t)Guest::Get<uint8_t>(screenPtr + 0x95).getLE();
    const int8_t screenState = (int8_t)Guest::Get<uint8_t>(screenPtr + 0x96).getLE();
    return screenState != 0 || openPriority > 0;
}

bool Screens::IsAnyFadeVisible() {
    return IsVisible(ScreenId::FadeDemo_00) || IsVisible(ScreenId::Fade) || IsVisible(ScreenId::FadeStatus_00);
}

bool Screens::IsLoadingVisible() {
    // not the fade screens, plenty of those sit open during normal gameplay
    return IsVisible(ScreenId::LoadingWeapon_00);
}

bool Screens::IsTitleVisible() {
    return IsVisible(ScreenId::Title_00);
}

bool Events::IsActive() {
    return s_eventActive.load(std::memory_order_relaxed);
}

static EventMode GetActiveEventMode() {
    const EventMode overrideMode = s_eventModeOverride.load(std::memory_order_relaxed);
    return overrideMode != EventMode::NO_EVENT ? overrideMode : GetSettings().GetCutsceneCameraMode();
}

void Events::ToggleCameraMode() {
    if (!IsActive() || GameState::IsFlatCameraModeActive()) {
        return;
    }

    const EventMode mode = GameState::IsFirstPerson() ? EventMode::ALWAYS_THIRD_PERSON : EventMode::ALWAYS_FIRST_PERSON;
    s_eventModeOverride = mode;
    s_cameraToggles.fetch_add(1, std::memory_order_relaxed);
    Log::print<INFO>("Switched this cutscene to {} person", mode == EventMode::ALWAYS_FIRST_PERSON ? "first" : "third");
}

std::optional<Events::Settings> Events::GetFirstPersonSettings() {
    if (!IsActive() || GetActiveEventMode() == EventMode::ALWAYS_THIRD_PERSON) {
        return std::nullopt;
    }

    Settings settings = s_currentEventSettings.load(std::memory_order_relaxed);
    if (GetSettings().AlwaysPreventFirstPersonCutsceneCameraMovement()) {
        settings.ignoreCameraRotation = true;
    }
    return settings;
}

bool Events::UsesAnimatedHands() {
    const std::optional<Settings> settings = GetFirstPersonSettings();
    return settings.has_value() && settings->disablePlayerDrivenLinkHands && GameState::IsFirstPerson();
}

static void ApplyEventSetting(Events::Settings& entry, std::string_view setting) {
    if (setting == "FP_ON") entry.firstPerson = true;
    else if (setting == "FP_OFF") entry.firstPerson = false;
    else if (setting == "HND_ON") entry.disablePlayerDrivenLinkHands = true;
    else if (setting == "HND_OFF") entry.disablePlayerDrivenLinkHands = false;
    else if (setting == "PAN_ON") entry.ignoreCameraRotation = false;
    else if (setting == "PAN_OFF") entry.ignoreCameraRotation = true;
    else if (setting == "CTRL_ON") entry.demoEnableCameraInput = false;
    else if (setting == "CTRL_OFF") entry.demoEnableCameraInput = true;
    else if (setting == "PROMPT_ON") entry.showCameraPrompt = true;
    else Log::print<WARNING>("Unknown cutscene default setting: {}", setting);
}

// the table is a list of "EventName,SETTING,SETTING" strings in patch_Settings_Cutscenes.asm
static void LoadEventSettingsTable(uint32_t tableAddress) {
    if (!s_eventSettings.empty()) {
        return;
    }

    const char* currPtr = Guest::CString(tableAddress);
    while (*currPtr != '\0') {
        const std::string_view line(currPtr);
        currPtr += line.length() + 1;

        size_t commaPos = line.find(',');
        if (commaPos == std::string_view::npos) {
            continue;
        }

        Events::Settings entry = {};
        for (auto setting : std::views::split(line.substr(commaPos + 1), ',')) {
            ApplyEventSetting(entry, std::string_view(setting.begin(), setting.end()));
        }
        s_eventSettings.insert_or_assign(std::string(line.substr(0, commaPos)), entry);
    }

    Log::print<VERBOSE>("Initialized cutscene default settings for {} events.", s_eventSettings.size());
}

static void PublishPresentation();

// todo: Fix sped-up cutscenes. You can go in-game into a save file that didn't have DLC yet, and it'll give you a sped up Demo200_0.
static void hook_GetEventName(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    static std::string s_currentEvent;
    static std::string s_currentEntryPoint;
    static std::chrono::steady_clock::time_point s_lastEventEnd = {};

    const bool isEventActive = hCPU->gpr[3] != 0;
    if (!isEventActive) {
        if (!s_currentEvent.empty()) {
            Log::print<INFO>("Event '{}' has now ended", s_currentEvent);
            s_currentEvent.clear();
            s_currentEntryPoint.clear();
            s_lastEventEnd = std::chrono::steady_clock::now();
            s_eventActive = false;
            PublishPresentation();
        }
        return;
    }

    const std::string_view eventName = Guest::CString(hCPU->gpr[4]);
    const std::string_view entryPointName = Guest::CString(hCPU->gpr[5]);
    if (s_currentEvent == eventName && s_currentEntryPoint == entryPointName) {
        return;
    }
    s_currentEvent = eventName;
    s_currentEntryPoint = entryPointName;
    Events::Settings settings = defaultFirstPersonSettings;
    if (auto it = s_eventSettings.find(s_currentEvent); it != s_eventSettings.end()) {
        settings = it->second;
        Log::print<INFO>("Event '{}' started at '{}' (first person {}, ignore camera rotation {}, game-animated hands {})", eventName, entryPointName, settings.firstPerson ? "ON" : "OFF", settings.ignoreCameraRotation ? "ON" : "OFF", settings.disablePlayerDrivenLinkHands ? "ON" : "OFF");
    }
    else {
        Log::print<INFO>("Event '{}' started at '{}' (default settings)", eventName, entryPointName);
    }
    s_currentEventSettings = settings;
    if (!s_eventActive && std::chrono::steady_clock::now() - s_lastEventEnd > ChainedEventGap && s_eventModeOverride.exchange(EventMode::NO_EVENT) != EventMode::NO_EVENT) {
        Log::print<INFO>("Cleared the camera picked in the previous cutscene");
    }
    s_eventActive = true;
    PublishPresentation();
}

bool GameState::IsFirstPerson() {
    if (IsFlatCameraModeActive()) {
        return false;
    }

    if (!Events::IsActive()) {
        return GetSettings().GetCameraMode() == CameraMode::FIRST_PERSON;
    }

    const EventMode mode = GetActiveEventMode();
    if (mode == EventMode::ALWAYS_THIRD_PERSON) {
        return false;
    }
    return mode != EventMode::FOLLOW_DEFAULT_EVENT_SETTINGS || s_currentEventSettings.load(std::memory_order_relaxed).firstPerson;
}

bool GameState::IsThirdPerson() {
    return !IsFirstPerson();
}

bool GameState::UseBlackBarsDuringEvents() {
    if (IsFlatCameraModeActive() || !Events::IsActive() || IsFirstPerson()) {
        return false;
    }

    return GetSettings().UseBlackBarsForCutscenes();
}

static constexpr uint32_t Root38ActiveReasonsAddress = 0x105296BC;
static constexpr uint32_t UiManagerInstanceAddress = 0x1046BDD8;

// uiManager's open menu, 0 once it closes: 1 inventory, 2 slate apps, 3 quick menu, 4 the camera's save prompt
static uint32_t GetOpenUiMenu() {
    constexpr uint32_t UiManagerOpenMenuOffset = 0x40800;

    const uint32_t uiManager = Guest::Get<uint32_t>(UiManagerInstanceAddress).getLE();
    return uiManager != 0 ? Guest::Get<uint32_t>(uiManager + UiManagerOpenMenuOffset).getLE() : 0;
}

// the slate's map, album and compendium tabs share one uiManager menu, AppMap_00 alone stays visible after use
static bool IsSlateAppOpen() {
    constexpr uint32_t SlateAppMenu = 2;
    constexpr uint32_t SlatePauseReason = 1 << 1;

    return (Guest::Get<uint32_t>(Root38ActiveReasonsAddress).getLE() & SlatePauseReason) != 0 && GetOpenUiMenu() == SlateAppMenu;
}

// the game hides the world behind these menus, also when they're opened from the camera rune or scope
static bool IsWorldHidingMenuOpen() {
    const uint32_t menu = GetOpenUiMenu();
    return menu >= 1 && menu <= 3;
}

bool GameState::IsGameMenuOpen() {
    return GetOpenUiMenu() != 0;
}

// a pause that starts in gameplay keeps counting as fresh, the camera only updates again the frame after it ends
static std::atomic_uint32_t s_framesSinceGameplayPause = UINT32_MAX;

static void TrackGameplayPause() {
    const uint32_t frames = s_framesSinceGameplayPause.load(std::memory_order_relaxed);
    if (Guest::Get<uint32_t>(Root38ActiveReasonsAddress).getLE() != 0) {
        if (frames == 0 || Camera::GetFramesSinceLastUpdate() <= 4)
            s_framesSinceGameplayPause.store(0, std::memory_order_relaxed);
    }
    else if (frames != UINT32_MAX) {
        s_framesSinceGameplayPause.store(frames + 1, std::memory_order_relaxed);
    }
}

// menus set the pause word on the frame they open, the camera only goes stale a few frames later
bool GameState::IsInGame() {
    const uint32_t staleFrames = std::min(Camera::GetFramesSinceLastUpdate(), s_framesSinceGameplayPause.load(std::memory_order_relaxed));
    return Guest::Get<uint32_t>(Root38ActiveReasonsAddress).getLE() == 0 && staleFrames <= 4 && !Screens::HasInstance(ScreenId::PauseMenuInfo_00) && !IsSlateAppOpen();
}

bool GameState::IsShowingMenu() {
    return IsFlatCameraModeActive() || !IsInGame() || Screens::HasInstance(ScreenId::ShopBG_00) || Screens::HasInstance(ScreenId::MessageDialog);
}

constexpr uint32_t RuneMgrInstanceAddress = 0x10463798;
constexpr uint32_t RuneMgrFlagsOffset = 0x4C;
constexpr uint32_t RuneMgrSelectedRuneOffset = 0x1D4;

bool GameState::IsScopeModeActive() {
    constexpr uint32_t TelescopeActiveMask = 1 << 5;

    const uint32_t runeMgr = Guest::Get<uint32_t>(RuneMgrInstanceAddress).getLE();
    return runeMgr != 0 && (Guest::Get<uint32_t>(runeMgr + RuneMgrFlagsOffset).getLE() & TelescopeActiveMask) != 0;
}

bool GameState::IsCameraFinderModeActive() {
    // Bit 4 is shared by every equipped rune, so also require RuneType_Camera.
    constexpr uint32_t RuneActiveMask = 1 << 4;
    constexpr uint32_t CameraRune = 5;

    const uint32_t runeMgr = Guest::Get<uint32_t>(RuneMgrInstanceAddress).getLE();
    return runeMgr != 0 && (Guest::Get<uint32_t>(runeMgr + RuneMgrFlagsOffset).getLE() & RuneActiveMask) != 0 && Guest::Get<uint32_t>(runeMgr + RuneMgrSelectedRuneOffset).getLE() == CameraRune;
}

bool GameState::IsFlatCameraModeActive() {
    return IsScopeModeActive() || IsCameraFinderModeActive();
}

bool GameState::UseFlatCameraPresentation() {
    return IsFlatCameraModeActive() && !Screens::IsAnyFadeVisible() && !IsWorldHidingMenuOpen();
}

bool GameState::UseMonoFrameBufferTemporarilyDuringMenusOrPictures() {
    const RND_Renderer* renderer = VRManager::instance().XR->GetRenderer();
    return !Screens::IsAnyFadeVisible() && (UseFlatCameraPresentation() || Screens::HasInstance(ScreenId::PauseMenuInfo_00) || (renderer != nullptr && renderer->IsGameCapturing3DFrameBuffer()));
}

uint32_t GameState::GetRecordingOutputMode() {
    return s_recordingOutputMode.load(std::memory_order_relaxed);
}

Game::Presentation Game::GetPresentation() {
    return s_presentation.load(std::memory_order_relaxed);
}

// MoviePlayer::sInstance, +0x16 is set once it draws its first frame
constexpr uint32_t MoviePlayerInstanceAddress = 0x1047B418;

static bool IsMoviePlaying() {
    const uint32_t moviePlayer = Guest::Get<uint32_t>(MoviePlayerInstanceAddress).getLE();
    return moviePlayer != 0 && Guest::Get<uint8_t>(moviePlayer + 0x16).getLE() != 0;
}

// ScreenPaArrowPointer, the bow reticle part of MainScreen_00
constexpr uint32_t MainScreenArrowReticleOffset = 0x1B7C;
constexpr uint32_t ReticleStateOffset = 0x8C;
constexpr uint32_t ReticleLayoutOffset = 0xC;
constexpr uint32_t ReticleInvalidAnimatorOffset = 0xAC;
constexpr uint32_t AnimatorFrameOffset = 0xC;
constexpr uint32_t LayoutRootPaneOffset = 0xC;
constexpr uint32_t PaneParentOffset = 0xC;
constexpr uint32_t PaneFlagsOffset = 0x44;
constexpr uint32_t PaneGlobalAlphaOffset = 0x46;
// MainShortCut_00 hands the reticle its count, and hides it when the bow has its own arrows
constexpr uint32_t ShortCutArrowCountOffset = 0x1C10;
constexpr uint32_t ShortCutBowArrowNameOffset = 0x1C1C;

static Game::ArrowCount ReadArrowCount() {
    if (!Screens::IsVisible(ScreenId::MainScreen_00)) {
        return {};
    }
    const uint32_t reticle = Guest::Get<uint32_t>(Screens::GetAddress(ScreenId::MainScreen_00) + MainScreenArrowReticleOffset).getLE();
    if (reticle == 0) {
        return {};
    }
    // the same states sub_2FBCA20 counts as a shown pointer
    const uint32_t state = Guest::Get<uint32_t>(reticle + ReticleStateOffset).getLE();
    if (state != 1 && state != 3 && state != 5 && state != 7) {
        return {};
    }
    const uint32_t layout = Guest::Get<uint32_t>(reticle + ReticleLayoutOffset).getLE();
    const uint32_t rootPane = layout != 0 ? Guest::Get<uint32_t>(layout + LayoutRootPaneOffset).getLE() : 0;
    if (rootPane == 0) {
        return {};
    }
    uint32_t pane = rootPane;
    for (uint32_t depth = 0; pane != 0 && depth < 16; depth++) {
        if ((Guest::Get<uint8_t>(pane + PaneFlagsOffset).getLE() & 1) == 0) {
            return {};
        }
        pane = Guest::Get<uint32_t>(pane + PaneParentOffset).getLE();
    }

    Game::ArrowCount arrowCount = {};
    arrowCount.shown = true;
    arrowCount.alpha = (float)Guest::Get<uint8_t>(rootPane + PaneGlobalAlphaOffset).getLE() / 255.0f;
    if (const uint32_t invalidAnimator = Guest::Get<uint32_t>(reticle + ReticleInvalidAnimatorOffset).getLE(); invalidAnimator != 0) {
        arrowCount.outOfArrows = Guest::Get<float>(invalidAnimator + AnimatorFrameOffset).getLE() > 0.0f;
    }
    if (const uint32_t shortCut = Screens::GetAddress(ScreenId::MainShortCut_00); shortCut != 0) {
        arrowCount.count = (int32_t)Guest::Get<uint32_t>(shortCut + ShortCutArrowCountOffset).getLE();
        const uint32_t bowArrowName = Guest::Get<uint32_t>(shortCut + ShortCutBowArrowNameOffset).getLE();
        arrowCount.countShown = bowArrowName != 0 && Guest::Get<uint8_t>(bowArrowName).getLE() == 0;
    }
    return arrowCount;
}

Game::ArrowCount Game::GetArrowCount() {
    return s_arrowCount.load(std::memory_order_relaxed);
}

static void PublishPresentation() {
    s_arrowCount.store(ReadArrowCount(), std::memory_order_relaxed);
    Game::Presentation presentation = {};
    presentation.inGame = GameState::IsInGame();
    presentation.pauseMenuOpen = Screens::HasInstance(ScreenId::PauseMenuInfo_00);
    // MainShortCut_00 stays allocated after the first use.
    presentation.quickMenuOpen = GetOpenUiMenu() == 3;
    presentation.mapOpen = IsSlateAppOpen();
    presentation.fadeVisible = Screens::IsAnyFadeVisible();
    presentation.flatCamera = GameState::UseFlatCameraPresentation();
    presentation.blackBars = GameState::UseBlackBarsDuringEvents();
    presentation.moviePlaying = IsMoviePlaying();
    // LoadingWeapon_00 is just a spinner, also shown when equipping items while paused.
    presentation.loadingBackdropVisible = Screens::IsVisible(ScreenId::FadeStatus_00);
    presentation.loadingScreenVisible = presentation.loadingBackdropVisible || (presentation.fadeVisible && Screens::IsLoadingVisible());
    presentation.aimingItemHeld = Weapons::IsAimingItemHeld();
    presentation.cutsceneActive = Events::IsActive();
    presentation.cutsceneCameraSwitchable = Events::IsActive() && !GameState::IsShowingMenu();
    presentation.cutsceneFirstPerson = GameState::IsFirstPerson();
    presentation.cutsceneShowsCameraPrompt = Events::IsActive() && s_currentEventSettings.load(std::memory_order_relaxed).showCameraPrompt;
    presentation.dialogVisible = Screens::HasInstance(ScreenId::MessageDialog) || Screens::IsVisible(ScreenId::DemoMessage) || Screens::IsVisible(ScreenId::MessageSp_00);
    presentation.cutsceneCameraToggles = s_cameraToggles.load(std::memory_order_relaxed);
    presentation.recordingOutputMode = GameState::GetRecordingOutputMode();
    s_presentation.store(presentation, std::memory_order_relaxed);
}

static void LogScreenChanges() {
#ifdef _DEBUG
    static std::unordered_set<ScreenId> s_prevEnabledScreens;
    std::unordered_set<ScreenId> currentEnabledScreens;
    for (uint32_t i = 0; i < std::to_underlying(ScreenId::ScreenId_END); i++) {
        ScreenId id = (ScreenId)i;
        if (Screens::HasInstance(id)) {
            if (!s_prevEnabledScreens.contains(id)) {
                if (currentEnabledScreens.empty()) {
                    Log::print<INFO>("---------");
                }
                Log::print<INFO>("Screen {} is ON", ScreenIdToString(id));
            }
            currentEnabledScreens.emplace(id);
        }
        else if (s_prevEnabledScreens.contains(id)) {
            Log::print<INFO>("Screen {} is OFF", ScreenIdToString(id));
        }
    }
    s_prevEnabledScreens = std::move(currentEnabledScreens);
#endif
}

// sead::GameFrameworkCafe::presentAndDrawDone, once per presented frame
static void hook_UpdateSettings(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    uint32_t recordingOutputMode = 0;
    Guest::ReadBE(0x10416BF4, &recordingOutputMode);
    s_recordingOutputMode.store(recordingOutputMode, std::memory_order_relaxed);

    if (GetSettings().IsDebuggingToolsEnabled()) {
        VRManager::instance().Debugger->UpdateEntityMemory();
    }

    Camera::OnGameFrame();
    Player::OnGameFrame();
    Weapons::OnGameFrame();
    FlurryRush::OnGameFrame();
    Bow::OnGameFrame();
    LogScreenChanges();
    TrackGameplayPause();
    PublishPresentation();

    LoadEventSettingsTable(hCPU->gpr[6]);
}

static void hook_IsLoadingScreenVisible(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    hCPU->gpr[3] = Screens::IsLoadingVisible() ? 1 : 0;
}

// the Wii U timebase that OSSleepTicks counts in
constexpr double WiiUTimerTicksPerSecond = 62156250.0;
constexpr std::chrono::nanoseconds ThrottledFramePeriod = std::chrono::nanoseconds(1'000'000'000 / 60);

static void hook_GetFrameThrottleTicks(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    static std::chrono::steady_clock::time_point s_nextFrameDeadline = {};

    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if ((!Screens::IsLoadingVisible() && !Screens::IsTitleVisible()) || now >= s_nextFrameDeadline) {
        s_nextFrameDeadline = now + ThrottledFramePeriod;
        hCPU->gpr[3] = 0;
        return;
    }

    const std::chrono::steady_clock::duration remaining = s_nextFrameDeadline - now;
    s_nextFrameDeadline += ThrottledFramePeriod;
    hCPU->gpr[3] = (uint32_t)(std::chrono::duration<double>(remaining).count() * WiiUTimerTicksPerSecond);
}

void GameState::RegisterHooks() {
    CemuHost::RegisterHook("hook_UpdateSettings", &hook_UpdateSettings);
    CemuHost::RegisterHook("hook_GetEventName", &hook_GetEventName);
    CemuHost::RegisterHook("hook_IsLoadingScreenVisible", &hook_IsLoadingScreenVisible);
    CemuHost::RegisterHook("hook_GetFrameThrottleTicks", &hook_GetFrameThrottleTicks);
}
