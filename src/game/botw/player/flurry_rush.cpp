#include "pch.h"
#include "flurry_rush.h"
#include "player.h"
#include "weapon.h"
#include "cemu/cemu_host.h"
#include "game/botw/game_state.h"
#include "rendering/haptics.h"

using FlurryClock = std::chrono::steady_clock;

static constexpr uint32_t PLAYER_SLOW_FLAGS = 0x83C;
static constexpr uint32_t PLAYER_ATTACK_FLAGS = 0x8E0;
static constexpr uint32_t PLAYER_SLOW_TIMER = 0x179C;
static constexpr uint32_t PLAYER_HANG_TIMER = 0x1308;
static constexpr uint32_t PLAYER_RUSH_HITS = 0x19B8;
static constexpr uint32_t SLOW_FLAG_JUST_AVOID = 0x4000;
static constexpr uint32_t SLOW_FLAG_RUSH_QUEUED = 0x200;
static constexpr uint32_t SLOW_FLAG_FORCE_SLOW_PLAYER = 0x10000;
static constexpr uint32_t ATTACK_FLAG_CUT_AFTER_JUST = 0x8000000;
static constexpr float JUST_AVOID_HOLD_TIMER = 9000.0f;
static constexpr float RUSH_LAST_CUT_TIMER = 10.0f;
static constexpr float COMMITTED_HANG_FRAMES = 0.5f;

static constexpr auto SWING_INPUT_BUFFER = std::chrono::milliseconds(300);

static constexpr glm::fvec3 WINDOW_VIGNETTE_COLOR = { 0.45f, 0.8f, 1.0f };
static constexpr glm::fvec3 RUSH_VIGNETTE_COLOR = { 0.75f, 0.92f, 1.0f };
static constexpr float WINDOW_VIGNETTE_AMOUNT = 0.55f;
static constexpr float COMMITTED_VIGNETTE_AMOUNT = 0.7f;
static constexpr float RUSH_VIGNETTE_AMOUNT = 0.7f;
static constexpr float DASH_VIGNETTE_BOOST = 0.25f;
static constexpr float DASH_SPEED = 2.5f;
static constexpr float URGENT_FRACTION = 0.45f;
static constexpr float FIRST_PERSON_HIT_FLASH_ALPHA = 0.25f;

enum class FlurryPhase {
    NONE,
    WINDOW,
    COMMITTED,
    RUSH,
};

static std::atomic<FlurryClock::rep> s_swingAt = 0;

static std::mutex s_vignetteMutex;
static Game::Vignette s_vignette = { 0.0f, WINDOW_VIGNETTE_COLOR };

static float ReadGuestFloat(uint32_t addr) {
    return Guest::Get<float>(addr).getLE();
}

static uint32_t ReadGuestU32(uint32_t addr) {
    return Guest::Get<uint32_t>(addr).getLE();
}

static void ClearSwing() {
    s_swingAt = 0;
}

// r3 = player, returns whether a VR swing counts as the attack trigger
static void hook_FlurryRushSwingInput(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;
    const uint32_t player = hCPU->gpr[3];
    hCPU->gpr[3] = 0;
    if (player == 0 || !GameState::IsFirstPerson() || Events::IsActive() || ReadGuestFloat(player + PLAYER_SLOW_TIMER) <= 0.0f)
        return;
    const FlurryClock::rep swingAt = s_swingAt.exchange(0);
    if (swingAt != 0 && FlurryClock::now() - FlurryClock::time_point(FlurryClock::duration(swingAt)) < SWING_INPUT_BUFFER) {
        hCPU->gpr[3] = 1;
        Log::print<CONTROLS>("[FlurryRush] swing used as attack input, hit {}", ReadGuestU32(player + PLAYER_RUSH_HITS));
    }
}

// f11 = alpha of a Hit_* emitter set during the rush, which goes off right at the head in first person
static void hook_FlurryRushHitFlashAlpha(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;
    if (GameState::IsFirstPerson())
        hCPU->fpr[11].fp0 *= FIRST_PERSON_HIT_FLASH_ALPHA;
}

void FlurryRush::RegisterHooks() {
    CemuHost::RegisterHook("hook_FlurryRushSwingInput", &hook_FlurryRushSwingInput);
    CemuHost::RegisterHook("hook_FlurryRushHitFlashAlpha", &hook_FlurryRushHitFlashAlpha);
}

Game::Vignette FlurryRush::GetVignette() {
    std::scoped_lock lock(s_vignetteMutex);
    return s_vignette;
}

static void PublishVignette(float amount, const glm::fvec3& color) {
    std::scoped_lock lock(s_vignetteMutex);
    s_vignette = { amount, color };
}

static FlurryPhase ReadPhase(uint32_t player, float& timer) {
    timer = ReadGuestFloat(player + PLAYER_SLOW_TIMER);
    const uint32_t slowFlags = ReadGuestU32(player + PLAYER_SLOW_FLAGS);
    const uint32_t attackFlags = ReadGuestU32(player + PLAYER_ATTACK_FLAGS);
    if ((attackFlags & ATTACK_FLAG_CUT_AFTER_JUST) != 0 && timer > 0.0f)
        return FlurryPhase::RUSH;
    if ((slowFlags & SLOW_FLAG_JUST_AVOID) == 0 || timer <= 0.0f)
        return FlurryPhase::NONE;
    if ((slowFlags & SLOW_FLAG_RUSH_QUEUED) != 0)
        return FlurryPhase::COMMITTED;
    if (timer >= JUST_AVOID_HOLD_TIMER)
        return FlurryPhase::WINDOW;
    return FlurryPhase::NONE;
}

static void PlayWindowHaptics() {
    for (int hand = 0; hand < 2; hand++) {
        Haptics::Play({ false, hand, RumbleType::Falling, 0.0f, false, 0.3, 0.4f, 0.7f });
    }
}

void FlurryRush::OnGameFrame() {
    static FlurryPhase s_lastPhase = FlurryPhase::NONE;
    static FlurryClock::time_point s_lastFrameAt = FlurryClock::now();
    static bool s_wasSwinging = false;
    static float s_hangStart = 0.0f;
    static bool s_hangEnded = false;
    static float s_rushTimerStart = 0.0f;
    static glm::fvec3 s_lastPos = {};
    static float s_horizontalSpeed = 0.0f;
    static float s_smoothedAmount = 0.0f;
    static float s_flickerPhase = 0.0f;

    const FlurryClock::time_point now = FlurryClock::now();
    const float dt = std::clamp(std::chrono::duration<float>(now - s_lastFrameAt).count(), 0.0f, 0.1f);
    s_lastFrameAt = now;

    const uint32_t player = Player::GetAddress();
    const uint32_t mtx = Player::GetMtxAddress();
    if (player == 0 || mtx == 0 || !GameState::IsFirstPerson() || Events::IsActive()) {
        ClearSwing();
        s_lastPhase = FlurryPhase::NONE;
        s_smoothedAmount = 0.0f;
        PublishVignette(0.0f, WINDOW_VIGNETTE_COLOR);
        return;
    }

    float timer = 0.0f;
    const FlurryPhase phase = ReadPhase(player, timer);
    const glm::fvec3 pos = Guest::Get<BEMatrix34>(mtx).getPos().getLE();

    const bool hanging = (ReadGuestU32(player + PLAYER_SLOW_FLAGS) & SLOW_FLAG_FORCE_SLOW_PLAYER) != 0;
    const float hangTimer = ReadGuestFloat(player + PLAYER_HANG_TIMER);
    if (phase == FlurryPhase::WINDOW && s_lastPhase == FlurryPhase::NONE) {
        s_hangStart = 0.0f;
        s_hangEnded = false;
        PlayWindowHaptics();
        Log::print<CONTROLS>("[FlurryRush] perfect dodge window open");
    }
    if (hanging)
        s_hangStart = std::max(s_hangStart, hangTimer);
    else if (s_hangStart > 0.0f)
        s_hangEnded = true;
    if (phase == FlurryPhase::COMMITTED && hanging && hangTimer > COMMITTED_HANG_FRAMES)
        Guest::Set<float>(player + PLAYER_HANG_TIMER, COMMITTED_HANG_FRAMES);
    if (phase == FlurryPhase::NONE && s_lastPhase == FlurryPhase::WINDOW)
        Log::print<CONTROLS>("[FlurryRush] window closed without a swing");
    if (phase == FlurryPhase::NONE && s_lastPhase == FlurryPhase::RUSH)
        Log::print<CONTROLS>("[FlurryRush] rush ended after {} hits", ReadGuestU32(player + PLAYER_RUSH_HITS));
    if (phase == FlurryPhase::RUSH && s_lastPhase != FlurryPhase::RUSH) {
        Log::print<CONTROLS>("[FlurryRush] rush started");
        s_rushTimerStart = timer;
        ClearSwing();
    }
    if (phase == FlurryPhase::COMMITTED || phase == FlurryPhase::NONE)
        ClearSwing();
    s_rushTimerStart = std::max(s_rushTimerStart, timer);

    const bool swinging = Weapons::GetMotionAnalyser(0).IsAttacking() || Weapons::GetMotionAnalyser(1).IsAttacking();
    if (swinging && !s_wasSwinging && (phase == FlurryPhase::WINDOW || (phase == FlurryPhase::RUSH && timer > RUSH_LAST_CUT_TIMER)))
        s_swingAt = now.time_since_epoch().count();
    s_wasSwinging = swinging;

    const glm::fvec2 horizontalDelta = { pos.x - s_lastPos.x, pos.z - s_lastPos.z };
    s_lastPos = pos;
    if (dt > 0.0f) {
        const float speed = std::min(glm::length(horizontalDelta) / dt, 20.0f);
        s_horizontalSpeed += (speed - s_horizontalSpeed) * (1.0f - std::exp(-12.0f * dt));
    }

    float targetAmount = 0.0f;
    float remaining = 1.0f;
    glm::fvec3 color = RUSH_VIGNETTE_COLOR;
    if (phase == FlurryPhase::WINDOW) {
        targetAmount = WINDOW_VIGNETTE_AMOUNT;
        color = WINDOW_VIGNETTE_COLOR;
        if (hanging && s_hangStart > 0.0f)
            remaining = std::clamp(hangTimer / s_hangStart, 0.0f, 1.0f);
        else if (s_hangEnded)
            remaining = 0.0f;
    }
    else if (phase == FlurryPhase::COMMITTED) {
        targetAmount = COMMITTED_VIGNETTE_AMOUNT;
    }
    else if (phase == FlurryPhase::RUSH) {
        targetAmount = RUSH_VIGNETTE_AMOUNT;
        const float rushLength = s_rushTimerStart - RUSH_LAST_CUT_TIMER;
        if (rushLength > 0.0f)
            remaining = std::clamp((timer - RUSH_LAST_CUT_TIMER) / rushLength, 0.0f, 1.0f);
        if (timer <= RUSH_LAST_CUT_TIMER)
            targetAmount = 0.0f;
    }
    if (targetAmount > 0.0f && s_horizontalSpeed > DASH_SPEED)
        targetAmount = std::min(targetAmount + DASH_VIGNETTE_BOOST, 1.0f);

    const float fadeRate = targetAmount > s_smoothedAmount ? 10.0f : 4.0f;
    s_smoothedAmount += (targetAmount - s_smoothedAmount) * (1.0f - std::exp(-fadeRate * dt));

    const float urgency = std::clamp(1.0f - remaining / URGENT_FRACTION, 0.0f, 1.0f);
    s_flickerPhase = std::fmod(s_flickerPhase + glm::two_pi<float>() * glm::mix(2.5f, 9.0f, urgency) * dt, glm::two_pi<float>());
    const float pulse = 1.0f - urgency * 0.6f * (0.5f + 0.5f * std::cos(s_flickerPhase));

    PublishVignette(s_smoothedAmount * pulse, color);
    s_lastPhase = phase;
}
