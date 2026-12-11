#pragma once

#include "game/game.h"

namespace Controls {
    void RegisterHooks();
    Game::Guide GetGuide();
    Game::GuideLive GetGuideLive();

    enum class StowedItem : uint8_t {
        Bow,
        Slate,
        Shield,
        Count
    };
    bool IsReachingFor(StowedItem item);
}
