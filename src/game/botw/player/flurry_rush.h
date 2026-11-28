#pragma once

#include "game/game.h"

namespace FlurryRush {
    void OnGameFrame();
    void RegisterHooks();
    Game::Vignette GetVignette();
}
