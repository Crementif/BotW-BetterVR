#pragma once

#include "game/game.h"

namespace GuideImages {
    enum Id : uint8_t {
        None,
        Sword,
        Bow,
        Shield,
        Throw,
        Horse,
        RemoteBomb,
        Magnesis,
        Stasis,
        Cryonis,
        Paraglider,
        Slate,
        EquippedWeapon,
        EquippedBow,
        EquippedArrow,
        EquippedShield,
        Whistle,
        StackedWeapon1,
        StackedWeapon2,
        StackedBow1,
        StackedBow2,
        StackedArrow1,
        StackedArrow2,
        StackedShield1,
        StackedShield2,
        Count
    };

    void RegisterHooks();
    // indexed by Id, empty until the game has handed over its files and they're decoded
    std::optional<std::vector<Game::GuideImage>> GetDecoded();
    Game::GuideEquipped GetEquipped();
}
