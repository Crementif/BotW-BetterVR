[BetterVR_ImproveGUI_V208]
moduleMatches = 0x6267BFD0

.origin = codecave


; the game normally draws most of the UI on top of the 3D color buffer
; the VR mod uses the alpha channel of the 2D UI as a mask to present a transparent version of the HUD on top of the 3D framebuffer
; this patch basically fixes a few elements not using the right blending options
; for example, the minimap, dialogue boxes and various other things to overwrite the alpha of previously rendered 2D elements
; which cause gaps inside the image that's shown in VR
hook_FixUIBlending:
stwu r1, -0x10(r1)
mflr r0
stw r0, 0x14(r1)
stw r3, 0xC(r1)
stw r4, 0x8(r1)

bl import.coreinit.hook_FixUIBlending

bl import.gx2.GX2SetBlendControl

lwz r4, 0x8(r1)
lwz r3, 0xC(r1)
lwz r0, 0x14(r1)
addi r1, r1, 0x10
mtlr r0
blr

0x03C58BF8 = bla hook_FixUIBlending
0x03C58CC0 = bla hook_FixUIBlending
0x03C58D68 = bla hook_FixUIBlending

; hook for Screen::createNewScreen to track when certain screens are created

ENABLED_SCREEN_STACK_OFFSET = 0x04

createNewScreenHook:
mflr r0
stwu r1, -0x0C(r1)
stw r0, 0x10(r1)

cmpwi r5, 0x63

bl import.coreinit.hook_CreateNewScreen

exit_createNewScreenHook:
lwz r0, 0x10(r1)
mtlr r0
addi r1, r1, 0x0C
blr

0x0305EAF8 = bla createNewScreenHook

; sead::Projection::cameraPosToScreenPos, so name labels and markers line up with the floating HUD panel
0x030C1134 = ba import.coreinit.hook_PlaceScreenMarker

; the bow reticle (Pa_ArrowPointer_00) is hidden, the arrow count is drawn next to the bow hand instead
filterHudPane:
lbz r11, 0x44(r30)
lwz r12, 0x80(r30) ; pane name
lis r0, 0x5061
ori r0, r0, 0x5F41 ; "Pa_A"
cmpw r12, r0
bne checkQuickMenuBackdrop
lwz r12, 0x84(r30)
lis r0, 0x7272
ori r0, r0, 0x6F77 ; "rrow"
cmpw r12, r0
bnelr
lwz r12, 0x88(r30)
lis r0, 0x506F
ori r0, r0, 0x696E ; "Poin"
cmpw r12, r0
bnelr
li r11, 0
blr

; HoldShortCutBg animates both screen copies past the pause itself. They sample the cleared HUD and flash black.
; Hide just MainShortCut_00's P_Capture_00 and P_Capture_01, leaving the gradient and captured item name alone.
checkQuickMenuBackdrop:
lis r0, 0x505F
ori r0, r0, 0x4361 ; "P_Ca"
cmpw r12, r0
bnelr
lwz r12, 0x84(r30)
lis r0, 0x7074
ori r0, r0, 0x7572 ; "ptur"
cmpw r12, r0
bnelr
lwz r12, 0x88(r30)
lis r0, 0x654D
ori r0, r0, 0x6173 ; "eMas"
cmpw r12, r0
beq checkQuickMenuMask
rlwinm r12, r12, 0, 0, 30
lis r0, 0x655F
ori r0, r0, 0x3030 ; "e_00" or "e_01"
cmpw r12, r0
bnelr
lbz r12, 0x8C(r30)
cmpwi r12, 0
bnelr

; Shops and the keyboard reuse those names. Only the shortcut layout starts with N_CaptureBG_00 and ends with N_All_00.
lwz r12, 0xC(r30) ; parent
cmpwi r12, 0
beqlr
lwz r12, 0x14(r12) ; first child
lwz r12, 0x88(r12)
lis r0, 0x6542
ori r0, r0, 0x475F ; "eBG_"
cmpw r12, r0
bnelr
lwz r12, 0xC(r30)
lwz r12, 0x18(r12) ; last child
lwz r12, 0x80(r12)
lis r0, 0x4E5F
ori r0, r0, 0x416C ; "N_Al"
cmpw r12, r0
bnelr
li r11, 0
blr

; The two edge masks also sample the cleared backdrop and leave black bars beside the icons.
checkQuickMenuMask:
lwz r12, 0x8C(r30)
rlwinm r12, r12, 0, 0, 30
lis r0, 0x6B5F
ori r0, r0, 0x3030 ; "k_00" or "k_01"
cmpw r12, r0
bnelr
lwz r12, 0xC(r30)
cmpwi r12, 0
beqlr
lwz r12, 0x80(r12)
lis r0, 0x4E5F
ori r0, r0, 0x4375 ; "N_Cu"
cmpw r12, r0
bnelr
lwz r12, 0xC(r30)
lwz r12, 0x84(r12)
lis r0, 0x745F
ori r0, r0, 0x3031 ; "t_01"
cmpw r12, r0
bnelr
li r11, 0
blr

0x03C4AB24 = bla filterHudPane ; nw::lyt::Pane::Draw, clearing the visible bit skips the pane and its children

; With no 3D pass BotW draws each new shortcut row over the last desktop mirror. Keep the scene pass and
; its transparent HUD clear during the quick menu only. The inventory and map still pause the world.
keepQuickMenuWorld:
li r4, 0
lis r12, 0x1053
lwz r12, -0x6944(r12) ; Root38 active pause reasons, the menu's own bit may not be set yet
cmpwi r12, 0
beq checkQuickMenuWorld
cmpwi r12, 4
bnelr
b checkQuickMenuWorld

keepQuickMenuModels:
subfe r4, r9, r8
lis r12, 0x1053
lwz r12, -0x6944(r12)
cmpwi r12, 4 ; only the quick menu's pause, never during a world reset
bnelr

checkQuickMenuWorld:
lis r12, gVRSharedMemory@ha
addi r12, r12, gVRSharedMemory@l
lwz r12, 0x10C(r12) ; VRSharedMemory::vrActive
cmpwi r12, 1
bnelr
lis r12, 0x1047
lwz r12, -0x4228(r12) ; uiManager::sInstance
cmpwi r12, 0
beqlr
addis r12, r12, 4
lwz r12, 0x800(r12) ; open menu
cmpwi r12, 3
bnelr
li r4, 1
blr

0x03055FF8 = bla keepQuickMenuWorld ; uiManager, leave the 3D layer enabled
0x03A12F34 = bla keepQuickMenuModels ; gsys::SystemTask::preCalc_, reuse the paused models
