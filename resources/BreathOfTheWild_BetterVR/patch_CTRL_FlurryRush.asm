[BetterVR_FlurryRush_V208]
moduleMatches = 0x6267BFD0

.origin = codecave

0x02D353E0 = Player__isTrigAttack:

; r3 = player
isTrigAttackOrSwing:
mflr r0
stwu r1, -0x10(r1)
stw r0, 0x14(r1)
stw r3, 0x08(r1)

bl Player__isTrigAttack
cmpwi r3, 0
bne exitIsTrigAttackOrSwing

lwz r3, 0x08(r1)
bla import.coreinit.hook_FlurryRushSwingInput

exitIsTrigAttackOrSwing:
lwz r0, 0x14(r1)
mtlr r0
addi r1, r1, 0x10
blr

; PlayerBackJump::calc and PlayerSideStep::calc: the always-false alternate attack input after isTrigAttack
0x02C62970 = bla import.coreinit.hook_FlurryRushSwingInput
0x02CD0CB4 = bla import.coreinit.hook_FlurryRushSwingInput

; PlayerCutAfterJust::calc: next cut and buffered cut
0x02C6BA9C = bla isTrigAttackOrSwing
0x02C6BD44 = bla isTrigAttackOrSwing

; r31 = emitter set, f11 = alpha xlink is about to store
dimFlurryRushHitFlash:
lis r12, 0x1046
lwz r12, 0x3F38(r12)
cmpwi r12, 0
beq storeHitFlashAlpha
lwz r12, 48(r12)
cmpwi r12, 0
beq storeHitFlashAlpha
lwz r12, 0x8E0(r12)
andis. r12, r12, 0x0800
beq storeHitFlashAlpha
lwz r12, 392(r31)
cmpwi r12, 0
beq storeHitFlashAlpha
lwz r12, 0x08(r12)
lwz r12, 0x30(r12)
lis r11, 0x4869
ori r11, r11, 0x745F
cmpw r12, r11
bne storeHitFlashAlpha
mflr r12
bla import.coreinit.hook_FlurryRushHitFlashAlpha
mtlr r12
storeHitFlashAlpha:
stfs f11, 0xCC(r31)
blr

; xlink2 effect color update: the alpha store into the emitter set
0x03B82D34 = bla dimFlurryRushHitFlash
