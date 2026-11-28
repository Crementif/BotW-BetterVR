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
