[BetterVR_ShieldParry_V208]
moduleMatches = 0x6267BFD0

.origin = codecave

; PlayerGuardJust::calc checks the GuardJust animation's parry event (track 14) with ASList::x: r3 = 1 on the frame it starts or ends
parryWindowStartCheck:
mflr r0
stwu r1, -0x10(r1)
stw r0, 0x14(r1)

lis r12, 0x0370
ori r12, r12, 0xF324
mtctr r12
bctrl

li r5, 0
bla import.coreinit.hook_DelayParryWindowEnd

lwz r0, 0x14(r1)
mtlr r0
addi r1, r1, 0x10
blr

parryWindowEndCheck:
mflr r0
stwu r1, -0x10(r1)
stw r0, 0x14(r1)

lis r12, 0x0370
ori r12, r12, 0xF324
mtctr r12
bctrl

li r5, 1
bla import.coreinit.hook_DelayParryWindowEnd

lwz r0, 0x14(r1)
mtlr r0
addi r1, r1, 0x10
blr

0x02C93E50 = bla parryWindowStartCheck
0x02C93EBC = bla parryWindowEndCheck
