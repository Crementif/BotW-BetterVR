[BetterVR_EftShaders_V208]
moduleMatches = 0x6267BFD0

.origin = codecave

replaceParticleShader:
mflr r0
stwu r1, -0x10(r1)
stw r0, 0x14(r1)
stw r3, 0x08(r1)

mr r3, r31
bl import.coreinit.hook_ReplaceParticleShader

lwz r3, 0x08(r1)
lwz r0, 0x14(r1)
mtlr r0
addi r1, r1, 0x10
li r0, 1
blr

0x03B649D0 = bla replaceParticleShader
