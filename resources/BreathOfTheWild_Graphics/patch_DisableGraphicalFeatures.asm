[BetterVR_DisableGraphicalFeatures_V208]
moduleMatches = 0x6267BFD0

.origin = codecave

0x039CFA10 = gsys_ModelSceneFx_drawVolumeMask:
0x039A9D28 = gsys_ModelScene_SyncWithGPUMaybe:
0x039AB3BC = drawProcedural_afterVolumeMask:
0x039AB3D0 = drawProcedural_afterGpuSync:


; God-rays
; Expensive because the game does roughly 172 draw calls to create this effect, and Cemu's CPU overhead is high for draw calls.

0x039AB3B8 = bl (($qualityPreset >= 2) * gsys_ModelSceneFx_drawVolumeMask + ($qualityPreset < 2) * drawProcedural_afterVolumeMask)
0x039AB3CC = bl (($qualityPreset >= 2) * gsys_ModelScene_SyncWithGPUMaybe + ($qualityPreset < 2) * drawProcedural_afterGpuSync)


; Depth shadows (cloud shadows aren't really that costly, since it doesn't require more draw calls)
; Expensive because the game has to draw the cascaded shadow maps for the sun/moon light multiple times. These calls are pretty cheap, but plentiful enough to matter.
; Patches gsys::ModelSceneShadow::isDepthShadowEnabled to return false when the quality preset is 0

stub_skipDepthShadow:
li r9, 0
li r12, $qualityPreset
cmpwi r12, 0
beq depthShadow_ret

lwz r12, 4(r3)
lbz r10, 0x730(r12)
cmpwi r10, 0
beq depthShadow_ret
lbz r0, 0x490(r12)
cmpwi r0, 0
beq depthShadow_ret
li r9, 1

depthShadow_ret:
clrlwi r3, r9, 24
blr

0x039DDFC4 = ba stub_skipDepthShadow


; Shadow draw distance
; Scales how far the last shadow cascade reaches, the shaders push the shadow fade out by the same amount.

shadowDistanceScale:
.float $shadowFarEnd

custom_scaleLastCascadeFar:
lis r12, shadowDistanceScale@ha
lfs f2, shadowDistanceScale@l(r12)
fmuls f2, f0, f2
blr

0x03B0AA44 = bla custom_scaleLastCascadeFar

; end the first shadow cascade at 5 m instead of 2.1 m, scaled by the draw distance preset

shadowFirstSplit:
.float (5.0 * $shadowNearbyEnd)

custom_setFirstShadowSplit:
lwz r11, 0x1C8(r29)
cmpwi r11, 3
blt firstShadowSplit_ret
lwz r11, 0x238(r29)
lis r12, shadowFirstSplit@ha
lwz r12, shadowFirstSplit@l(r12)
stw r12, 4(r11)
firstShadowSplit_ret:
li r9, 3
blr

0x039E1254 = bla custom_setFirstShadowSplit
