    .section .rodata
    .balign 16
    .global bettervr_particle_shaders_begin
    .global bettervr_particle_shaders_end
bettervr_particle_shaders_begin:
    .incbin BETTERVR_PARTICLE_SHADERS_PATH
bettervr_particle_shaders_end:
    .section .note.GNU-stack,"",%progbits
