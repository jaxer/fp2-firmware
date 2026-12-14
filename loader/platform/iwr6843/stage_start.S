.syntax unified
.cpu cortex-r4f
.arm

.section .vectors, "ax", %progbits
    b fp2_radar_stage_reset
    .rept 7
    b .Lhalt
    .endr
    .space 28, 0

.section .startup, "ax", %progbits
.balign 4
.global fp2_radar_stage_reset
.type fp2_radar_stage_reset, %function
fp2_radar_stage_reset:
    cpsid if, #0x13
    mov r0, #0
    bl fp2_mss_configure_mpu
    ldr sp, =__stack_top
    ldr r0, =__stage_load
    ldr r1, =__stage_start
    ldr r2, =__stage_end
.Lrelocate:
    cmp r1, r2
    ldrlo r3, [r0], #4
    strlo r3, [r1], #4
    blo .Lrelocate
    dsb sy
    mov r0, #0
    mcr p15, 0, r0, c7, c5, 0
    isb
    ldr r0, =fp2_radar_stage_main
    bx r0
.size fp2_radar_stage_reset, .-fp2_radar_stage_reset

.Lhalt:
    cpsid if
    wfi
    b .Lhalt
.ltorg
    .balign 8
