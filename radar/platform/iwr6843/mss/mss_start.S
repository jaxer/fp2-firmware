.syntax unified
.cpu cortex-r4f
.fpu vfpv3-d16
.arm

.section .vectors, "ax", %progbits
.global fp2_mss_vectors
fp2_mss_vectors:
    b fp2_mss_reset
    b fp2_mss_halt
    b fp2_mss_halt
    b fp2_mss_halt
    b fp2_mss_halt
    b fp2_mss_halt
    b fp2_mss_halt
    b fp2_mss_halt
    .space 28, 0

.section .startup, "ax", %progbits
.balign 4
.global fp2_mss_reset
.type fp2_mss_reset, %function
fp2_mss_reset:
    cpsid if, #0x13
    mov r0, #1
    bl fp2_mss_configure_mpu
    ldr sp, =__stack_top

    mrc p15, 0, r0, c1, c0, 2
    orr r0, r0, #0x00f00000
    mcr p15, 0, r0, c1, c0, 2
    isb
    mov r0, #0x40000000
    vmsr fpexc, r0
    mov r0, #0
    vmsr fpscr, r0

    ldr r0, =__data_load
    ldr r1, =__data_start
    ldr r2, =__data_end
.Lcopy_data:
    cmp r1, r2
    ldrlo r3, [r0], #4
    strlo r3, [r1], #4
    blo .Lcopy_data

    ldr r1, =__bss_start
    ldr r2, =__bss_end
    mov r0, #0
.Lclear_bss:
    cmp r1, r2
    strlo r0, [r1], #4
    blo .Lclear_bss

    bl fp2_mss_main
    b fp2_mss_halt
.size fp2_mss_reset, .-fp2_mss_reset

.global fp2_mss_halt
.type fp2_mss_halt, %function
fp2_mss_halt:
    cpsid if
.Lhalt:
    wfi
    b .Lhalt
.size fp2_mss_halt, .-fp2_mss_halt
.ltorg
