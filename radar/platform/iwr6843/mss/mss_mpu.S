.syntax unified
.cpu cortex-r4f
.arm

.section .startup, "ax", %progbits
.balign 4
// Reset entry calls with r0=0 for the loader or r0=1 for the privileged
// application background map. This routine runs before stack initialization
// and clobbers r0-r7 and r12. The NOR writer needs a non-cacheable burst.
.global fp2_mss_configure_mpu
.type fp2_mss_configure_mpu, %function
fp2_mss_configure_mpu:
    mov r12, r0
    mrc p15, 0, r0, c0, c0, 4
    ubfx r0, r0, #8, #8
    cmp r0, #(.Lregions_end - .Lregions) / 12
    blo .Lunsupported_mpu
    mrc p15, 0, r1, c1, c0, 0
    bic r1, r1, #1
    bic r1, r1, #(1 << 17)
    dsb sy
    mcr p15, 0, r1, c1, c0, 0
    isb
    mov r2, #0
.Lclear_region:
    subs r0, r0, #1
    mcr p15, 0, r0, c6, c2, 0
    mcr p15, 0, r2, c6, c1, 2
    bne .Lclear_region

    adr r3, .Lregions
    adr r7, .Lregions_end
.Lset_region:
    ldmia r3!, {r4-r6}
    mcr p15, 0, r0, c6, c2, 0
    mcr p15, 0, r4, c6, c1, 0
    mcr p15, 0, r5, c6, c1, 4
    mcr p15, 0, r6, c6, c1, 2
    add r0, r0, #1
    cmp r3, r7
    blo .Lset_region
    orr r1, r1, r12, lsl #17
    orr r1, r1, #1
    dsb sy
    mcr p15, 0, r1, c1, c0, 0
    isb
    bx lr
.Lunsupported_mpu:
    wfi
    b .Lunsupported_mpu
.size fp2_mss_configure_mpu, .-fp2_mss_configure_mpu

.equ NORMAL_RAM, 0x308
.equ NONCACHEABLE_DATA, NORMAL_RAM | 0x1000
.equ STRONGLY_ORDERED_REGISTERS, 0x1300
.macro region base, attributes, size_bits
    .word \base, \attributes, ((\size_bits - 1) << 1) | 1
.endm
.Lregions:
#ifdef FP2_RADAR_CAPTURE
    region 0x00000000, NORMAL_RAM, 19                 // fixed 512 KiB TCMA, staging included
#else
    region 0x00000000, NORMAL_RAM, 18                 // product code map
#endif
    region 0x08000000, NORMAL_RAM, 18                 // TCMB (192 KiB populated)
    region 0x40000000, NONCACHEABLE_DATA, 20          // BSS image RAM
    region 0x57000000, NONCACHEABLE_DATA, 24          // DSS L2 aliases
    region 0x51000000, NONCACHEABLE_DATA, 21          // DSS L3 alias
    region 0xc0000000, NONCACHEABLE_DATA, 23          // mapped NOR
    region 0xc0800000, STRONGLY_ORDERED_REGISTERS, 7   // QSPI controller
    region 0xff000000, STRONGLY_ORDERED_REGISTERS, 24  // SCI, pads, RTI, reset
.Lregions_end:
    .balign 8
