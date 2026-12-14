    .section .vectors,"ax",@progbits
    .balign 32
    .global fp2_dss_vectors
fp2_dss_vectors:
    b       .S2 fp2_dss_reset
    nop     5
    .space  24
    .rept   15
    b       .S2 fp2_dss_halt
    nop     5
    .space  24
    .endr

    .section .startup,"ax",@progbits
    .balign 32
    .global fp2_dss_reset
    .type fp2_dss_reset,@function
fp2_dss_reset:
    mvk     .S2 0,B0
    mvc     .S2 B0,IER
    mvc     .S2 B0,CSR
    mvc     .S2 B0,FADCR
    mvc     .S2 B0,FMCR
    mvkl    .S2 fp2_dss_vectors,B0
    mvkh    .S2 fp2_dss_vectors,B0
    mvc     .S2 B0,ISTP
    mvkl    .S2 __dss_stack_top,B15
    mvkh    .S2 __dss_stack_top,B15

    mvkl    .S1 __dss_bss_start,A4
    mvkh    .S1 __dss_bss_start,A4
    mvkl    .S1 __dss_bss_end,A6
    mvkh    .S1 __dss_bss_end,A6
    mvk     .S1 0,A0
    cmpltu  .L1 A4,A6,A1
    [!A1] b .S1 .Lbss_done
    nop     5
.Lclear:
    stw     .D1T1 A0,*A4++[1]
    cmpltu  .L1 A4,A6,A1
    [A1] b  .S1 .Lclear
    nop     5
.Lbss_done:
    mvkl    .S2 fp2_dss_halt,B3
    mvkh    .S2 fp2_dss_halt,B3
    b       .S2 fp2_dss_main
    nop     5

    .global fp2_dss_halt
fp2_dss_halt:
    b       .S2 fp2_dss_halt
    nop     5
    .size fp2_dss_reset, .-fp2_dss_reset
