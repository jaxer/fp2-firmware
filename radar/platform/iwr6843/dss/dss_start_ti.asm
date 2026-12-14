; Reset entry and vector table of the FP2 DSS image for the TI C6000 assembler.
; It mirrors dss_start.S, which serves the GNU toolchain.
        .global fp2_dss_reset
        .global fp2_dss_halt
        .global fp2_dss_main
        .global __TI_STATIC_BASE
        .global __dss_zero_start
        .global __dss_zero_end

        .sect ".vectors"
        .nocmp
        .align 32
fp2_dss_vectors:
        B       fp2_dss_reset
        NOP     5
        .space  24
        .loop   15
        B       fp2_dss_halt
        NOP     5
        .space  24
        .endloop

        .sect ".text:startup"
        .nocmp
        .align 32
fp2_dss_reset:
        MVK     0,B0
        MVC     B0,IER
        MVC     B0,CSR
        MVC     B0,FADCR
        MVC     B0,FMCR
        MVKL    fp2_dss_vectors,B0
        MVKH    fp2_dss_vectors,B0
        MVC     B0,ISTP
        MVKL    0x0081fff8,B15
        MVKH    0x0081fff8,B15
        MVKL    __TI_STATIC_BASE,B14
        MVKH    __TI_STATIC_BASE,B14
        MVKL    __dss_zero_start,A4
        MVKH    __dss_zero_start,A4
        MVKL    __dss_zero_end,A6
        MVKH    __dss_zero_end,A6
        MVK     0,A0
        CMPLTU  A4,A6,A1
        [!A1] B bss_done
        NOP     5
clear:
        STW     A0,*A4++[1]
        CMPLTU  A4,A6,A1
        [A1] B  clear
        NOP     5
bss_done:
        MVKL    fp2_dss_halt,B3
        MVKH    fp2_dss_halt,B3
        B       fp2_dss_main
        NOP     5
fp2_dss_halt:
        B       fp2_dss_halt
        NOP     5
