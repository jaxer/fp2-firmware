#ifdef FP2_RADAR_PERSON_MODEL_FILE
    .section .rodata.fp2_radar_person_model, "a", %progbits
    .balign 4
    .global fp2_radar_person_model
    .type fp2_radar_person_model, %object
fp2_radar_person_model:
    .incbin FP2_RADAR_PERSON_MODEL_FILE
    .size fp2_radar_person_model, . - fp2_radar_person_model
    .if . - fp2_radar_person_model != 43500
    .error "Unexpected FP2 AI person model length"
    .endif
#endif
