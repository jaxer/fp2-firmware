/* The boot stage publishes this receipt before the MSS-only reset. */
__fp2_boot_receipt = ORIGIN(TCMB) + LENGTH(TCMB) - 16;
__stack_top = __fp2_boot_receipt;
