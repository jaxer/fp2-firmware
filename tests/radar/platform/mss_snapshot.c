#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include "mss_scia.h"
#if defined(FP2_RADAR_SLEEP_APP)
uint32_t fp2_mss_sleep_uart_rx_bytes;
uint32_t fp2_mss_sleep_uart_rx_errors;
uint32_t fp2_mss_sleep_uart_last_errors;
uint32_t fp2_mss_sleep_control_ms,fp2_mss_sleep_control_acks;
uint32_t fp2_mss_sleep_control_mask,fp2_mss_sleep_control_last;
#endif
void fp2_mss_scia_queue(void *uart, const uint8_t *frame, size_t size) {
    (void)uart; (void)frame; (void)size;
}
#include "mss_bench.h"
int main(void) {
    Fp2MssSciA uart={0};
    assert(fp2_mss_bench_room(&uart,44));
    uart.tx_write=FP2_SCIA_TX_BYTES-8;
    assert(!fp2_mss_bench_room(&uart,1));
    uart.tx_read=100;uart.tx_write=90;
    assert(!fp2_mss_bench_room(&uart,1));
    uart.tx_read=100;uart.tx_write=110;
    assert(fp2_mss_bench_room(&uart,44));
    uint32_t source[FP2_BENCH_WORDS] = {0}, out[FP2_BENCH_WORDS] = {0};
    (void)fp2_mss_bench_report; // Test the snapshot port, never the MMIO wrapper.
#if defined(FP2_RADAR_SLEEP_APP)
    assert(FP2_RADAR_BENCH_EXPECTED_MAGIC == UINT32_C(0x42540901));
#elif defined(FP2_RADAR_FALL_APP)
    assert(FP2_RADAR_BENCH_EXPECTED_MAGIC == UINT32_C(0x42540801));
#else
    assert(FP2_RADAR_BENCH_EXPECTED_MAGIC == UINT32_C(0x42540101));
#endif
    source[FP2_BENCH_MAGIC] = FP2_RADAR_BENCH_EXPECTED_MAGIC;
    source[FP2_BENCH_TOTAL] = 123456;
    assert(fp2_mss_bench_snapshot(source,out));
    assert(memcmp(source,out,sizeof(out)) == 0);
    source[FP2_BENCH_SEQUENCE] = 1;
    assert(!fp2_mss_bench_snapshot(source,out));
    source[FP2_BENCH_SEQUENCE] = 2;
    source[FP2_BENCH_MAGIC] ^= UINT32_C(0x100);
    assert(!fp2_mss_bench_snapshot(source,out));
    source[FP2_BENCH_MAGIC] = FP2_RADAR_BENCH_EXPECTED_MAGIC;
    assert(fp2_mss_bench_snapshot(source,out));
    return 0;
}
