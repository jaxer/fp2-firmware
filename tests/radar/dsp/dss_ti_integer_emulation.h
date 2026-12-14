/* Host emulation of the integer instructions used by the tuned kernels.
   This checks bit arithmetic, not C674x scheduling or cycle timing. */
#ifndef FP2_TEST_TI_INTEGER_EMULATION_H
#define FP2_TEST_TI_INTEGER_EMULATION_H
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <limits.h>
typedef struct __attribute__((packed, may_alias)) { uint32_t word; } TestWord;
typedef struct __attribute__((packed, may_alias)) { uint64_t word; } TestDoubleword;
#define _mem4(p) (((TestWord *)(p))->word)
#define _mem4_const(p) (((const TestWord *)(p))->word)
#define _amem4_const(p) _mem4_const(p)
#define _mem8(p) (((TestDoubleword *)(p))->word)
#define _mem8_const(p) (((const TestDoubleword *)(p))->word)
#define _amem8(p) _mem8(p)
#define _amem8_const(p) _mem8_const(p)
#define _nassert(x) ((void)(x))
static inline int _smpy32(int a,int b) {
    int64_t p=(int64_t)a*b;
    return p==(INT64_C(1)<<62)?INT32_MAX:(int32_t)(p>>31);
}
static inline int32_t test_mpyir(int16_t a,int32_t b) {
    int64_t p=(int64_t)a*b+16384;
    return p>=(INT64_C(1)<<46)?INT32_MAX:(int32_t)(p>>15);
}
static inline long long _mpy2ir(unsigned a,int b) {
    return (long long)((uint64_t)(uint32_t)test_mpyir((int16_t)(a>>16),b)<<32 |
                       (uint32_t)test_mpyir((int16_t)a,b));
}
static inline unsigned _loll(long long a) { return (unsigned)a; }
static inline int _hill(long long a) { return (int)(a>>32); }
static inline long long _itoll(unsigned hi,unsigned lo) { return (long long)((uint64_t)hi<<32|lo); }
static inline unsigned _bitr(unsigned a) {
    unsigned b=0;
    for(unsigned i=0;i<32;++i){b=b<<1|(a&1);a>>=1;}
    return b;
}
static inline int test_sat16(int v) { return v>INT16_MAX?INT16_MAX:v<INT16_MIN?INT16_MIN:v; }
static inline int _sadd2(unsigned a,unsigned b) {
    return (int)((uint32_t)(uint16_t)test_sat16((int16_t)a+(int16_t)b) |
                 (uint32_t)(uint16_t)test_sat16((int16_t)(a>>16)+(int16_t)(b>>16))<<16);
}
static inline int _ssub2(unsigned a,unsigned b) {
    return (int)((uint32_t)(uint16_t)test_sat16((int16_t)a-(int16_t)b) |
                 (uint32_t)(uint16_t)test_sat16((int16_t)(a>>16)-(int16_t)(b>>16))<<16);
}
static inline unsigned _pack2(int hi,int lo) { return (uint32_t)(uint16_t)hi<<16 | (uint16_t)lo; }
static inline int _spint(float x) {
    int n=(int)x; float f=x-(float)n;
    return fabsf(f)>.5f || (fabsf(f)==.5f && n%2) ? n+(f>0?1:-1) : n;
}
#endif
