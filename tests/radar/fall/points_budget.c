#include "dss_fall_points.h"
#include "dss_fall_static.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

size_t reference_points(const Fp2DssIq16 *,const Fp2DssFallDopplerCoefficients *,
                       const Fp2DssFallDetectionGrid *,const Fp2DssFallSteeringTables *,
                       Fp2DssFallPointScratch *,Fp2RadarPoint *,size_t);
static Fp2DssIq16 cube[FP2_DSS_FALL_STATIC_SAMPLES];
static Fp2DssFallDetectionGrid grid, prefix;
static Fp2DssFallSteeringTables steering;
static Fp2DssFallPointScratch reference_scratch,budgeted_scratch;
static Fp2DssFallDopplerCoefficients coefficients;
static Fp2RadarPoint expected_points[130],budgeted_points[130];
static uint32_t random_state=6843;
static uint32_t random_word(void) {
    random_state^=random_state<<13;random_state^=random_state>>17;random_state^=random_state<<5;
    return random_state;
}
static void keep_prefix(size_t limit) {
    prefix=grid;
    for(size_t range=3;range<77;++range)for(size_t bin=0;bin<64;++bin) {
        uint8_t *cell=&prefix.mask[range*64+bin];
        if(*cell) {if(limit) --limit;else *cell=0;}
    }
}
static void compare(size_t budget) {
    keep_prefix(budget);
    memset(expected_points,0xa5,sizeof(expected_points));memset(budgeted_points,0xa5,sizeof(budgeted_points));
    const size_t expected=reference_points(cube,&coefficients,&prefix,&steering,&reference_scratch,expected_points,130);
    size_t remaining=budget;
    const size_t got=fp2_dss_fall_points_bounded(cube,&coefficients,&grid,&steering,&budgeted_scratch,budgeted_points,130,&remaining);
    assert(got==expected);assert(memcmp(expected_points,budgeted_points,sizeof(expected_points))==0);
    assert(remaining<=budget);
}
int main(void) {
    assert(fp2_dss_fall_doppler_init(&coefficients));
    unsigned cases=0;
    // Real numerical kernels, seeded IQ16 extremes and the unbudgeted reference
    // dispatcher. This is an isolated host contract, never a live radar input.
    for(unsigned scene=0;scene<32;++scene) {
        for(size_t i=0;i<FP2_DSS_FALL_STATIC_SAMPLES;++i) {
            cube[i].imaginary=(int16_t)random_word();cube[i].real=(int16_t)random_word();
        }
        for(size_t a=0;a<12;++a) {
            steering.calibration[a]=(Fp2DssFallQ31){0,INT32_MAX};
            for(size_t b=0;b<172;++b) {
                steering.azimuth[a][b]=(Fp2DssFallSteering){(int16_t)random_word(),(int16_t)random_word()};
                steering.elevation[a][b]=(Fp2DssFallSteering){(int16_t)random_word(),(int16_t)random_word()};
            }
        }
        for(size_t b=0;b<172;++b) {
            steering.direction[b].imaginary=(float)((int)(random_word()%9)-4)*0.25f;
            steering.direction[b].real=(float)(random_word()%5+1)*0.25f;
        }
        for(unsigned sample=0;sample<64;++sample) {
            memset(&grid,0,sizeof(grid));
            for(unsigned hit=0;hit<8;++hit)grid.mask[(3+random_word()%74)*64+random_word()%64]=255;
            compare(sample%10);++cases;
            memset(expected_points,0xa5,sizeof(expected_points));memset(budgeted_points,0xa5,sizeof(budgeted_points));
            const size_t expected=reference_points(cube,&coefficients,&grid,&steering,&reference_scratch,expected_points,130);
            const size_t got=fp2_dss_fall_points(cube,&coefficients,&grid,&steering,&budgeted_scratch,budgeted_points,130);
            assert(expected==got);assert(memcmp(expected_points,budgeted_points,sizeof(expected_points))==0);++cases;
        }
    }
    // Dense invalid-projection storm: exhaust the shared default allowance,
    // then prove the second pass performs no work and does not touch outputs.
    for(size_t b=0;b<172;++b)steering.direction[b]=(Fp2RadarComplexImRe){2.0f,1.0f};
    memset(grid.mask,255,sizeof(grid.mask));compare(FP2_DSS_FALL_REFINEMENT_CAP);++cases;
    size_t remaining=17;
    memset(budgeted_points,0xa5,sizeof(budgeted_points));
    assert(fp2_dss_fall_points_bounded(cube,&coefficients,&grid,&steering,&budgeted_scratch,budgeted_points,130,&remaining)==0);
    assert(remaining==0);memcpy(expected_points,budgeted_points,sizeof(expected_points));
    assert(fp2_dss_fall_points_bounded(NULL,NULL,NULL,NULL,NULL,budgeted_points,130,&remaining)==0);
    assert(memcmp(expected_points,budgeted_points,sizeof(expected_points))==0);++cases;
    printf("Fall refinement budget: %u differential/prefix cases, zero mismatches; shared exhaustion is bounded\n",cases);
    return 0;
}
