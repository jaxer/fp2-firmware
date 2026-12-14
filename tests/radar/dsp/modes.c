#include "dss_modes_reference.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
static unsigned random_state=0x9a175c02u;
static unsigned random_word(void) { random_state^=random_state<<13;random_state^=random_state>>17;random_state^=random_state<<5;return random_state; }
static unsigned cases;
static void equal(const void *a,const void *b,size_t n,const char *label,unsigned trial) {
    if(memcmp(a,b,n)) { fprintf(stderr,"%s mismatch at trial %u\n",label,trial);exit(1); }
}
static void words(void *a,size_t n,unsigned trial) {
    uint32_t *p=a;
    for(size_t i=0;i<n/4;++i) {
        uint32_t v=random_word();
        if(trial%11==0)v=0;
        if(trial%13==0)v=0x80008000u;
        if(trial%17==0)v=0x7fff7fffu;
        memcpy(p+i,&v,4);
    }
}
static float value(unsigned trial) {
    static const float extremes[]={0.,-0.,1e-40f,-1e-40f,1e30f,-1e30f,INFINITY,-INFINITY,NAN};
    return trial%7==0?extremes[random_word()%9]:((int)(random_word()%20001)-10000)*.0001f;
}
static void floats(float *a,size_t n,unsigned trial) { for(size_t i=0;i<n;++i)a[i]=value(trial); }
static Fp2DssFallQ31 twiddles[3072], work0[1024],work1[1024],out0[1024],out1[1024];
static void fft_window(void) {
    int16_t input[2048];int32_t window[512];
    for(unsigned t=0;t<2400;++t) {
        unsigned n=8u<<(t%8);
        words(work0,sizeof work0,t);memcpy(work1,work0,sizeof work0);
        words(twiddles,sizeof twiddles,t+1);
        memset(out0,0x55,sizeof out0);memset(out1,0x55,sizeof out1);
        bool a=ref_fp2_dss_fall_fft(out0,work0,twiddles,n),b=fp2_dss_fall_fft(out1,work1,twiddles,n);
        if(a!=b)exit(1);
        equal(out0,out1,sizeof out0,"FFT output",t);equal(work0,work1,sizeof work0,"FFT work",t);
        words(input,sizeof input,t);words(window,sizeof window,t+2);
        ref_fp2_dss_fall_window_apply(input,window,n,out0);fp2_dss_fall_window_apply(input,window,n,out1);
        equal(out0,out1,n*sizeof *out0,"Q15 window",t);++cases;
    }
}
static Fp2DssFallSteering steering[12][172];
static _Alignas(8) unsigned char unaligned_weights[sizeof steering + 8];
static _Alignas(8) unsigned char unaligned_grid[172 * sizeof(Fp2DssFallQ31) + 8];
static void rotations_angles(void) {
    for(unsigned t=0;t<100000;++t) {
        Fp2DssFallQ31 sample,weight;Fp2DssFallSteering q15;
        words(&sample,sizeof sample,t);words(&weight,sizeof weight,t+1);words(&q15,sizeof q15,t+2);
        Fp2DssFallQ31 a=ref_fp2_dss_fall_q31_rotate(sample,weight),b=fp2_dss_fall_q31_rotate(sample,weight);
        equal(&a,&b,sizeof a,"Q31 multiply",t);
        a=ref_fp2_dss_fall_angle_rotate(sample,q15);b=fp2_dss_fall_angle_rotate(sample,q15);
        equal(&a,&b,sizeof a,"MPY2IR rotate",t);++cases;
    }
    float p0[172],p1[172],maximum0,maximum1;Fp2DssFallQ31 samples[12];
    for(unsigned t=0;t<2400;++t) {
        words(steering,sizeof steering,t);words(samples,sizeof samples,t+1);
        memset(out0,0,172*sizeof *out0);
        for(unsigned a=0;a<12;++a)ref_fp2_dss_fall_angle_accumulate(out0,steering[a],samples+a);
        fp2_dss_fall_angle_spectrum(out1,(const Fp2DssFallSteering (*)[172])steering,samples);
        equal(out0,out1,172*sizeof *out0,"four-antenna angle tile",t);
        if (t % 3 == 0) {
            Fp2DssFallSteering (*weights2)[172] = (void *)(unaligned_weights + 2);
            Fp2DssFallQ31 *grid4 = (void *)(unaligned_grid + 4);
            memcpy(weights2, steering, sizeof steering);
            fp2_dss_fall_angle_spectrum(grid4, (const Fp2DssFallSteering (*)[172])weights2, samples);
            equal(out0, grid4, 172 * sizeof(*grid4), "unaligned angle fallback", t);
        }
        uint16_t a=ref_fp2_dss_fall_angle_peak(out0,p0,&maximum0),b=fp2_dss_fall_angle_peak(out1,p1,&maximum1);
        if(a!=b)exit(1);
        equal(p0,p1,sizeof p0,"angle powers",t);equal(&maximum0,&maximum1,4,"angle maximum",t);++cases;
    }
}
static float input[20000],weights[20000],bias[16],power0[30000],power1[30000];
static Fp2DssFallModel model;
static Fp2DssFallNetworkWorkspace nn0,nn1;
static void network(void) {
    for(unsigned t=0;t<2200;++t) {
        size_t k=1+t%5,w=k+t%6,h=k+t%7,c=1+t%6,filters=1+t%4;
        floats(input,w*h*c,t);floats(weights,filters*c*k*k,t+1);floats(bias,filters,t+2);
        ref_fp2_dss_fall_conv(power0,input,w,h,c,k,filters,weights,bias);
        fp2_dss_fall_conv(power1,input,w,h,c,k,filters,weights,bias);
        equal(power0,power1,(w-k+1)*(h-k+1)*filters*4,"convolution",t);
        ref_fp2_dss_fall_dense_relu(power0,input,w,c,weights,bias);
        fp2_dss_fall_dense_relu(power1,input,w,c,weights,bias);
        equal(power0,power1,c*4,"dense",t);++cases;
    }
    for(unsigned t=0;t<40;++t) {
        float a[5120],b[5120],x[2],y[2];
        floats(a,5120,t);memcpy(b,a,sizeof a);floats((float *)&model,sizeof model/4,t+1);
        memset(&nn0,0x55,sizeof nn0);memset(&nn1,0x55,sizeof nn1);
        ref_fp2_dss_fall_infer(&nn0,&model,a,x);fp2_dss_fall_infer(&nn1,&model,b,y);
        equal(a,b,sizeof a,"normalized tensor",t);equal(x,y,sizeof x,"full CNN",t);
        equal(&nn0,&nn1,sizeof nn0,"CNN workspace",t);++cases;
    }
}
static Fp2DssIq16 raw0[69120],conditioned0[61440],conditioned1[61440];
static Fp2DssFallStaticHistory history0,history1;
static void conditioning(void) {
    int16_t a[128],b[128];
    for(unsigned t=0;t<3000;++t) {
        words(raw0,sizeof raw0,t);size_t stride=(size_t[]){1,3,12,960}[t%4];
        ref_fp2_dss_fall_motion_condition(raw0,stride,a);fp2_dss_fall_motion_condition(raw0,stride,b);
        equal(a,b,sizeof a,"motion conditioning",t);++cases;
    }
    Fp2DssRadarCube cube={.bins=raw0,.capacity=69120,.range_count=80,.loop_count=72,.antenna_count=12};
    memset(&history0,0,sizeof history0);memset(&history1,0,sizeof history1);
    for(unsigned t=0;t<80;++t) {
        words(raw0,sizeof raw0,t);
        bool a=ref_fp2_dss_fall_static_prepare(&cube,&history0,conditioned0,61440);
        bool b=fp2_dss_fall_static_prepare(&cube,&history1,conditioned1,61440);
        if(a!=b)exit(1);
        equal(conditioned0,conditioned1,sizeof conditioned0,"static conditioning",t);
        equal(&history0,&history1,sizeof history0,"static ring",t);++cases;
    }
}
static Fp2DssSleepCaponRange coarse0,coarse1;
static Fp2DssComplexImRe azimuth[187*12],elevation[27*12];
static void sleep_kernels(void) {
    Fp2DssIq16 a[576],b[576],x[576],y[576];Fp2DssComplexImRe m0[12],m1[12];
    for(unsigned t=0;t<4000;++t) {
        words(a,sizeof a,t);memcpy(b,a,sizeof a);
        unsigned positive=t%4,negative=(t/4)%4;
        bool r0=ref_fp2_dss_sleep_decode_capon_bpm(a,positive,negative),r1=fp2_dss_sleep_decode_capon_bpm(b,positive,negative);
        if(r0!=r1)exit(1);
        equal(a,b,sizeof a,"BPM",t);
        ref_fp2_dss_sleep_condition_capon_range(a,x,m0);fp2_dss_sleep_condition_capon_range(b,y,m1);
        equal(x,y,sizeof x,"sleep saturated mean/transpose",t);equal(m0,m1,sizeof m0,"sleep means",t);++cases;
    }
    Fp2RadarPhaseCalibration phase={0};for(unsigned i=0;i<12;++i)phase.pairs[i].real=1;
    fp2_dss_sleep_capon_steering(&phase,azimuth,elevation);
    for(unsigned t=0;t<200;++t) {
        words(a,sizeof a,t);memcpy(b,a,sizeof a);float p0[3*187],p1[3*187],v0,v1;
        memset(p0,0x55,sizeof p0);memset(p1,0x55,sizeof p1);memset(&coarse0,0x55,sizeof coarse0);memset(&coarse1,0x55,sizeof coarse1);
        ref_fp2_dss_sleep_capon_range(&coarse0,a,0,2,azimuth,3,p0,&v0);
        fp2_dss_sleep_capon_range(&coarse1,b,0,2,azimuth,3,p1,&v1);
        equal(a,b,sizeof a,"coarse mutated row",t);equal(p0,p1,sizeof p0,"coarse spectrum",t);
        equal(&v0,&v1,4,"coarse peak",t);equal(&coarse0,&coarse1,sizeof coarse0,"coarse state",t);++cases;
    }
    for(unsigned t=0;t<2000;++t) {
        Fp2DssComplex a0[75],a1[75],b0[75];float x[75],y[75];
        floats((float *)a0,150,t);memcpy(a1,a0,sizeof a0);floats((float *)b0,150,t+1);
        ref_fp2_dss_sleep_spectrum_add(a0,b0,75);fp2_dss_sleep_spectrum_add(a1,b0,75);
        equal(a0,a1,sizeof a0,"spectral accumulation",t);
        ref_fp2_dss_sleep_spectrum_power(a0,x,75);fp2_dss_sleep_spectrum_power(a1,y,75);
        equal(x,y,sizeof x,"spectral power",t);++cases;
    }
}
static Fp2DssSleepCloud cloud0,cloud1;
static Fp2DssSleepCube cubes0[2],cubes1[2];
static Fp2RadarSleepHeatmapBuffer heatmap0,heatmap1;
static Fp2RadarSleepPoints points0,points1;
static void sleep_frames(void) {
    Fp2RadarPhaseCalibration phase={0};for(unsigned i=0;i<12;++i)phase.pairs[i].real=1;
    ref_fp2_dss_sleep_cloud_init(&cloud0,&phase);fp2_dss_sleep_cloud_init(&cloud1,&phase);
    const Fp2DssSleepCloudProfile profile={.range_step=.05f,.velocity_step=.1f,
        .stationary_bins=2,.positive_phase=0,.negative_phase=2};
    for(unsigned t=0;t<36;++t) {
        words(cubes0,sizeof cubes0,t);memcpy(cubes1,cubes0,sizeof cubes0);
        Fp2RadarSleepBenchmarks a={0},b={0};
        ref_fp2_dss_sleep_cloud(&cloud0,&profile,cubes0,&heatmap0,&points0,&a);
        fp2_dss_sleep_cloud(&cloud1,&profile,cubes1,&heatmap1,&points1,&b);
        equal(cubes0,cubes1,sizeof cubes0,"sleep cloud cubes",t);
        equal(&cloud0,&cloud1,sizeof cloud0,"sleep cloud state",t);
        equal(&heatmap0,&heatmap1,sizeof heatmap0,"sleep cloud heatmap",t);
        equal(&points0,&points1,sizeof points0,"sleep cloud points",t);++cases;
    }
}
static void fall_cfar(void) {
    int32_t magnitude[80 * 64];
    uint32_t integral0[80 * 64], integral1[80 * 64];
    uint8_t mask0[80 * 64], mask1[80 * 64];
    for (unsigned t = 0; t < 3000; ++t) {
        unsigned rows = 1 + t % 80;
        words(magnitude, sizeof magnitude, t);
        bool a = ref_fp2_dss_fall_cfar(magnitude, integral0, mask0, rows);
        bool b = fp2_dss_fall_cfar(magnitude, integral1, mask1, rows);
        if (a != b) { exit(1); }
        equal(integral0, integral1, rows * 64 * 4, "fall CFAR integral", t);
        equal(mask0, mask1, rows * 64, "fall CFAR mask", t);
        ++cases;
    }
}
int main(void) {
    fft_window();rotations_angles();network();conditioning();fall_cfar();sleep_kernels();sleep_frames();
    printf("%u differential cases, zero mismatches\n",cases);return 0;
}
