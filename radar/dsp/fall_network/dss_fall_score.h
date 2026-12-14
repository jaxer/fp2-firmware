#ifndef FP2_DSS_FALL_SCORE_H
#define FP2_DSS_FALL_SCORE_H

enum { FP2_DSS_FALL_SCORE_FRAMES = 50 };

typedef struct {
    float output[FP2_DSS_FALL_SCORE_FRAMES][2];
} Fp2DssFallScore;

// Zero the history before the first frame. The inputs are the two final
// network outputs in class order. The return value goes in the fall frame.
float fp2_dss_fall_score_push(Fp2DssFallScore *state, const float output[2]);

#endif
