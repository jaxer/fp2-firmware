#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

enum { D = FP2_RADAR_TRACK_DIMENSIONS };

static const Fp2RadarMatrix identity_matrix = {.values = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};

void fp2_radar_motion_model(float frame_seconds, Fp2RadarMotionModel *model,
                            Fp2RadarMatrix *initial_covariance) {
    *model = (Fp2RadarMotionModel){.transition = identity_matrix, .observation = identity_matrix};
    *initial_covariance = identity_matrix;
    model->transition.values[2] = frame_seconds;
    model->transition.values[7] = frame_seconds;

    const float acceleration_variance = 0.1f * 0.1f;
    const float dt2 = frame_seconds * frame_seconds;
    const float dt3 = frame_seconds * dt2;
    const float dt4 = frame_seconds * dt3;
    const float position = acceleration_variance * (0.25f * dt4);
    const float cross = acceleration_variance * (0.5f * dt3);
    const float velocity = acceleration_variance * dt2;
    const float measurement_scale = (double)frame_seconds >= 0.1 ? 10000.0f : 500000.0f;
    for (size_t axis = 0; axis < 2; ++axis) {
        const size_t v = axis + 2;
        model->process_noise.values[axis * D + axis] = 100.0f * position;
        model->process_noise.values[axis * D + v] = 100.0f * cross;
        model->process_noise.values[v * D + axis] = 100.0f * cross;
        model->process_noise.values[v * D + v] = 100.0f * velocity;
        model->measurement_noise.values[axis * D + axis] = measurement_scale * position;
        model->measurement_noise.values[v * D + v] = measurement_scale * velocity;
    }
}

static void matrix_product(const float *left, const float *right, size_t columns,
                           bool transpose_right, float *result) {
    const size_t right_row_stride = transpose_right ? 1 : columns;
    const size_t right_column_stride = transpose_right ? D : 1;
    for (size_t row = 0; row < D; ++row) {
        for (size_t col = 0; col < columns; ++col) {
            float value = 0.0f;
            for (size_t k = 0; k < D; ++k) {
                value += right[k * right_row_stride + col * right_column_stride] * left[row * D + k];
            }
            result[row * columns + col] = value;
        }
    }
}

static void projected_covariance(const Fp2RadarMatrix *basis, const Fp2RadarMatrix *covariance,
                                 const Fp2RadarMatrix *noise, Fp2RadarMatrix *result) {
    float product[D * D];
    matrix_product(basis->values, covariance->values, D, false, product);
    matrix_product(product, basis->values, D, true, result->values);
    for (size_t cell = 0; cell < D * D; ++cell) {
        result->values[cell] = noise->values[cell] + result->values[cell];
    }
}

void fp2_radar_predict(const Fp2RadarMotionModel *model, const float state[D],
                       const Fp2RadarMatrix *covariance, Fp2RadarPrediction *result) {
    Fp2RadarPrediction prediction;
    matrix_product(model->transition.values, state, 1, false, prediction.state);
    projected_covariance(&model->transition, covariance, &model->process_noise,
                         &prediction.covariance);
    float *cells = prediction.covariance.values;
    for (size_t row = 0; row < D; ++row) {
        for (size_t col = row + 1; col < D; ++col) {
            const float symmetric = 0.5f * (cells[row * D + col] + cells[col * D + row]);
            cells[row * D + col] = symmetric;
            cells[col * D + row] = symmetric;
        }
    }
    projected_covariance(&model->observation, &prediction.covariance, &model->measurement_noise,
                         &prediction.innovation_covariance);
    *result = prediction;
}

static float transposed_cofactor(const float *matrix, size_t row, size_t column) {
    // Drop the input column named by row and the input row named by column.
    // The multiplication and accumulation order of the 3x3 minors fixes the rounding.
    const size_t c0 = row == 0 ? 1 : 0;
    const size_t c1 = row <= 1 ? 2 : 1;
    const size_t c2 = row <= 2 ? 3 : 2;
    const float *first = matrix + D * (column == 0 ? 1 : 0);
    const float *second = matrix + D * (column <= 1 ? 2 : 1);
    const float *third = matrix + D * (column <= 2 ? 3 : 2);

    const float diagonal = third[c2] * (second[c1] * first[c0]);
    const float counter_diagonal = third[c1] * (second[c2] * first[c0]);
    const float right = third[c2] * (first[c1] * second[c0]);
    const float left = third[c1] * (first[c2] * second[c0]);
    const float bottom = second[c2] * (first[c1] * third[c0]);
    const float top = second[c1] * (first[c2] * third[c0]);
    float cofactor;
    if ((row + column) % 2 == 0) {
        cofactor = diagonal - counter_diagonal;
        cofactor -= right;
        cofactor += left;
        cofactor += bottom;
        cofactor -= top;
    } else {
        cofactor = counter_diagonal - diagonal;
        cofactor += right;
        cofactor -= left;
        cofactor -= bottom;
        cofactor += top;
    }
    return cofactor;
}

float fp2_radar_invert_innovation(const Fp2RadarMatrix *innovation, Fp2RadarMatrix *inverse) {
    Fp2RadarMatrix adjugate;
    for (size_t row = 0; row < D; ++row) {
        for (size_t column = 0; column < D; ++column) {
            adjugate.values[row * D + column] = transposed_cofactor(innovation->values, row, column);
        }
    }
    // The first two terms are accumulated in reverse order in the ARM code.
    float determinant = adjugate.values[D] * innovation->values[1];
    determinant += adjugate.values[0] * innovation->values[0];
    determinant += adjugate.values[2 * D] * innovation->values[2];
    determinant += adjugate.values[3 * D] * innovation->values[3];
    const float reciprocal = 1.0f / determinant;
    for (size_t cell = 0; cell < D * D; ++cell) {
        inverse->values[cell] = reciprocal * adjugate.values[cell];
    }
    return determinant;
}

static float association_score(const float state[D], const Fp2RadarMatrix *innovation_inverse,
                               const Fp2RadarCartesianPoint *point) {
    const float residual[D] = {
        state[0] - point->x, state[1] - point->y, state[2] - point->vx, state[3] - point->vy,
    };
    float score = 0.0f;
    for (size_t column = 0; column < D; ++column) {
        float weighted = 0.0f;
        for (size_t row = 0; row < D; ++row) {
            weighted += innovation_inverse->values[row * D + column] * residual[row];
        }
        score += residual[column] * weighted;
    }
    return score;
}

float fp2_radar_association_score(const Fp2RadarPrediction *predicted,
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarCartesianPoint *point) {
    return association_score(predicted->state, innovation_inverse, point);
}

static float association_distance_squared(const float state[D], const Fp2RadarCartesianPoint *point) {
    const float dx = state[0] - point->x;
    const float dy = state[1] - point->y;
    return dy * dy + dx * dx;
}

static void assign_point(Fp2RadarPointAssociation *assignment, uint8_t id, uint8_t tag,
                         bool copy_tag, float score, float distance) {
    assignment->replaced = assignment->owner < FP2_RADAR_POINT_RESERVED;
    assignment->owner = id;
    assignment->score = score;
    assignment->distance_squared = distance;
    if (copy_tag) {
        assignment->tag = tag;
    }
}

bool fp2_radar_associate_candidate(const Fp2RadarPrediction *predicted,
                                   const Fp2RadarMatrix *innovation_inverse,
                                   const Fp2RadarAssociationTrack *track,
                                   const Fp2RadarPreparedPoint *point, uint8_t group,
                                   bool is_static, bool excluded_by_other_track,
                                   Fp2RadarPointAssociation *assignment) {
    const float x = predicted->state[0];
    const float y = predicted->state[1];
    const float distance = association_distance_squared(predicted->state, &point->cartesian);
    const bool radial_match = !is_static && fabsf(x) < 2.0f && fabsf(y) < 3.0f &&
                              fabsf(point->polar.range - track->predicted_range) < 0.5f;
    if (distance < track->radius * track->radius || group == track->nearest_group ||
        point->zone == track->gate_zone || radial_match) {
        if (excluded_by_other_track) {
            return false;
        }
        const float score = fp2_radar_association_score(predicted, innovation_inverse,
                                                        &point->cartesian);
        const bool tag_override = !is_static && track->tag == UINT8_MAX &&
                                  track->tags_points && assignment->tag != UINT8_MAX;
        if ((score < assignment->score || tag_override) &&
            assignment->owner != FP2_RADAR_POINT_ROOM_BORDER) {
            const bool replacing = assignment->owner < FP2_RADAR_POINT_RESERVED;
            if (replacing && ((!is_static && track->tag != UINT8_MAX &&
                               assignment->tag == UINT8_MAX) || !track->can_replace ||
                              (track->near_other_track && !track->can_replace_near_other_track) ||
                              (track->keep_closer_owner && distance > assignment->distance_squared))) {
                return false;
            }
            assign_point(assignment, track->id, track->tag, track->tags_points, score, distance);
            return true;
        }
    }

    if (distance < track->reserve_radius * track->reserve_radius &&
        assignment->owner > FP2_RADAR_POINT_RESERVED) {
        assignment->owner = FP2_RADAR_POINT_RESERVED;
    }
    return false;
}

bool fp2_radar_associate_fallback(const Fp2RadarPrediction *alternate,
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarAssociationTrack *track,
                                  const Fp2RadarPreparedPoint *point, uint8_t group,
                                  uint32_t placement, const uint8_t *room_mask,
                                  Fp2RadarPointAssociation *assignment) {
    if (assignment->owner < FP2_RADAR_POINT_RESERVED) {
        return false;
    }
    const float distance = association_distance_squared(alternate->state, &point->cartesian);
    if (!(distance < track->radius * track->radius || group == track->nearest_group)) {
        return false;
    }
    const int cell = zone_cell(placement, point->cartesian.x, point->cartesian.y);
    if (cell < 0 || (room_mask && raw_bit(room_mask, cell))) {
        return false;
    }
    const float score = fp2_radar_association_score(alternate, innovation_inverse, &point->cartesian);
    if (!(score < assignment->score)) {
        return false;
    }

    assign_point(assignment, track->id, track->tag, true, score, distance);
    return true;
}

bool fp2_radar_prefer_saved_state(const Fp2RadarPrediction *prediction, const float saved_state[D],
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarAssociationTrack *track,
                                  const Fp2RadarPreparedPoint *points,
                                  const Fp2RadarPointAssociation *assignments, size_t count) {
    if (track->tag != FP2_RADAR_TRACK_TAG_SAVED_STATE || count == 0) {
        return false;
    }

    const float radius_squared = track->radius * track->radius;
    float current_strength = 0.0f;
    float saved_strength = 0.0f;
    size_t current_count = 0;
    size_t saved_count = 0;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarPreparedPoint *point = &points[i];
        const Fp2RadarPointAssociation *assignment = &assignments[i];
        if (assignment->owner == track->id &&
            association_distance_squared(prediction->state, &point->cartesian) < radius_squared) {
            current_strength = point->polar.snr + current_strength;
            ++current_count;
        }
        if (association_distance_squared(saved_state, &point->cartesian) < radius_squared &&
            association_score(saved_state, innovation_inverse, &point->cartesian) <= assignment->score) {
            saved_strength = point->polar.snr + saved_strength;
            ++saved_count;
        }
    }
    return saved_strength >= current_strength || saved_count >= current_count;
}

bool fp2_radar_reassign_saved_candidate(const Fp2RadarPrediction *restored,
                                         const Fp2RadarMatrix *innovation_inverse,
                                         const Fp2RadarAssociationTrack *track,
                                         const Fp2RadarPreparedPoint *point, uint8_t group,
                                         bool is_static, bool may_replace_owned,
                                         Fp2RadarPointAssociation *assignment) {
    const uint8_t restored_tag = 254;
    const float distance = association_distance_squared(restored->state, &point->cartesian);
    if (!(distance < track->radius * track->radius || group == track->nearest_group) ||
        assignment->owner == FP2_RADAR_POINT_ROOM_BORDER) {
        return false;
    }

    const float score = fp2_radar_association_score(restored, innovation_inverse, &point->cartesian);
    if (!(score < assignment->score)) {
        return false;
    }
    if (assignment->owner < FP2_RADAR_POINT_RESERVED &&
        ((!is_static && assignment->tag == UINT8_MAX) || !may_replace_owned ||
         (track->keep_closer_owner && distance > assignment->distance_squared))) {
        return false;
    }
    assign_point(assignment, track->id, restored_tag, track->tags_points, score, distance);
    return true;
}

bool fp2_radar_collect_observations(uint8_t track_id, const Fp2RadarPreparedPoint *points,
                                    const Fp2RadarPointAssociation *assignments,
                                    size_t dynamic_count, size_t static_count,
                                    Fp2RadarTrackObservations *observations) {
    if (dynamic_count > FP2_RADAR_FRAME_POINTS ||
        static_count > FP2_RADAR_FRAME_POINTS - dynamic_count) {
        return false;
    }
    memset(observations, 0, sizeof(*observations));
    uint16_t accepted = 0;
    const size_t total = dynamic_count + static_count;
    for (size_t i = 0; i < total; ++i) {
        if (assignments[i].owner != track_id || fabsf(assignments[i].score) > 36.0f) {
            continue;
        }
        const Fp2RadarPreparedPoint *point = &points[i];
        const double weight = exp(-(double)assignments[i].score);
        const float snr = point->polar.snr;
        const float values[D] = {point->cartesian.x, point->cartesian.y,
                                 point->cartesian.vx, point->cartesian.vy};
        for (size_t j = 0; j < D; ++j) {
            observations->score_sum[j] = (float)((double)observations->score_sum[j] + weight * values[j]);
            observations->snr_sum[j] = (float)((double)observations->snr_sum[j] + (double)snr * values[j]);
        }
        observations->indices[accepted++] = (uint16_t)i;
        observations->weight = (float)(weight + observations->weight);
        observations->snr = snr + observations->snr;
        observations->height_sum = point->cartesian.z + observations->height_sum;
        observations->replaced_count += assignments[i].replaced;
        if (i < dynamic_count) {
            ++observations->dynamic_count;
        } else {
            ++observations->static_count;
        }
    }
    return true;
}

bool fp2_radar_form_centroid(const Fp2RadarPrediction *prediction,
                             const Fp2RadarTrackObservations *observations,
                             float prediction_weight, float measurement[D]) {
    const bool use_score = observations->replaced_count != 0;
    const float weight = use_score ? observations->weight : observations->snr;
    if (!(fabsf(weight) > 0x1p-52f)) {
        if (!use_score) {
            memcpy(measurement, prediction->state, sizeof(prediction->state));
        }
        return false;
    }

    const float *const sum = use_score ? observations->score_sum : observations->snr_sum;
    const float scale = (1.0f - prediction_weight) / weight;
    for (size_t i = 0; i < D; ++i) {
        const float scaled = (float)((double)scale * sum[i]);
        measurement[i] = (float)((double)scaled + (double)prediction_weight * prediction->state[i]);
    }
    return true;
}
