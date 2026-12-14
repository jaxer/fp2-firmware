#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

static float point_tilt(const Fp2RadarPointOrientation *orientation) {
    return orientation->compensate_angle
               ? 0x1.921fb6p+1f * ((90.0f - orientation->angle_degrees) / 180.0f)
               : 0.0f;
}

static bool reverse_point_angles(const Fp2RadarPointOrientation *orientation) {
    return orientation->mount == 1 ||
           (orientation->mount == 2 && (orientation->scene == 4 || orientation->scene == 7));
}

static void orient_point(Fp2RadarPoint *point, float tilt, bool reverse) {
    if (reverse) {
        point->azimuth = -1.0f * point->azimuth;
        point->elevation = -1.0f * (tilt + point->elevation);
    } else {
        point->elevation -= tilt;
    }
}

float fp2_radar_orient_points(Fp2RadarPoint *points, size_t count,
                             const Fp2RadarPointOrientation *orientation) {
    const float tilt = point_tilt(orientation);
    const bool reverse = reverse_point_angles(orientation);
    for (size_t i = 0; i < count; ++i) {
        orient_point(&points[i], tilt, reverse);
    }
    return 57.2957763671875f * tilt;
}

/*
 * The reduced-angle polynomial coefficients follow FreeBSD msun's k_sinf.c
 * and k_cosf.c. Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 * Developed at SunPro, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this software is freely
 * granted, provided that this notice is preserved.
 * Conversion to float by Ian Lance Taylor. Optimized by Bruce D. Evans.
 */
static float point_trig(float angle, bool cosine) {
    const double half_pi = 0x1.921fb54442d18p+0;
    const double x = angle;
    // The radar point domain fits in the small-angle reduction path.
    if (!(fabs(x) <= 7.0)) {
        return (float)(cosine ? cos(x) : sin(x));
    }
    if (fabs(x) < 0x1p-12) {
        return cosine ? 1.0f : angle;
    }

    const double turns = x / half_pi;
    const int quadrant = (int)(turns + copysign(0.5, turns));
    const double r = x - quadrant * half_pi;
    const double square = r * r;
    const double fourth = square * square;
    const unsigned phase = ((unsigned)quadrant + cosine) & 3u;
    double value;
    if ((phase & 1u) != 0) {
        const double first = 1.0 - square * 0x1ffffffd0c5e81p-54;
        const double second = fourth * 0x155553e1053a42p-57;
        const double third = -0x16c087e80f1e27p-62 + square * 0x199342e0ee5069p-68;
        value = (first + second) + (fourth * square) * third;
    } else {
        const double cube = r * square;
        const double first = -0x15555554cbac77p-55 + square * 0x111110896efbb2p-59;
        const double second = -0x1a00f9e2cae774p-65 + square * 0x16cd878c3b46a7p-71;
        value = (r + cube * first) + (cube * fourth) * second;
    }
    return (float)(phase < 2 ? value : -value);
}

static void place_point(uint32_t placement, float *x, float *y) {
    if (placement == 2 || placement == 3) {
        const float side = placement == 2 ? 1.0f : -1.0f;
        const float slope = 0x1.6a09e6p-1f;
        const float placed_x = side * 4.0f + (slope * *x - (side * slope) * *y);
        *y = 0.0f + ((side * slope) * *x + slope * *y);
        *x = placed_x;
    }
}

bool fp2_radar_project_point(const Fp2RadarPoint *point, bool is_static, float height_limit,
                            uint32_t placement, Fp2RadarCartesianPoint *cartesian) {
    const float elev_sin = is_static ? (float)sin((double)point->elevation)
                                     : point_trig(point->elevation, false);
    const float z = elev_sin * point->range;
    if (fabsf(z) > height_limit) {
        return false;
    }
    const float elev_cos = point_trig(point->elevation, true);
    const float az_sin = point_trig(point->azimuth, false);
    const float az_cos = point_trig(point->azimuth, true);
    const float ground_range = elev_cos * point->range;
    const float ground_velocity = elev_cos * point->radial_velocity;
    const float x = az_sin * ground_range;
    const float y = az_cos * ground_range;
    *cartesian = (Fp2RadarCartesianPoint){
        .x = x,
        .y = y,
        .vx = az_sin * ground_velocity,
        .vy = az_cos * ground_velocity,
        .z = z,
        .vz = elev_sin * point->radial_velocity,
    };
    place_point(placement, &cartesian->x, &cartesian->y);
    return true;
}

// ARM VCVT to signed 32 bits truncates toward zero and saturates on overflow.
static int32_t truncate_to_i32(double value) {
    if (isnan(value)) {
        return 0;
    }
    if (value >= INT32_MAX) {
        return INT32_MAX;
    }
    if (value <= INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static uint32_t truncate_to_u32(float value) {
    if (value >= 0x1p32f) {
        return UINT32_MAX;
    }
    return value > 0.0f ? (uint32_t)value : 0;
}

static void write_be16(uint8_t *output, uint16_t value) {
    output[0] = (uint8_t)(value >> 8);
    output[1] = (uint8_t)value;
}

size_t fp2_radar_target_body(uint8_t *body, size_t capacity, const Fp2RadarTrack *tracks,
                             size_t count, uint32_t scene_mode) {
    if (count == 0 || count > UINT8_MAX) {
        return 0;
    }
    const size_t size = 1 + count * FP2_RADAR_TARGET_BYTES;
    if (capacity < size) {
        return 0;
    }
    body[0] = (uint8_t)count;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrack *track = &tracks[i];
        uint8_t *record = body + 1 + i * FP2_RADAR_TARGET_BYTES;
        uint16_t y = (uint16_t)truncate_to_i32(track->y * 100.0f);
        if (scene_mode == 3 && (y & 0x8000u) != 0) {
            y = 0;
        }
        const float speed_squared = track->vy * track->vy + track->vx * track->vx;
        const double speed = sqrt((double)speed_squared);
        record[0] = track->id;
        write_be16(record + 1, (uint16_t)truncate_to_i32(track->x * 100.0f));
        write_be16(record + 3, y);
        write_be16(record + 5, 0);
        write_be16(record + 7, (uint16_t)truncate_to_i32(speed * 100.0));
        write_be16(record + 9, (uint16_t)truncate_to_i32(track->snr_statistic / 196608.0f));
        record[11] = track->status;
        record[12] = track->status == 0 ? track->pose : UINT8_MAX;
        record[13] = track->zone;
    }
    return size;
}

bool fp2_radar_target_report_due(Fp2RadarReportClock *clock, bool enabled, uint16_t count) {
    ++clock->passes;
    const bool due = enabled && (clock->passes >= 5 || count != clock->previous_count);
    clock->previous_count = count;
    if (due) {
        clock->passes = 0;
    }
    return due && count != 0;
}

enum { COLUMNS = 16, ROWS = 20, CELLS = COLUMNS * ROWS };

static bool within_room(uint32_t mount, float x, float y) {
    const float min_x = mount == 2 ? -3.0f : -4.0f;
    const float max_x = mount == 3 ? 3.0f : 4.0f;
    const float max_y = mount == 2 || mount == 3 ? 7.0f : 10.0f;
    return min_x < x && x < max_x && 0.0f < y && y < max_y;
}

void fp2_radar_survey_points(uint8_t hits[FP2_RADAR_BACKGROUND_CELLS],
                             const Fp2RadarPoint *points, size_t count,
                             const Fp2RadarPointOrientation *orientation, uint32_t placement) {
    const float tilt = point_tilt(orientation);
    const bool reverse = reverse_point_angles(orientation);
    for (size_t i = 0; i < count; ++i) {
        Fp2RadarPoint point = points[i];
        orient_point(&point, tilt, reverse);
        const float ground_range = point_trig(point.elevation, true) * point.range;
        const float sensor_x = point_trig(point.azimuth, false) * ground_range;
        float x = sensor_x;
        float y = point_trig(point.azimuth, true) * ground_range;
        place_point(placement, &x, &y);
        if (within_room(placement, x, y)) {
            // Gate on the placement-adjusted coordinates, but index the
            // mask's column with the signed sensor coordinate.
            const int row = (int)(y * 2.0f);
            const int column = (int)floor((4.0 - (double)sensor_x) * 2.0);
            const unsigned cell = (unsigned)(row * COLUMNS + column);
            if (cell < FP2_RADAR_BACKGROUND_CELLS) {
                ++hits[cell];
            }
        }
    }
}

static int zone_cell(uint32_t mount, float x, float y) {
    if (!within_room(mount, x, y)) {
        return -1;
    }
    const int row = (int)(y * 2.0f);
    const int column = (int)((4.0 - (double)x) * 2.0);
    return row * COLUMNS + column;
}

static int group_cell(uint32_t placement, float x, float y) {
    if (!within_room(placement, x, y)) {
        return -1;
    }
    const int row = (int)(y * 2.0f);
    const int column = (int)(((double)x + 4.0) * 2.0);
    return row * COLUMNS + column;
}

static const float group_neighbors[][2] = {
    {-0.5f, -0.5f}, {0.0f, -0.5f}, {0.5f, -0.5f},
    {-0.5f, 0.0f},                 {0.5f, 0.0f},
    {-0.5f, 0.5f},  {0.0f, 0.5f},  {0.5f, 0.5f},
};

bool fp2_radar_group_points(const Fp2RadarPreparedPoint *points, size_t count,
                             uint32_t placement, Fp2RadarPointGroups *groups) {
    if (count > FP2_RADAR_FRAME_POINTS || (count != 0 && !points) || !groups) {
        return false;
    }
    memset(groups, 0, sizeof(*groups));
    uint8_t last_group = 0;
    int cells[FP2_RADAR_FRAME_POINTS];
    for (size_t i = 0; i < count; ++i) {
        const float x = points[i].cartesian.x;
        const float y = points[i].cartesian.y;
        const int cell = group_cell(placement, x, y);
        cells[i] = cell;
        if (cell < 0) {
            continue;
        }
        uint8_t group = groups->cell[cell];
        for (size_t j = 0; group == 0 && j < sizeof(group_neighbors) / sizeof(group_neighbors[0]); ++j) {
            const int nearby = group_cell(placement, x + group_neighbors[j][0], y + group_neighbors[j][1]);
            if (nearby >= 0) {
                group = groups->cell[nearby];
            }
        }
        if (group == 0) {
            group = ++last_group;
        }
        groups->point[i] = group;
        groups->cell[cell] = group;
    }

    // Merge neighboring groups in ascending label order. Update the cells
    // and points immediately because later neighbors see the merged labels.
    for (unsigned group = 1; group <= last_group; ++group) {
        for (size_t i = 0; i < count; ++i) {
            if (groups->point[i] != group) {
                continue;
            }
            const float x = points[i].cartesian.x;
            const float y = points[i].cartesian.y;
            for (size_t j = 0; j < sizeof(group_neighbors) / sizeof(group_neighbors[0]); ++j) {
                const int nearby = group_cell(placement, x + group_neighbors[j][0], y + group_neighbors[j][1]);
                const uint8_t other = nearby < 0 ? 0 : groups->cell[nearby];
                // The native merge sign-extends the other label before comparing it.
                if (other == 0 || other == group || other > INT8_MAX) {
                    continue;
                }
                for (size_t k = 0; k < count; ++k) {
                    if (groups->point[k] == other) {
                        groups->point[k] = (uint8_t)group;
                        groups->cell[cells[k]] = (uint8_t)group;
                    }
                }
            }
        }
    }
    return true;
}

int fp2_radar_nearest_group(const Fp2RadarPreparedPoint *points, size_t count,
                             uint32_t placement, const Fp2RadarPointGroups *groups,
                             float radius, float x, float y) {
    if (count > FP2_RADAR_FRAME_POINTS || (count != 0 && !points) || !groups) {
        return -1;
    }
    const float limit = radius * radius;
    float best = FLT_MAX;
    int result = -1;
    for (size_t i = 0; i < count; ++i) {
        const float dx = x - points[i].cartesian.x;
        const float dy = y - points[i].cartesian.y;
        const float distance = dx * dx + dy * dy;
        if (!(distance < limit && distance < best)) {
            continue;
        }
        const int cell = group_cell(placement, points[i].cartesian.x, points[i].cartesian.y);
        if (cell >= 0 && groups->cell[cell] != 0) {
            best = distance;
            const uint8_t group = groups->cell[cell];
            result = group <= INT8_MAX ? group : group - 256;
        }
    }
    return result;
}

static bool raw_bit(const uint8_t *raw, int cell) {
    return (raw[cell / 8] >> (7 - cell % 8) & 1u) != 0;
}

static void set_raw_bit(uint8_t *raw, int cell) {
    raw[cell / 8] |= 0x80u >> (cell % 8);
}

bool fp2_radar_record_edge_track(uint8_t visited[FP2_RADAR_MASK_BYTES], uint32_t placement,
                                 const Fp2RadarTrack *track) {
    const int cell = zone_cell(placement, track->x, track->y);
    if (cell < 0) {
        return false;
    }
    set_raw_bit(visited, cell);
    return true;
}

void fp2_radar_edge_candidate(const uint8_t visited[FP2_RADAR_MASK_BYTES],
                              uint8_t mask[FP2_RADAR_MASK_BYTES]) {
    int left = COLUMNS;
    int right = COLUMNS;
    int far = ROWS;
    for (int row = 0; row < ROWS; ++row) {
        for (int column = 0; column < COLUMNS; ++column) {
            if (!raw_bit(visited, row * COLUMNS + column)) {
                continue;
            }
            if (column < COLUMNS / 2 && column < left) {
                left = column;
            }
            if (column >= COLUMNS / 2 && (right == COLUMNS || column > right)) {
                right = column;
            }
            far = row;
        }
    }
    memset(mask, 0, FP2_RADAR_MASK_BYTES);
    if (far == ROWS) {
        return;
    }
    for (int row = 0; row < ROWS; ++row) {
        for (int column = 0; column < COLUMNS; ++column) {
            if (row >= far || column < left || column >= right) {
                set_raw_bit(mask, row * COLUMNS + column);
            }
        }
    }
}

bool fp2_radar_zone_contains(const uint8_t raw[FP2_RADAR_MASK_BYTES], uint32_t mount, float x,
                             float y) {
    const int cell = zone_cell(mount, x, y);
    return cell >= 0 && raw_bit(raw, cell);
}

static uint8_t first_zone(const Fp2RadarZone *zones, size_t count, uint32_t placement, float x, float y) {
    for (size_t z = 0; z < count; ++z) {
        if (fp2_radar_zone_contains(zones[z].raw, placement, x, y)) {
            return zones[z].id;
        }
    }
    return 0;
}

_Static_assert(sizeof(Fp2RadarBackgroundCell) == 4, "Background cell must be 4 bytes");

void fp2_radar_begin_background_learning(Fp2RadarPointHistory *history) {
    memset(history->background, 0, sizeof(history->background));
    memset(history->reference, 0, sizeof(history->reference));
    memset(history->visits, 0, sizeof(history->visits));
    history->learning_passes = 0;
    history->learning = true;
}

static bool background_filter(Fp2RadarPointHistory *history, uint8_t cell, bool is_static,
                              float snr, bool *frequent) {
    Fp2RadarBackgroundCell *current = &history->background[cell];
    Fp2RadarBackgroundCell *reference = &history->reference[cell];
    const unsigned shift = is_static ? 0u : 4u;
    const unsigned nibble = 15u << shift;
    const unsigned step = 1u << shift;
    if (history->learning) {
        if ((current->counts & nibble) != nibble) {
            current->counts =
                ((current->counts + step) & nibble) | (reference->counts & (255u ^ nibble));
        }
        current->strength = (uint16_t)truncate_to_u32(current->strength + snr);
    } else {
        if ((reference->counts & nibble) != 0) {
            reference->counts -= (uint8_t)step;
            if (snr < reference->strength) {
                return false;
            }
        }
        *frequent = is_static ? current->counts == 15u : (current->counts & nibble) == nibble;
    }
    return true;
}

static bool finish_background_pass(Fp2RadarPointHistory *history, uint32_t frame_number,
                                   const bool touched[FP2_RADAR_BACKGROUND_CELLS]) {
    if (history->learning) {
        for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
            history->visits[i] += touched[i];
        }
    }
    if (!history->learning || frame_number <= 1) {
        memcpy(history->reference, history->background, sizeof(history->reference));
        return false;
    }
    for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
        const Fp2RadarBackgroundCell *current = &history->background[i];
        Fp2RadarBackgroundCell *reference = &history->reference[i];
        const unsigned dynamic = current->counts & 0xf0u;
        const unsigned stationary = current->counts & 0x0fu;
        if ((reference->counts & 0xf0u) < dynamic) {
            reference->counts = dynamic | (reference->counts & 0x0fu);
        }
        if ((reference->counts & 0x0fu) < stationary) {
            reference->counts = stationary | (reference->counts & 0xf0u);
        }
        if (reference->strength < current->strength) {
            reference->strength = current->strength;
        }
    }
    ++history->learning_passes;
    if (history->learning_passes != 80) {
        memset(history->background, 0, sizeof(history->background));
        return false;
    }
    memcpy(history->background, history->reference, sizeof(history->background));
    for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
        // The visit counter is a signed byte here: 128 and above do not count.
        if (history->visits[i] > 64 && history->visits[i] < 128) {
            history->background[i].counts = UINT8_MAX;
        }
    }
    memset(history->visits, 0, sizeof(history->visits));
    history->learning_passes = 0;
    history->learning = false;
    history->has_background = true;
    return true;
}



static bool point_masked(const Fp2RadarPointConfig *config, float x, float y) {
    const int cell = zone_cell(config->placement, x, y);
    return cell < 0 || (config->room_mask && raw_bit(config->room_mask, cell));
}

bool fp2_radar_prepare_points(Fp2RadarPointHistory *history, const Fp2RadarPointConfig *config,
                              const Fp2RadarFrameDescriptor *frame, const Fp2RadarPoint *points,
                              Fp2RadarPreparedPoint *output, size_t capacity,
                              const Fp2RadarBackgroundCell *saved_background,
                              Fp2RadarPointPass *result) {
    const uint64_t count = (uint64_t)frame->dynamic_count + frame->static_count;
    if (count > UINT16_MAX || count > capacity || config->zone_count > FP2_RADAR_MAX_ZONES) {
        return false;
    }
    if (frame->frame_number == 1) {
        history->has_background = saved_background != NULL;
        if (saved_background) {
            memmove(history->background, saved_background, sizeof(history->background));
        } else {
            memset(history->background, 0, sizeof(history->background));
        }
        memcpy(history->reference, history->background, sizeof(history->reference));
    }
    const float tilt = point_tilt(&config->orientation);
    const bool reverse = reverse_point_angles(&config->orientation);
    bool touched[FP2_RADAR_BACKGROUND_CELLS] = {false};
    Fp2RadarPointPass pass = {.tilt_degrees = 57.2957763671875f * tilt};
    size_t written = 0;
    for (size_t i = 0; i < (size_t)count; ++i) {
        const bool is_static = i >= frame->dynamic_count;
        Fp2RadarPreparedPoint point = {.polar = points[i]};
        orient_point(&point.polar, tilt, reverse);
        if (!fp2_radar_project_point(&point.polar, is_static, config->height_limit, config->placement,
                                     &point.cartesian)) {
            continue;
        }
        const float x = point.cartesian.x;
        const float y = point.cartesian.y;
        bool frequent = false;
        const bool in_room = within_room(config->placement, x, y);
        // The birth pass inherits the register holding Y. The in-room
        // lookup reuses it as the low word of the integral binary64 row.
        pass.birth_range_reference = in_room ? 0.0f : y;
        if (in_room) {
            // The background grid mirrors the room mask horizontally. The
            // index is a byte even though the saved map has 320 cells.
            const int row = (int)(y * 2.0f);
            const int column = (int)((4.0 + (double)x) * 2.0);
            const uint8_t cell = (uint8_t)(row * COLUMNS + column);
            if (!background_filter(history, cell, is_static, point.polar.snr, &frequent)) {
                continue;
            }
            touched[cell] = true;
        }

        point.classification = frequent ? FP2_RADAR_POINT_BACKGROUND : FP2_RADAR_POINT_UNASSIGNED;
        if (point_masked(config, x, y)) {
            const float margin = config->room_margin;
            if (point_masked(config, x + margin, y) && point_masked(config, x - margin, y) &&
                point_masked(config, x, y + margin) && point_masked(config, x, y - margin)) {
                continue;
            }
            point.classification = FP2_RADAR_POINT_ROOM_BORDER;
        }
        point.zone = first_zone(config->zones, config->zone_count, config->placement, x, y);
        output[written++] = point;
        if (is_static) {
            ++pass.static_count;
        } else {
            ++pass.dynamic_count;
        }
    }
    pass.background_completed = finish_background_pass(history, frame->frame_number, touched);
    *result = pass;
    return true;
}

static uint8_t expanded_cell(const uint8_t *expanded, int cell) {
    return (expanded[cell / 4] >> (2 * (cell % 4))) & 3u;
}

uint8_t fp2_radar_zone_class(const uint8_t expanded[FP2_RADAR_EXPANDED_MASK_BYTES], uint32_t mount,
                             float x, float y) {
    const int cell = zone_cell(mount, x, y);
    return cell < 0 ? 0 : expanded_cell(expanded, cell);
}

static void mark_neighbors(uint8_t *expanded, int radius, uint8_t source, uint8_t mark) {
    for (int cell = 0; cell < CELLS; ++cell) {
        if (expanded_cell(expanded, cell) != source) {
            continue;
        }
        const int row = cell / COLUMNS;
        const int column = cell % COLUMNS;
        const int top = row > radius ? row - radius : 0;
        const int bottom = row + radius < ROWS ? row + radius : ROWS - 1;
        const int left = column > radius ? column - radius : 0;
        const int right = column + radius < COLUMNS ? column + radius : COLUMNS - 1;
        for (int r = top; r <= bottom; ++r) {
            for (int c = left; c <= right; ++c) {
                const int neighbor = r * COLUMNS + c;
                if (expanded_cell(expanded, neighbor) == 0) {
                    expanded[neighbor / 4] |= (uint8_t)(mark << (2 * (neighbor % 4)));
                }
            }
        }
    }
}

void fp2_radar_expand_zone(const uint8_t raw[FP2_RADAR_MASK_BYTES],
                           uint8_t expanded[FP2_RADAR_EXPANDED_MASK_BYTES], int expansion) {
    memset(expanded, 0, FP2_RADAR_EXPANDED_MASK_BYTES);
    for (int cell = 0; cell < CELLS; ++cell) {
        if (raw_bit(raw, cell)) {
            expanded[cell / 4] |= (uint8_t)(3u << (2 * (cell % 4)));
        }
    }
    if (expansion > 0) {
        // A radius of ROWS - 1 already reaches the entire grid from any cell.
        const int radius = expansion >= ROWS / 2 ? ROWS - 1 : expansion * 2;
        mark_neighbors(expanded, radius, 3, 2);
        for (size_t i = 0; i < FP2_RADAR_EXPANDED_MASK_BYTES; ++i) {
            expanded[i] |= (expanded[i] & 0xaau) >> 1;
        }
    }
    mark_neighbors(expanded, 1, 3, 2);
    mark_neighbors(expanded, 1, 2, 1);
}

uint8_t fp2_radar_vote_pose(const uint32_t *observations, size_t count) {
    size_t ones = 0;
    size_t twos = 0;
    for (size_t i = 0; i < count; ++i) {
        ones += observations[i] == 1;
        twos += observations[i] == 2;
    }
    return ones > twos ? 1 : 2;
}
