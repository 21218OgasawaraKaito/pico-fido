// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef CORES3_PRESENCE_H
#define CORES3_PRESENCE_H

typedef enum {
    TOUCH_NONE, TOUCH_APPROVE, TOUCH_REJECT, TOUCH_OTHER, TOUCH_ERROR
} touch_sample_t;

typedef enum {
    WAIT_RELEASE, READY, APPROVE_HELD
} presence_state_t;

typedef enum {
    PRESENCE_PENDING, PRESENCE_APPROVED, PRESENCE_DENIED
} presence_result_t;

static inline presence_result_t presence_step(presence_state_t *state,
                                             touch_sample_t sample) {
    if (sample == TOUCH_ERROR) {
        return PRESENCE_DENIED;
    }
    switch (*state) {
    case WAIT_RELEASE:
        if (sample == TOUCH_NONE) {
            *state = READY;
        }
        break;
    case READY:
        if (sample == TOUCH_APPROVE) {
            *state = APPROVE_HELD;
        } else if (sample == TOUCH_REJECT) {
            return PRESENCE_DENIED;
        } else if (sample != TOUCH_NONE) {
            *state = WAIT_RELEASE;
        }
        break;
    case APPROVE_HELD:
        if (sample == TOUCH_NONE) {
            return PRESENCE_APPROVED;
        }
        if (sample != TOUCH_APPROVE) {
            *state = WAIT_RELEASE;
        }
        break;
    }
    return PRESENCE_PENDING;
}

static inline touch_sample_t presence_region(unsigned x, unsigned y) {
    if (y >= 140 && y < 220) {
        if (x >= 10 && x < 150) {
            return TOUCH_REJECT;
        }
        if (x >= 170 && x < 310) {
            return TOUCH_APPROVE;
        }
    }
    return TOUCH_OTHER;
}

#endif
