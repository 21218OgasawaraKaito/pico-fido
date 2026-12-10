// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../boards/cores3-se/pico-keys-sdk/presence.h"

int main(void) {
    presence_state_t state = WAIT_RELEASE;
    assert(presence_step(&state, TOUCH_APPROVE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_APPROVE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_APPROVED);

    state = WAIT_RELEASE;
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_REJECT) == PRESENCE_DENIED);

    state = WAIT_RELEASE;
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_APPROVE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_ERROR) == PRESENCE_DENIED);

    state = WAIT_RELEASE;
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_APPROVE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_OTHER) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_APPROVE) == PRESENCE_PENDING);
    assert(presence_step(&state, TOUCH_NONE) == PRESENCE_APPROVED);

    state = WAIT_RELEASE;
    assert(presence_step(&state, TOUCH_ERROR) == PRESENCE_DENIED);

    assert(presence_region(10, 140) == TOUCH_REJECT);
    assert(presence_region(149, 219) == TOUCH_REJECT);
    assert(presence_region(150, 140) == TOUCH_OTHER);
    assert(presence_region(170, 140) == TOUCH_APPROVE);
    assert(presence_region(309, 219) == TOUCH_APPROVE);
    assert(presence_region(310, 140) == TOUCH_OTHER);
    assert(presence_region(200, 220) == TOUCH_OTHER);
    return 0;
}
