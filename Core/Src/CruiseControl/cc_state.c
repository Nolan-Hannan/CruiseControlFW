/* 10/15
 * Implement functions declared in cc_state.h
*/

#include "cc_state.h"

static cc_state_t current_state = CC_STATE_OFF;

void cc_state_init(void) {
    current_state = CC_STATE_OFF;
}

cc_state_t cc_state_get(void) {
    return current_state;
}

void cc_state_force_off(void) {
    current_state = CC_STATE_OFF;
}

// State update function
void cc_state_update(uint8_t mode_pressed, uint8_t cruise_allowed, uint8_t power_opt_allowed) {
    /* Safety overrides a simultaneous mode press. */
    if (!cruise_allowed || (current_state == CC_STATE_POWER_OPT && !power_opt_allowed)) {
        current_state = CC_STATE_OFF;
        return;
    }

    if (!mode_pressed) {
        return;
    }

    switch (current_state) {
        case CC_STATE_OFF:
            current_state = CC_STATE_MANUAL;
            break;

        case CC_STATE_MANUAL:
            current_state = power_opt_allowed ? CC_STATE_POWER_OPT : CC_STATE_OFF;
            break;

        case CC_STATE_POWER_OPT:
            current_state = CC_STATE_OFF;
            break;

        default:
            current_state = CC_STATE_OFF;
            break;
    }
}
