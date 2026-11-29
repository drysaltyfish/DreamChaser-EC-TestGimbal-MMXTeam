#include "app/motion_runtime.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "semphr.h"

#include "app/app_config.h"
#include "app/gimbal_port.h"

typedef struct {
    MotionArbiter arbiter;
    GimbalState gimbal;
} MotionRuntime;

static MotionRuntime s_runtime;
static SemaphoreHandle_t s_mutex;
static StaticSemaphore_t s_mutex_control;

static void MotionRuntime_Lock(void) {
    (void)xSemaphoreTake(s_mutex, portMAX_DELAY);
}

static void MotionRuntime_Unlock(void) {
    (void)xSemaphoreGive(s_mutex);
}

/* Builds the reply context from one actuator's channel: the cached flags, the
 * sequence a resend should use, and the current owner. */
static MotionOutcome MakeOutcome(motion_result_t result, const ArbiterChannel* channel,
                                 const MotionArbiter* arbiter) {
    return (MotionOutcome){
        .result = result,
        .ack_flags = channel->ack_flags,
        .expected_seq = (uint8_t)(channel->seq + 1u),
        .owner = (uint8_t)arbiter->owner,
        .motion_state = (uint8_t)arbiter->motion_state,
    };
}

static motion_result_t ConvertAdmit(arbiter_admit_t result) {
    switch (result) {
    case ARBITER_ADMIT_OK:
        return MOTION_RESULT_ACCEPTED;
    case ARBITER_ADMIT_DUPLICATE:
        return MOTION_RESULT_DUPLICATE;
    case ARBITER_ADMIT_BUSY:
        return MOTION_RESULT_BUSY;
    case ARBITER_ADMIT_SEQ_LOST:
        return MOTION_RESULT_SEQ_LOST;
    default:
        return MOTION_RESULT_DENIED;
    }
}

/* Claims the gimbal sequence for one position command. On acceptance the
 * arbiter has taken gimbal ownership, so the servos come out of release before
 * the caller writes the first target.
 *
 * A rejected command leaves the arbiter untouched, so its cached flags, owner
 * and sequence are exactly what the caller must echo back. */
static MotionOutcome BeginPositionCommand(uint8_t seq, uint32_t now) {
    arbiter_admit_t admit = Arbiter_AdmitGimbalMotion(&s_runtime.arbiter, seq, now);
    MotionOutcome outcome = MakeOutcome(ConvertAdmit(admit), &s_runtime.arbiter.channel[ARBITER_ACTUATOR_GIMBAL],
                                        &s_runtime.arbiter);

    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        Gimbal_Enable(&s_runtime.gimbal);
    }
    return outcome;
}

/* Turns an accepted command into the flags of its acknowledgement. The cache
 * exists so a repeated sequence repeats the same answer without re-executing. */
static MotionOutcome FinishPositionCommand(MotionOutcome outcome, bool clamped, bool report_at_target) {
    uint8_t flags = PROTO_ACK_ACCEPTED;
    if (clamped) {
        flags |= PROTO_ACK_CLAMPED;
    }
    if (report_at_target && Gimbal_AtTarget(&s_runtime.gimbal)) {
        flags |= PROTO_ACK_AT_TARGET;
    }

    Arbiter_SetAckFlags(&s_runtime.arbiter, ARBITER_ACTUATOR_GIMBAL, flags);
    outcome.ack_flags = flags;
    return outcome;
}

void MotionRuntime_Init(uint32_t now) {
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_control);

    const GimbalConfig gimbal_config = {
        .pan_min = APP_GIMBAL_PAN_MIN,
        .pan_max = APP_GIMBAL_PAN_MAX,
        .tilt_min = APP_GIMBAL_TILT_MIN,
        .tilt_max = APP_GIMBAL_TILT_MAX,
        .max_speed_lsb_per_s = APP_GIMBAL_MAX_SPEED_LSB_PER_S,
        .arrival_tolerance_lsb = APP_GIMBAL_ARRIVAL_TOLERANCE_LSB,
        .max_delta_lsb = PROTO_DELTA_LIMIT,
    };
    const ArbiterConfig arbiter_config = {
        .velocity_timeout_ms = APP_VELOCITY_TIMEOUT_MS,
        .heartbeat_timeout_ms = APP_HEARTBEAT_TIMEOUT_MS,
    };

    Gimbal_Init(&s_runtime.gimbal, &gimbal_config);
    Arbiter_Init(&s_runtime.arbiter, &arbiter_config, now);
}

void MotionRuntime_NoteHeartbeat(proto_link_t link, uint32_t now) {
    MotionRuntime_Lock();
    Arbiter_NoteHeartbeat(&s_runtime.arbiter, link, now);
    MotionRuntime_Unlock();
}

uint32_t MotionRuntime_PollHeartbeats(uint32_t now) {
    MotionRuntime_Lock();
    uint32_t faulted_links = Arbiter_PollHeartbeats(&s_runtime.arbiter, now);

    if ((faulted_links & (1u << PROTO_LINK_PI)) != 0u) {
        /* Losing the Pi stops the gimbal where it stands. It is not released:
         * a dropped camera head is a worse outcome than a frozen one. */
        Gimbal_Disable(&s_runtime.gimbal);
        Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
    }
    MotionRuntime_Unlock();

    return faulted_links;
}

MotionOutcome MotionRuntime_SetTarget(uint8_t seq, int16_t pan, int16_t tilt, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        outcome = FinishPositionCommand(outcome, Gimbal_SetTarget(&s_runtime.gimbal, pan, tilt), true);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetDelta(uint8_t seq, int16_t delta_pan, int16_t delta_tilt, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        outcome = FinishPositionCommand(outcome, Gimbal_AddDelta(&s_runtime.gimbal, delta_pan, delta_tilt), true);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetPath(uint8_t seq, const GimbalPoint* points, uint8_t count, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        /* A path activates immediately, so it is never already arrived. */
        outcome = FinishPositionCommand(outcome, Gimbal_SetPath(&s_runtime.gimbal, points, count), false);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionModeOutcome MotionRuntime_SetMode(proto_link_t link, uint8_t mode, uint32_t now) {
    MotionRuntime_Lock();
    bool was_emergency = s_runtime.arbiter.estop_latched;
    arbiter_mode_t result = Arbiter_SetMode(&s_runtime.arbiter, link, mode, now);

    if (result == ARBITER_MODE_OK) {
        if (mode == PROTO_MODE_GIMBAL_TRACKING) {
            Gimbal_Enable(&s_runtime.gimbal);
        } else if (link == PROTO_LINK_PI || was_emergency) {
            /* A Pi release, or any release of the global emergency stop, stops
             * the gimbal where it stands. Nothing is released: the servo keeps
             * its last pulse and holds the axis. */
            Gimbal_Disable(&s_runtime.gimbal);
            Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
        }
    }

    MotionModeOutcome outcome = {.result = result, .owner = (uint8_t)s_runtime.arbiter.owner};
    MotionRuntime_Unlock();
    return outcome;
}

void MotionRuntime_EmergencyStop(void) {
    MotionRuntime_Lock();
    Arbiter_EmergencyStop(&s_runtime.arbiter);

    /* Emergency stop pauses motion, it does not reset it. The gimbal freezes
     * where it stands: the model stops tracking, and because nothing is
     * released the servo keeps its last pulse and holds the axis up. */
    Gimbal_Disable(&s_runtime.gimbal);

    Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
    MotionRuntime_Unlock();
}

bool MotionRuntime_IsEmergency(void) {
    MotionRuntime_Lock();
    bool emergency = s_runtime.arbiter.estop_latched;
    MotionRuntime_Unlock();
    return emergency;
}

void MotionRuntime_NoteError(void) {
    MotionRuntime_Lock();
    if (s_runtime.arbiter.error_count < UINT16_MAX) {
        s_runtime.arbiter.error_count++;
    }
    MotionRuntime_Unlock();
}

void MotionRuntime_TickGimbal(uint32_t now) {
    (void)now;

    MotionRuntime_Lock();
    Gimbal_Step(&s_runtime.gimbal, APP_CONTROL_PERIOD_MS);
    bool at_target = Gimbal_AtTarget(&s_runtime.gimbal);
    Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, at_target);

    int16_t pan = 0;
    int16_t tilt = 0;
    Gimbal_GetActual(&s_runtime.gimbal, &pan, &tilt);

    /* Keep the state update and the port write atomic with respect to an
     * emergency stop from a higher priority task. A disabled gimbal writes
     * nothing: the channel stays on its last compare value and the servo keeps
     * holding, which is the whole point of never releasing. */
    if (s_runtime.gimbal.enabled) {
        GimbalPort_Write(pan, tilt);
    }
    MotionRuntime_Unlock();
}

void MotionRuntime_GetStatus(MotionStatus* status, uint32_t now) {
    if (status == NULL) {
        return;
    }

    MotionRuntime_Lock();

    int16_t pan = 0;
    int16_t tilt = 0;
    Gimbal_GetActual(&s_runtime.gimbal, &pan, &tilt);

    uint8_t flags = 0u;
    if (s_runtime.arbiter.estop_latched) {
        flags |= PROTO_STATUS_EMERGENCY;
    }
    if (Arbiter_LinkHeartbeatOk(&s_runtime.arbiter, PROTO_LINK_PI, now)) {
        flags |= PROTO_STATUS_PI_HEARTBEAT_OK;
    }
    if (Arbiter_LinkFaulted(&s_runtime.arbiter, PROTO_LINK_PI)) {
        flags |= PROTO_STATUS_PI_LINK_LOST;
    }

    status->gimbal_state = (uint8_t)s_runtime.arbiter.gimbal_state;
    status->owner = (uint8_t)s_runtime.arbiter.owner;
    status->pan = pan;
    status->tilt = tilt;
    status->error_count = s_runtime.arbiter.error_count;
    status->flags = flags;

    MotionRuntime_Unlock();
}
