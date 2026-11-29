#include "motion/motion_arbiter.h"

#include <stddef.h>

static uint8_t NextSequence(uint8_t seq) {
    return (uint8_t)(seq + 1u);
}

static arbiter_admit_t ClassifySequence(bool valid, uint8_t last, uint8_t seq) {
    if (!valid) {
        return ARBITER_ADMIT_OK;
    }
    if (seq == last) {
        return ARBITER_ADMIT_DUPLICATE;
    }
    if (seq == NextSequence(last)) {
        return ARBITER_ADMIT_OK;
    }
    return ARBITER_ADMIT_SEQ_LOST;
}

static bool LinkIndexValid(proto_link_t link) {
    return (uint32_t)link < (uint32_t)PROTO_LINK_COUNT;
}

void Arbiter_Init(MotionArbiter* arbiter, const ArbiterConfig* config, uint32_t now) {
    (void)now;

    *arbiter = (MotionArbiter){0};
    if (config != NULL) {
        arbiter->config = *config;
    }
    arbiter->owner = PROTO_OWNER_NONE;
    arbiter->gimbal_state = PROTO_GIMBAL_IDLE;
    arbiter->motion_state = PROTO_MOTION_STOPPED;
    arbiter->arm_state = PROTO_ARM_IDLE;
    arbiter->chassis_stopped = true;
    arbiter->gimbal_at_target = true;
}

arbiter_admit_t Arbiter_AdmitGimbalMotion(MotionArbiter* arbiter, uint8_t seq, uint32_t now) {
    (void)now;

    if (arbiter->estop_latched) {
        return ARBITER_ADMIT_DENIED;
    }
    if (arbiter->owner == PROTO_OWNER_CHASSIS || arbiter->owner == PROTO_OWNER_ARM || !arbiter->chassis_stopped) {
        return ARBITER_ADMIT_BUSY;
    }

    ArbiterChannel* channel = &arbiter->channel[ARBITER_ACTUATOR_GIMBAL];
    arbiter_admit_t result = ClassifySequence(channel->seq_valid, channel->seq, seq);
    if (result != ARBITER_ADMIT_OK) {
        return result;
    }

    channel->seq_valid = true;
    channel->seq = seq;
    channel->ack_flags = 0u;
    arbiter->owner = PROTO_OWNER_GIMBAL;
    arbiter->gimbal_state = PROTO_GIMBAL_TRACKING;
    return ARBITER_ADMIT_OK;
}

arbiter_admit_t Arbiter_AdmitVelocity(MotionArbiter* arbiter, uint8_t seq, bool zero, uint32_t now) {
    if (arbiter->estop_latched) {
        return ARBITER_ADMIT_DENIED;
    }

    ArbiterChannel* channel = &arbiter->channel[ARBITER_ACTUATOR_CHASSIS];

    if (zero) {
        /* The all-zero command is always accepted outside emergency stop. A
         * repeated sequence still only repeats its acknowledgement. */
        if (channel->seq_valid && seq == channel->seq) {
            return ARBITER_ADMIT_DUPLICATE;
        }

        channel->seq_valid = true;
        channel->seq = seq;
        channel->ack_flags = PROTO_ACK_MOTION_ACCEPTED;
        arbiter->motion_state = PROTO_MOTION_STOPPED;
        arbiter->velocity_seen = false;
        return ARBITER_ADMIT_OK;
    }

    if (arbiter->owner == PROTO_OWNER_GIMBAL || arbiter->owner == PROTO_OWNER_ARM ||
        arbiter->gimbal_state != PROTO_GIMBAL_IDLE || !arbiter->gimbal_at_target) {
        return ARBITER_ADMIT_BUSY;
    }

    arbiter_admit_t result = ClassifySequence(channel->seq_valid, channel->seq, seq);
    if (result != ARBITER_ADMIT_OK) {
        return result;
    }

    channel->seq_valid = true;
    channel->seq = seq;
    channel->ack_flags = 0u;
    arbiter->owner = PROTO_OWNER_CHASSIS;
    arbiter->motion_state = PROTO_MOTION_MOVING;
    arbiter->velocity_seen = true;
    arbiter->velocity_ms = now;
    return ARBITER_ADMIT_OK;
}

arbiter_admit_t Arbiter_AdmitArmAngles(MotionArbiter* arbiter, uint8_t seq, uint32_t now) {
    (void)now;

    if (arbiter->estop_latched) {
        return ARBITER_ADMIT_DENIED;
    }
    if (arbiter->owner != PROTO_OWNER_ARM || arbiter->arm_state != PROTO_ARM_ACTIVE) {
        return ARBITER_ADMIT_DENIED;
    }

    ArbiterChannel* channel = &arbiter->channel[ARBITER_ACTUATOR_ARM];
    arbiter_admit_t result = ClassifySequence(channel->seq_valid, channel->seq, seq);
    if (result != ARBITER_ADMIT_OK) {
        return result;
    }

    channel->seq_valid = true;
    channel->seq = seq;
    channel->ack_flags = 0u;
    return ARBITER_ADMIT_OK;
}

void Arbiter_SetAckFlags(MotionArbiter* arbiter, arbiter_actuator_t actuator, uint8_t flags) {
    arbiter->channel[actuator].ack_flags = flags;
}

static arbiter_mode_t Arbiter_Release(MotionArbiter* arbiter, proto_link_t link) {
    bool was_emergency = arbiter->estop_latched;
    arbiter->estop_latched = false;

    if (was_emergency) {
        /* The emergency stop owns every actuator. Releasing it resets both
         * sequence bases; the chassis may still be decelerating. */
        arbiter->channel[ARBITER_ACTUATOR_GIMBAL].seq_valid = false;
        arbiter->channel[ARBITER_ACTUATOR_CHASSIS].seq_valid = false;
        arbiter->channel[ARBITER_ACTUATOR_ARM].seq_valid = false;
        arbiter->gimbal_state = PROTO_GIMBAL_IDLE;
        arbiter->arm_state = PROTO_ARM_IDLE;
        arbiter->gimbal_at_target = true;
        arbiter->velocity_seen = false;
        arbiter->owner = PROTO_OWNER_NONE;
        arbiter->motion_state = arbiter->chassis_stopped ? PROTO_MOTION_STOPPED : PROTO_MOTION_TIMEOUT_DECEL;
        return ARBITER_MODE_OK;
    }

    if (link == PROTO_LINK_PI) {
        /* The Pi releases only the gimbal. A chassis owner and its velocity
         * watchdog are untouched. */
        arbiter->channel[ARBITER_ACTUATOR_GIMBAL].seq_valid = false;
        arbiter->gimbal_state = PROTO_GIMBAL_IDLE;
        arbiter->gimbal_at_target = true;
        if (arbiter->owner == PROTO_OWNER_GIMBAL) {
            arbiter->owner = PROTO_OWNER_NONE;
        }
        return ARBITER_MODE_OK;
    }

    /* The Bluetooth client releases only the chassis. It must not disturb a
     * gimbal that the Pi is currently tracking. */
    arbiter->channel[ARBITER_ACTUATOR_CHASSIS].seq_valid = false;
    arbiter->velocity_seen = false;
    if (arbiter->owner == PROTO_OWNER_CHASSIS) {
        if (arbiter->chassis_stopped) {
            arbiter->owner = PROTO_OWNER_NONE;
            arbiter->motion_state = PROTO_MOTION_STOPPED;
        } else {
            arbiter->motion_state = PROTO_MOTION_TIMEOUT_DECEL;
        }
    }

    /* The BT operator owns the arm and the chassis, so one release frees both.
     * Freezing keeps the angles: the servos hold their last pulse and the next
     * ARM_STATUS still reports the pose the arm was left in. */
    if (arbiter->owner == PROTO_OWNER_ARM) {
        arbiter->owner = PROTO_OWNER_NONE;
        arbiter->arm_state = PROTO_ARM_IDLE;
        arbiter->channel[ARBITER_ACTUATOR_ARM].seq_valid = false;
    }
    return ARBITER_MODE_OK;
}

arbiter_mode_t Arbiter_SetMode(MotionArbiter* arbiter, proto_link_t link, uint8_t mode, uint32_t now) {
    (void)now;

    switch (mode) {
    case PROTO_MODE_RELEASE:
        return Arbiter_Release(arbiter, link);

    case PROTO_MODE_GIMBAL_TRACKING: {
        if (link != PROTO_LINK_PI) {
            return ARBITER_MODE_DENIED;
        }
        if (arbiter->estop_latched) {
            return ARBITER_MODE_DENIED;
        }
        if (arbiter->owner == PROTO_OWNER_CHASSIS || arbiter->owner == PROTO_OWNER_ARM ||
            !arbiter->chassis_stopped) {
            return ARBITER_MODE_BUSY;
        }

        arbiter->owner = PROTO_OWNER_GIMBAL;
        arbiter->gimbal_state = PROTO_GIMBAL_TRACKING;
        arbiter->channel[ARBITER_ACTUATOR_GIMBAL].seq_valid = false;
        return ARBITER_MODE_OK;
    }

    case PROTO_MODE_ARM: {
        /* The BT operator takes the arm. The link whitelist is enforced by the
         * command router, so a PI request never reaches this point. */
        if (link != PROTO_LINK_BT) {
            return ARBITER_MODE_DENIED;
        }
        if (arbiter->estop_latched) {
            return ARBITER_MODE_DENIED;
        }
        if (arbiter->owner == PROTO_OWNER_ARM && arbiter->arm_state == PROTO_ARM_ACTIVE) {
            /* Idempotent: do not reset the sequence the operator is using. */
            return ARBITER_MODE_OK;
        }
        if (arbiter->owner != PROTO_OWNER_NONE || !arbiter->chassis_stopped) {
            return ARBITER_MODE_BUSY;
        }
        /* The gimbal has priority: an operator must never break a camera move
         * from the other link by pressing a button he cannot see the effect of. */
        if (arbiter->gimbal_state != PROTO_GIMBAL_IDLE || !arbiter->gimbal_at_target) {
            return ARBITER_MODE_BUSY;
        }

        arbiter->owner = PROTO_OWNER_ARM;
        arbiter->arm_state = PROTO_ARM_ACTIVE;
        arbiter->channel[ARBITER_ACTUATOR_ARM].seq_valid = false;
        return ARBITER_MODE_OK;
    }

    case PROTO_MODE_EMERGENCY_STOP:
        Arbiter_EmergencyStop(arbiter);
        return ARBITER_MODE_OK;

    default:
        return ARBITER_MODE_INVALID;
    }
}

void Arbiter_EmergencyStop(MotionArbiter* arbiter) {
    arbiter->estop_latched = true;
    arbiter->owner = PROTO_OWNER_ESTOP_FAULT;
    arbiter->gimbal_state = PROTO_GIMBAL_ESTOP;
    arbiter->motion_state = PROTO_MOTION_ESTOP;
    arbiter->arm_state = PROTO_ARM_ESTOP;
    arbiter->velocity_seen = false;
}

void Arbiter_NoteHeartbeat(MotionArbiter* arbiter, proto_link_t link, uint32_t now) {
    if (!LinkIndexValid(link)) {
        return;
    }

    arbiter->heartbeat[link].seen = true;
    arbiter->heartbeat[link].last_ms = now;
    arbiter->heartbeat[link].faulted = false;
}

uint32_t Arbiter_PollHeartbeats(MotionArbiter* arbiter, uint32_t now) {
    uint32_t faulted_links = 0u;

    if (arbiter->estop_latched) {
        return 0u;
    }

    for (uint32_t i = 0u; i < (uint32_t)PROTO_LINK_COUNT; i++) {
        ArbiterHeartbeat* heartbeat = &arbiter->heartbeat[i];
        if (!heartbeat->seen || heartbeat->faulted) {
            continue;
        }
        if ((uint32_t)(now - heartbeat->last_ms) <= arbiter->config.heartbeat_timeout_ms) {
            continue;
        }

        heartbeat->faulted = true;
        faulted_links |= (uint32_t)1u << i;

        if ((proto_link_t)i == PROTO_LINK_PI) {
            /* Losing the Pi disables the gimbal but must not stop a chassis
             * that another client is driving. Report the loss in the status
             * flags; IDLE keeps the chassis admissible. */
            if (arbiter->owner == PROTO_OWNER_GIMBAL) {
                arbiter->owner = PROTO_OWNER_NONE;
            }
            if (arbiter->gimbal_state != PROTO_GIMBAL_ESTOP) {
                arbiter->gimbal_state = PROTO_GIMBAL_IDLE;
            }
            arbiter->gimbal_at_target = true;
        } else {
            /* Losing the Bluetooth client stops the chassis with the
             * strongest ramp; the owner is released once it has stopped. */
            if (arbiter->motion_state == PROTO_MOTION_MOVING) {
                arbiter->motion_state = PROTO_MOTION_TIMEOUT_DECEL;
            }
            arbiter->velocity_seen = false;

            /* The same link owns the arm: freeze it and hand the resource back
             * so a reconnected operator can take it again. The angles stay in
             * the model, so the arm does not start from zero on re-entry. */
            if (arbiter->owner == PROTO_OWNER_ARM) {
                arbiter->owner = PROTO_OWNER_NONE;
                arbiter->arm_state = PROTO_ARM_IDLE;
                arbiter->channel[ARBITER_ACTUATOR_ARM].seq_valid = false;
            }
        }
    }

    return faulted_links;
}

bool Arbiter_LinkHeartbeatOk(const MotionArbiter* arbiter, proto_link_t link, uint32_t now) {
    if (!LinkIndexValid(link)) {
        return false;
    }

    const ArbiterHeartbeat* heartbeat = &arbiter->heartbeat[link];
    return heartbeat->seen && !heartbeat->faulted &&
           (uint32_t)(now - heartbeat->last_ms) <= arbiter->config.heartbeat_timeout_ms;
}

bool Arbiter_LinkFaulted(const MotionArbiter* arbiter, proto_link_t link) {
    if (!LinkIndexValid(link)) {
        return false;
    }
    return arbiter->heartbeat[link].faulted;
}

void Arbiter_SetFeedback(MotionArbiter* arbiter, bool chassis_stopped, bool gimbal_at_target) {
    arbiter->chassis_stopped = chassis_stopped;
    arbiter->gimbal_at_target = gimbal_at_target;
}

void Arbiter_PollTimeouts(MotionArbiter* arbiter, uint32_t now) {
    if (arbiter->estop_latched) {
        return;
    }

    if (arbiter->motion_state == PROTO_MOTION_MOVING && arbiter->velocity_seen &&
        (uint32_t)(now - arbiter->velocity_ms) > arbiter->config.velocity_timeout_ms) {
        arbiter->motion_state = PROTO_MOTION_TIMEOUT_DECEL;
        arbiter->velocity_seen = false;
    }

    bool chassis_releasable = (arbiter->motion_state != PROTO_MOTION_MOVING) && arbiter->chassis_stopped;
    if (arbiter->owner == PROTO_OWNER_CHASSIS && chassis_releasable) {
        arbiter->owner = PROTO_OWNER_NONE;
        arbiter->motion_state = PROTO_MOTION_STOPPED;
    } else if (arbiter->owner == PROTO_OWNER_NONE && arbiter->motion_state == PROTO_MOTION_TIMEOUT_DECEL &&
               arbiter->chassis_stopped) {
        arbiter->motion_state = PROTO_MOTION_STOPPED;
    }
}
