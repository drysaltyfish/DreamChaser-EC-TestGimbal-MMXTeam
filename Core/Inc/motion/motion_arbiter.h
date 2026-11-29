#ifndef MOTION_ARBITER_H
#define MOTION_ARBITER_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol/protocol_defs.h"

/* Pure model: no FreeRTOS, no HAL, no app/ headers. The composition root that
 * locks, ticks the model and drives the hardware port is app/motion_runtime.c.
 */

/**
 * One command stream's sequence state.
 *
 * Every actuator keeps its own baseline, cached acknowledgement and duplicate
 * check. They were two identical field triples; one array indexed by actuator
 * makes a third stream a new enumerator instead of six more fields.
 */
typedef struct {
    bool seq_valid;
    uint8_t seq;
    uint8_t ack_flags;
} ArbiterChannel;

/** Index into MotionArbiter.channel. Append new actuators before COUNT. */
typedef enum {
    ARBITER_ACTUATOR_GIMBAL = 0,
    ARBITER_ACTUATOR_CHASSIS = 1,
    ARBITER_ACTUATOR_ARM = 2,
    ARBITER_ACTUATOR_COUNT = 3
} arbiter_actuator_t;

/**
 * Arbitration result for a motion command.
 *
 * DUPLICATE means the sequence number equals the last accepted one: the
 * command must not run again, and the cached acknowledgement is repeated.
 */
typedef enum {
    ARBITER_ADMIT_OK = 0,
    ARBITER_ADMIT_DUPLICATE,
    ARBITER_ADMIT_BUSY,
    ARBITER_ADMIT_SEQ_LOST,
    ARBITER_ADMIT_DENIED
} arbiter_admit_t;

typedef enum {
    ARBITER_MODE_OK = 0,
    ARBITER_MODE_BUSY,
    ARBITER_MODE_DENIED,
    ARBITER_MODE_INVALID
} arbiter_mode_t;

typedef struct {
    uint32_t velocity_timeout_ms;
    uint32_t heartbeat_timeout_ms;
} ArbiterConfig;

typedef struct {
    bool seen;
    uint32_t last_ms;
    bool faulted;
} ArbiterHeartbeat;

typedef struct {
    ArbiterConfig config;

    proto_owner_t owner;
    proto_gimbal_state_t gimbal_state;
    proto_motion_state_t motion_state;
    proto_arm_state_t arm_state;

    /** One sequence stream per actuator, indexed by arbiter_actuator_t. */
    ArbiterChannel channel[ARBITER_ACTUATOR_COUNT];

    ArbiterHeartbeat heartbeat[PROTO_LINK_COUNT];

    bool velocity_seen;
    uint32_t velocity_ms;

    bool chassis_stopped;
    bool gimbal_at_target;

    bool estop_latched;

    uint16_t error_count;
} MotionArbiter;

void Arbiter_Init(MotionArbiter* arbiter, const ArbiterConfig* config, uint32_t now);

/** Position-admission policy: owns the gimbal channel, refuses while the chassis moves. */
arbiter_admit_t Arbiter_AdmitGimbalMotion(MotionArbiter* arbiter, uint8_t seq, uint32_t now);

/** Velocity-admission policy: owns the chassis channel. zero means all three axes are zero. */
arbiter_admit_t Arbiter_AdmitVelocity(MotionArbiter* arbiter, uint8_t seq, bool zero, uint32_t now);

/**
 * Angle-admission policy for the arm.
 *
 * DENIED means the arm mode is not active (the caller answers ERROR(STATE));
 * BUSY means another actuator owns the motion resource. Only the BT link may
 * call this - the link whitelist lives in the command router.
 */
arbiter_admit_t Arbiter_AdmitArmAngles(MotionArbiter* arbiter, uint8_t seq, uint32_t now);

/** Stores the flags of the acknowledgement for the accepted sequence. */
void Arbiter_SetAckFlags(MotionArbiter* arbiter, arbiter_actuator_t actuator, uint8_t flags);

arbiter_mode_t Arbiter_SetMode(MotionArbiter* arbiter, proto_link_t link, uint8_t mode, uint32_t now);
void Arbiter_EmergencyStop(MotionArbiter* arbiter);

void Arbiter_NoteHeartbeat(MotionArbiter* arbiter, proto_link_t link, uint32_t now);

/**
 * Checks every link that has already sent a heartbeat.
 *
 * Returns a bit mask of links that just timed out. A link that has never
 * connected is not faulted: a system using only Bluetooth must not latch a
 * fault because the Pi is absent.
 */
uint32_t Arbiter_PollHeartbeats(MotionArbiter* arbiter, uint32_t now);

bool Arbiter_LinkHeartbeatOk(const MotionArbiter* arbiter, proto_link_t link, uint32_t now);
bool Arbiter_LinkFaulted(const MotionArbiter* arbiter, proto_link_t link);

void Arbiter_SetFeedback(MotionArbiter* arbiter, bool chassis_stopped, bool gimbal_at_target);

/** Applies the velocity timeout and releases a stopped chassis. */
void Arbiter_PollTimeouts(MotionArbiter* arbiter, uint32_t now);

#endif /* MOTION_ARBITER_H */
