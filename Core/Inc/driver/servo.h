#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* Standard hobby servos: 50 Hz refresh, 500..2500 us full stroke.
 *
 * These are the servo's own endpoints - the calibration its angle scale is
 * derived from. What a *linkage* may actually use is narrower and lives next to
 * the machine's other limits in app_config.h; the channel table in
 * driver/servo.c pairs the two per row. */
#define SERVO_PULSE_MIN_US 500u
#define SERVO_PULSE_MAX_US 2500u

/**
 * Pulse every channel is driven with before the first command.
 *
 * Servo_Init writes this value and starts PWM, so the mechanism is held at a
 * known pose from the first period instead of hanging limp until the host sends
 * something. It is clamped to the row's travel window exactly like any other
 * write. A row can name a different value; today all seven rows use 500 us.
 */
#define SERVO_INITIAL_PULSE_US 500u

/**
 * One id per physical servo.
 *
 * The ids index the channel table in driver/servo.c, so the order is part of
 * the interface: append a new servo at the end and add the matching row.
 * The gimbal contributes two rows; the arm contributes five more, bound to
 * TIM5 CH1..CH3 (joints 1..3) and TIM12 CH1/CH2 (yaw, gripper).
 *
 * The bank has no release call on purpose. A hobby servo only lets go when it
 * loses power, so the firmware never drives a compare back to 0 after the first
 * pulse has been written: the channel keeps its last compare value and the servo
 * keeps holding. Returning to a home position is a normal angle command from the
 * host, not an electrical release.
 */
typedef enum {
    SERVO_GIMBAL_YAW = 0,
    SERVO_GIMBAL_PITCH = 1,
    /* Arm, bottom-up: turntable, three horizontal joints, gripper. */
    SERVO_ARM_YAW = 2,
    SERVO_ARM_JOINT_1 = 3,
    SERVO_ARM_JOINT_2 = 4,
    SERVO_ARM_JOINT_3 = 5,
    SERVO_ARM_GRIPPER = 6,
    SERVO_COUNT = 7
} servo_id_t;

/** Writes every channel's power-on pulse and starts PWM, so each servo holds. */
void Servo_Init(void);

/** Writes an absolute angle in 0.01 degree units, clamped to the channel travel. */
void Servo_SetAngle(servo_id_t id, int16_t angle);

/** Writes a raw pulse width for calibration, clamped to the channel's window. */
void Servo_SetPulse(servo_id_t id, uint16_t pulse_us);

#endif /* SERVO_H */
