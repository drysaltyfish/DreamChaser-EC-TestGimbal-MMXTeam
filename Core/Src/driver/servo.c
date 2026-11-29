#include "driver/servo.h"

#include <stddef.h>

#include "app/app_config.h"
#include "main.h"

/*
 * The channel table is the entire configuration of the servo bank: one row per
 * servo. Adding a servo is one row here plus one id in servo.h - the timer,
 * channel, travel, pulse endpoints and direction all come from the row.
 *
 * This board drives both gimbal axes from TIM1 on APB2. The clock tree is
 * 72 MHz SYSCLK with APB2 undivided, so the timer counts at 72 MHz and
 * PSC = 72-1 gives the 1 us tick every row below assumes. Copying the 84-1 or
 * 168-1 prescaler of another board onto it would move the refresh rate away
 * from 50 Hz, so the prescaler belongs to the timer configuration (TestGimbal.ioc),
 * not to this table.
 *
 * A row states two different things, and they must not be confused:
 *
 *   angle_min/angle_max + pulse_min_us/pulse_max_us
 *       the calibration: the pulses this servo reaches at the ends of its own
 *       stroke. The angle scale (microseconds per 0.01 degree) is derived from
 *       the pair, so editing them rescales every angle command on the channel.
 *       They describe the servo, not the machine.
 *
 *   travel_min_us/travel_max_us
 *       the window this *linkage* may be driven with before it hits the frame.
 *       The numbers sit in app_config.h next to the gimbal angle limits,
 *       because they belong to the machine. Every write is clamped to it, so
 *       even a mis-tuned angle limit cannot drive the mechanism into its stop.
 *
 * Both rows still use the servo's own 500..2500 us stroke: no linkage on this
 * bench has been measured yet, so nothing is taken away from it. Narrow the
 * windows in app_config.h once a stop is known (the reference machine cuts yaw
 * at 2100 us because the camera head reaches the frame).
 *
 *   initial_pulse_us
 *       the pulse written once at power-on, clamped to the travel window. It
 *       holds the mechanism at a known pose from the first PWM period instead
 *       of leaving it limp until the host sends a command. Each row may name a
 *       different value; both rows use SERVO_INITIAL_PULSE_US today.
 */
typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t channel;
    uint16_t initial_pulse_us; /* power-on hold, clamped to the travel window */
    int16_t angle_min; /* 0.01 degree units, may be negative */
    int16_t angle_max;
    uint16_t pulse_min_us;
    uint16_t pulse_max_us;
    uint16_t travel_min_us;
    uint16_t travel_max_us;
    bool inverted; /* swaps the pulse direction against the angle */
} ServoChannel;

static const ServoChannel s_servos[SERVO_COUNT] = {
    [SERVO_GIMBAL_YAW] =
        {
            .htim = &htim1,
            .channel = TIM_CHANNEL_1,
            .initial_pulse_us = SERVO_INITIAL_PULSE_US,
            .angle_min = -9000,
            .angle_max = 9000,
            .pulse_min_us = SERVO_PULSE_MIN_US,
            .pulse_max_us = SERVO_PULSE_MAX_US,
            .travel_min_us = APP_SERVO_YAW_PULSE_MIN_US,
            .travel_max_us = APP_SERVO_YAW_PULSE_MAX_US,
            .inverted = false,
        },
    [SERVO_GIMBAL_PITCH] =
        {
            .htim = &htim1,
            .channel = TIM_CHANNEL_2,
            .initial_pulse_us = SERVO_INITIAL_PULSE_US,
            .angle_min = 0,
            .angle_max = 9000,
            .pulse_min_us = SERVO_PULSE_MIN_US,
            .pulse_max_us = SERVO_PULSE_MAX_US,
            .travel_min_us = APP_SERVO_PITCH_PULSE_MIN_US,
            .travel_max_us = APP_SERVO_PITCH_PULSE_MAX_US,
            .inverted = false,
        },
};

static const ServoChannel* ChannelOf(servo_id_t id) {
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return NULL;
    }
    return &s_servos[id];
}

/* The mechanical window has the last word: whatever the angle scale produced,
 * nothing outside what the linkage allows leaves this module. */
static uint16_t ClampTravel(const ServoChannel* servo, int32_t pulse_us) {
    if (pulse_us < (int32_t)servo->travel_min_us) {
        return servo->travel_min_us;
    }
    if (pulse_us > (int32_t)servo->travel_max_us) {
        return servo->travel_max_us;
    }
    return (uint16_t)pulse_us;
}

/* Linear map from the servo travel onto its pulse range (the calibration), then
 * clamped to the mechanical window. A zero-width travel degenerates to the
 * minimum pulse instead of dividing by zero. */
static uint16_t AngleToPulse(const ServoChannel* servo, int16_t angle) {
    int32_t minimum = servo->angle_min;
    int32_t maximum = servo->angle_max;
    int32_t span = maximum - minimum;
    if (span <= 0) {
        return ClampTravel(servo, servo->pulse_min_us);
    }

    int32_t clamped = angle;
    if (clamped < minimum) {
        clamped = minimum;
    } else if (clamped > maximum) {
        clamped = maximum;
    }

    int32_t travelled = clamped - minimum;
    if (servo->inverted) {
        travelled = span - travelled;
    }

    int32_t pulse_span = (int32_t)servo->pulse_max_us - (int32_t)servo->pulse_min_us;
    return ClampTravel(servo, (int32_t)servo->pulse_min_us + travelled * pulse_span / span);
}

void Servo_Init(void) {
    for (uint32_t i = 0u; i < (uint32_t)SERVO_COUNT; i++) {
        const ServoChannel* servo = &s_servos[i];
        if (servo->htim == NULL) {
            /* A row without a timer (declared but unwired); nothing to start. */
            continue;
        }
        /* Start on the row's power-on pulse, not on 0%: the mechanism is held
         * from the first PWM period, and the clamp keeps a bad row value from
         * driving the linkage past its window. */
        __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, ClampTravel(servo, servo->initial_pulse_us));
        if (HAL_TIM_PWM_Start(servo->htim, servo->channel) != HAL_OK) {
            Error_Handler();
        }
    }
}

void Servo_SetAngle(servo_id_t id, int16_t angle) {
    const ServoChannel* servo = ChannelOf(id);
    if (servo == NULL || servo->htim == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, AngleToPulse(servo, angle));
}

void Servo_SetPulse(servo_id_t id, uint16_t pulse_us) {
    const ServoChannel* servo = ChannelOf(id);
    if (servo == NULL || servo->htim == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, ClampTravel(servo, pulse_us));
}
