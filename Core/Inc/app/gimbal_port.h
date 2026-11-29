#ifndef GIMBAL_PORT_H
#define GIMBAL_PORT_H

#include <stdint.h>

/**
 * Seam between the gimbal model and the servo bank.
 *
 * The model in motion/gimbal.c works in 0.01 degree units and knows nothing
 * about timers; the servo bank in driver/servo.c owns the timers, the pulse
 * endpoints and the direction. This module only maps the two gimbal axes onto
 * their servo ids, so a second actuator (the arm) gets its own port of the same
 * shape instead of a second copy of the pulse arithmetic.
 *
 * There is no disable call: not writing leaves the channel on its last compare
 * value, so the axis holds. A servo only lets go when it loses power.
 */
void GimbalPort_Init(void);

/**
 * Writes the two axis positions, in 0.01 degree units.
 *
 * Called with the motion-runtime mutex held. Keep this non-blocking and do not
 * call back into MotionRuntime from here.
 */
void GimbalPort_Write(int16_t pan, int16_t tilt);

#endif /* GIMBAL_PORT_H */
