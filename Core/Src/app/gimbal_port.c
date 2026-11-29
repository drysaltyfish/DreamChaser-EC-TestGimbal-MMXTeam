#include "app/gimbal_port.h"

#include "driver/servo.h"

void GimbalPort_Init(void) { Servo_Init(); }

void GimbalPort_Write(int16_t pan, int16_t tilt) {
    Servo_SetAngle(SERVO_GIMBAL_YAW, pan);
    Servo_SetAngle(SERVO_GIMBAL_PITCH, tilt);
}
