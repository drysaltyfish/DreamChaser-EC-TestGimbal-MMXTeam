#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "main.h"

/*
 * Physical link. The Raspberry Pi owns the gimbal commands; this board has no
 * second endpoint.
 *
 * To move the link to another UART, change its extern declaration and the
 * matching APP_*_UART macro below. The DMA channel, GPIO and NVIC setup belong
 * to CubeMX (TestGimbal.ioc); nothing else in the application names a UART.
 */
extern UART_HandleTypeDef huart1;

#define APP_PI_UART (&huart1)

/* RX DMA buffer and software ring. The ring size must be a power of two.
 *
 * The link task wakes on the DMA/IDLE interrupt and drains everything available,
 * and polls at APP_LINK_POLL_MS at the latest, so the ring only has to cover one
 * poll round: 512 bytes is 44 ms of a 115200 baud line, more than four times the
 * poll period. The C8 has 20 KiB of RAM, which is why these are not the
 * reference machine's 1 KiB / 512 B. */
#define APP_LINK_DMA_RX_SIZE 256u
#define APP_LINK_RX_RING_SIZE 512u

#if (APP_LINK_RX_RING_SIZE & (APP_LINK_RX_RING_SIZE - 1u)) != 0u
#error "APP_LINK_RX_RING_SIZE must be a power of two"
#endif

#define APP_LINK_TX_TIMEOUT_MS 100u

/* Task priorities (FreeRTOS numbering: larger runs first). */
#define APP_TASK_PRIORITY_LINK 5u
#define APP_TASK_PRIORITY_COMMAND 4u
#define APP_TASK_PRIORITY_POSE 3u
#define APP_TASK_PRIORITY_TX 2u
#define APP_TASK_PRIORITY_TELEMETRY 1u

/* Task stacks, in words (4 bytes each).
 *
 * Sized from the compiler's -fstack-usage report, not guessed: the link task is
 * the deep one (a ProtoDecoder plus a whole ProtoFrame envelope, ~1.3 KiB of
 * frame chain), the other four are below 900 bytes. Each row still has at least
 * a quarter of its stack free, and configCHECK_FOR_STACK_OVERFLOW is 2, so a
 * mistake is caught at run time instead of corrupting the neighbouring task. */
#define APP_TASK_STACK_LINK 512u
#define APP_TASK_STACK_COMMAND 320u
#define APP_TASK_STACK_POSE 128u
#define APP_TASK_STACK_TX 320u
#define APP_TASK_STACK_TELEMETRY 192u

/* Queue depths.
 *
 * The command task drains a burst in a loop right after the first frame, and a
 * burst that outruns it is counted (dropped_commands) rather than silently lost,
 * so four to six slots cover a 20 ms control period at any command rate the Pi
 * can produce on a 115200 baud line. */
#define APP_COMMAND_QUEUE_DEPTH 6u
#define APP_TX_QUEUE_DEPTH 4u

/* Control loop period and protocol timeouts. */
#define APP_CONTROL_PERIOD_MS 20u
#define APP_VELOCITY_TIMEOUT_MS 300u
#define APP_HEARTBEAT_TIMEOUT_MS 500u
#define APP_TELEMETRY_PERIOD_MS 1000u
#define APP_LINK_POLL_MS 10u
#define APP_COMMAND_WAIT_MS 100u

/* Servo pulse windows: the widest pulse each linkage may be driven with before
 * it runs into the frame. This is the mechanical hard stop, written in the unit
 * the linkage was measured in; driver/servo.c clamps every write to it, so
 * neither an angle command nor a bench pulse can push past it.
 *
 * The servo itself strokes 500..2500 us (driver/servo.h). A window narrower
 * than that only takes away the end the linkage cannot use - it does not
 * rescale the angle scale, the axis simply stops short of the servo's own
 * travel. Both axes run the full stroke here: no stop has been measured on
 * this bench yet. The reference machine cuts yaw at 2100 us because its camera
 * head reaches the frame; that was a measurement of that frame, not of the
 * servo, so it is not carried over. */
#define APP_SERVO_YAW_PULSE_MIN_US 500u
#define APP_SERVO_YAW_PULSE_MAX_US 2500u
#define APP_SERVO_PITCH_PULSE_MIN_US 500u
#define APP_SERVO_PITCH_PULSE_MAX_US 2500u

/* Gimbal model: 0.01 degree units.
 *
 * The angle limits are what the pulse windows above allow, so STATUS reports a
 * position the head can actually reach and an overshooting command comes back
 * with ACK_CLAMPED instead of being silently cut by the pulse clamp. Yaw runs
 * the servo's full -90..+90 degree stroke; pitch keeps the reference model's
 * 0..+90 degree half stroke (the row's angle_min is 0). */
#define APP_GIMBAL_PAN_MIN (-9000)
#define APP_GIMBAL_PAN_MAX (9000)
#define APP_GIMBAL_TILT_MIN (0)
#define APP_GIMBAL_TILT_MAX (9000)
#define APP_GIMBAL_MAX_SPEED_LSB_PER_S 9000u
#define APP_GIMBAL_ARRIVAL_TOLERANCE_LSB 10

#endif /* APP_CONFIG_H */
