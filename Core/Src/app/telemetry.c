#include "app/telemetry.h"

#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app/app_config.h"
#include "app/motion_runtime.h"
#include "app/tx_queue.h"
#include "protocol/protocol_messages.h"

static bool s_gimbal_seen;
static ProtoGimbalStatus s_last_gimbal;
static uint32_t s_last_gimbal_ms;

void Telemetry_SendReady(proto_link_t link) {
    ProtoReady ready = {
        .version_major = PROTO_VERSION_MAJOR,
        .version_minor = PROTO_VERSION_MINOR,
        .flags = (link == PROTO_LINK_PI) ? (uint8_t)PROTO_READY_HAS_GIMBAL : 0u,
    };

    ProtoFrame frame;
    Protocol_MakeReady(&frame, &ready);
    (void)TxQueue_Send(link, &frame);
}

void Telemetry_SendGimbalStatus(uint32_t now) {
    MotionStatus status;
    MotionRuntime_GetStatus(&status, now);

    ProtoGimbalStatus message = {
        .gimbal_state = status.gimbal_state,
        .owner = status.owner,
        .pan = status.pan,
        .tilt = status.tilt,
        .error_count = status.error_count,
        .flags = status.flags,
    };

    ProtoFrame frame;
    Protocol_MakeGimbalStatus(&frame, &message);
    (void)TxQueue_Send(PROTO_LINK_PI, &frame);
}

void Telemetry_SendStatuses(uint32_t now) {
    Telemetry_SendGimbalStatus(now);
}

static bool GimbalStatusChanged(const ProtoGimbalStatus* status) {
    if (!s_gimbal_seen) {
        return true;
    }
    return status->gimbal_state != s_last_gimbal.gimbal_state || status->owner != s_last_gimbal.owner ||
           status->flags != s_last_gimbal.flags;
}

void Telemetry_Task(void* argument) {
    (void)argument;

    uint32_t now = HAL_GetTick();
    Telemetry_SendReady(PROTO_LINK_PI);
    Telemetry_SendGimbalStatus(now);
    s_last_gimbal_ms = now;

    for (;;) {
        now = HAL_GetTick();

        ProtoGimbalStatus gimbal;
        MotionStatus status;
        MotionRuntime_GetStatus(&status, now);

        gimbal = (ProtoGimbalStatus){
            .gimbal_state = status.gimbal_state,
            .owner = status.owner,
            .pan = status.pan,
            .tilt = status.tilt,
            .error_count = status.error_count,
            .flags = status.flags,
        };

        bool gimbal_due = (uint32_t)(now - s_last_gimbal_ms) >= APP_TELEMETRY_PERIOD_MS;
        if (GimbalStatusChanged(&gimbal) || gimbal_due) {
            Telemetry_SendGimbalStatus(now);
            s_last_gimbal = gimbal;
            s_last_gimbal_ms = now;
            s_gimbal_seen = true;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
