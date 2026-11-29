#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

#include "protocol/protocol_defs.h"

/**
 * Periodic status reporting.
 *
 * The Pi link receives READY and GIMBAL_STATUS. GIMBAL_STATUS is sent when the
 * arbitration state changes and periodically otherwise, so a client that stops
 * listening is not flooded but a client that reconnects resynchronises within
 * one period.
 */
void Telemetry_Task(void* argument);

/** Sends READY on one link. */
void Telemetry_SendReady(proto_link_t link);

/** Sends every status frame this board has, for example right after an emergency stop. */
void Telemetry_SendStatuses(uint32_t now);

void Telemetry_SendGimbalStatus(uint32_t now);

#endif /* TELEMETRY_H */
