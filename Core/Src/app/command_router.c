#include "app/command_router.h"

#include <stddef.h>

#include "app/motion_runtime.h"
#include "app/telemetry.h"
#include "app/tx_queue.h"
#include "protocol/protocol_messages.h"

static void SendFrame(proto_link_t link, const ProtoFrame* frame) {
    (void)TxQueue_Send(link, frame);
}

void CommandRouter_SendError(proto_link_t link, uint8_t code, uint8_t detail) {
    MotionRuntime_NoteError();

    ProtoFrame frame;
    Protocol_MakeError(&frame, code, detail);
    SendFrame(link, &frame);
}

static void SendAck(proto_link_t link, uint8_t command, uint8_t seq, uint8_t flags) {
    ProtoFrame frame;
    Protocol_MakeAck(&frame, command, seq, flags);
    SendFrame(link, &frame);
}

static void SendNackBusy(proto_link_t link, uint8_t command, uint8_t seq, uint8_t owner) {
    ProtoFrame frame;
    Protocol_MakeNackBusy(&frame, command, seq, owner);
    SendFrame(link, &frame);
}

static void SendNackSeqLost(proto_link_t link, uint8_t command, uint8_t expected_seq) {
    ProtoFrame frame;
    Protocol_MakeNackSeqLost(&frame, command, expected_seq);
    SendFrame(link, &frame);
}

static void ReplyPositionMotion(proto_link_t link, uint8_t command, uint8_t seq, const MotionOutcome* outcome) {
    switch (outcome->result) {
    case MOTION_RESULT_ACCEPTED:
    case MOTION_RESULT_DUPLICATE:
        SendAck(link, command, seq, outcome->ack_flags);
        break;

    case MOTION_RESULT_BUSY:
        SendNackBusy(link, command, seq, outcome->owner);
        break;

    case MOTION_RESULT_SEQ_LOST:
        SendNackSeqLost(link, command, outcome->expected_seq);
        break;

    default:
        CommandRouter_SendError(link, PROTO_ERROR_STATE, command);
        break;
    }
}

static void HandleSetTarget(proto_link_t link, const ProtoFrame* frame, uint32_t now) {
    ProtoSetTarget message;

    if (!Protocol_ParseSetTarget(frame, &message)) {
        CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
        return;
    }
    MotionOutcome outcome = MotionRuntime_SetTarget(message.seq, message.pan, message.tilt, now);
    ReplyPositionMotion(link, frame->cmd, message.seq, &outcome);
}

static void HandleSetDelta(proto_link_t link, const ProtoFrame* frame, uint32_t now) {
    ProtoSetDelta message;

    if (!Protocol_ParseSetDelta(frame, &message)) {
        CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
        return;
    }
    MotionOutcome outcome = MotionRuntime_SetDelta(message.seq, message.delta_pan, message.delta_tilt, now);
    ReplyPositionMotion(link, frame->cmd, message.seq, &outcome);
}

static void HandleSetTargetStream(proto_link_t link, const ProtoFrame* frame, uint32_t now) {
    ProtoSetTargetStream message;

    if (!Protocol_ParseSetTargetStream(frame, &message)) {
        CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
        return;
    }
    GimbalPoint points[PROTO_STREAM_MAX];
    for (uint8_t i = 0u; i < message.count; i++) {
        points[i].pan = message.pan[i];
        points[i].tilt = message.tilt[i];
    }

    MotionOutcome outcome = MotionRuntime_SetPath(message.seq, points, message.count, now);
    ReplyPositionMotion(link, frame->cmd, message.seq, &outcome);
}

/* CUSTOM_MESSAGE is relayed unchanged to the other link on the reference
 * machine. This board has only the PI endpoint, so the relay has no
 * destination and the frame is accepted and dropped. Refusing it would tell a
 * client that a command it may legitimately send is invalid. */
static void HandleCustomMessage(proto_link_t link, const ProtoFrame* frame) {
    (void)link;
    (void)frame;
}

static void HandleSetMode(proto_link_t link, const ProtoFrame* frame, uint32_t now) {
    uint8_t mode;

    if (!Protocol_ParseSetMode(frame, &mode)) {
        CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
        return;
    }

    if (mode == PROTO_MODE_GIMBAL_TRACKING && link != PROTO_LINK_PI) {
        CommandRouter_SendError(link, PROTO_ERROR_WRONG_LINK, frame->cmd);
        return;
    }

    /* Mode values carry a link: the Pi tracks the gimbal. A mismatch is a
     * wrong-link error, not a state error, because the command can never be
     * valid on this endpoint. */
    if (mode == PROTO_MODE_ARM && link != PROTO_LINK_BT) {
        CommandRouter_SendError(link, PROTO_ERROR_WRONG_LINK, frame->cmd);
        return;
    }

    if (mode == PROTO_MODE_EMERGENCY_STOP) {
        MotionRuntime_EmergencyStop();
        Telemetry_SendStatuses(now);
        return;
    }

    MotionModeOutcome outcome = MotionRuntime_SetMode(link, mode, now);
    switch (outcome.result) {
    case ARBITER_MODE_OK:
        SendAck(link, frame->cmd, 0u, PROTO_ACK_ACCEPTED);
        break;

    case ARBITER_MODE_BUSY:
        SendNackBusy(link, frame->cmd, 0u, outcome.owner);
        break;

    case ARBITER_MODE_DENIED:
        CommandRouter_SendError(link, PROTO_ERROR_STATE, frame->cmd);
        break;

    default:
        CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
        break;
    }
}

static bool CommandAllowedOnLink(proto_link_t link, uint8_t command) {
    if (link == PROTO_LINK_PI) {
        return command == PROTO_CMD_SET_TARGET || command == PROTO_CMD_SET_DELTA ||
               command == PROTO_CMD_SET_TARGET_STREAM || command == PROTO_CMD_CUSTOM_MESSAGE ||
               command == PROTO_CMD_SET_MODE || command == PROTO_CMD_HEARTBEAT;
    }
    if (link == PROTO_LINK_BT) {
        return command == PROTO_CMD_SET_VELOCITY || command == PROTO_CMD_SET_ARM_ANGLES ||
               command == PROTO_CMD_GET_ARM_POSITIONS || command == PROTO_CMD_SET_MODE ||
               command == PROTO_CMD_CUSTOM_MESSAGE || command == PROTO_CMD_HEARTBEAT;
    }
    return false;
}

/* Reserved and undefined command codes are errors regardless of the link; only
 * a known command sent to the wrong link is WRONG_LINK. */
static bool CommandKnown(uint8_t command) {
    switch (command) {
    case PROTO_CMD_SET_TARGET:
    case PROTO_CMD_SET_DELTA:
    case PROTO_CMD_SET_VELOCITY:
    case PROTO_CMD_SET_MODE:
    case PROTO_CMD_SET_TARGET_STREAM:
    case PROTO_CMD_CUSTOM_MESSAGE:
    case PROTO_CMD_SET_ARM_ANGLES:
    case PROTO_CMD_GET_ARM_POSITIONS:
    case PROTO_CMD_HEARTBEAT:
        return true;
    default:
        return false;
    }
}

void CommandRouter_HandleFrame(proto_link_t link, const ProtoFrame* frame, uint32_t now) {
    if (frame == NULL) {
        return;
    }
    if (!CommandKnown(frame->cmd)) {
        CommandRouter_SendError(link, PROTO_ERROR_UNKNOWN_CMD, frame->cmd);
        return;
    }
    if (!CommandAllowedOnLink(link, frame->cmd)) {
        CommandRouter_SendError(link, PROTO_ERROR_WRONG_LINK, frame->cmd);
        return;
    }

    switch (frame->cmd) {
    case PROTO_CMD_HEARTBEAT:
        if (frame->data_len != 0u) {
            CommandRouter_SendError(link, PROTO_ERROR_FRAME, frame->cmd);
            break;
        }
        MotionRuntime_NoteHeartbeat(link, now);
        break;

    case PROTO_CMD_SET_TARGET:
        HandleSetTarget(link, frame, now);
        break;

    case PROTO_CMD_SET_DELTA:
        HandleSetDelta(link, frame, now);
        break;

    case PROTO_CMD_SET_TARGET_STREAM:
        HandleSetTargetStream(link, frame, now);
        break;

    case PROTO_CMD_CUSTOM_MESSAGE:
        HandleCustomMessage(link, frame);
        break;

    case PROTO_CMD_SET_MODE:
        HandleSetMode(link, frame, now);
        break;

    default:
        CommandRouter_SendError(link, PROTO_ERROR_UNKNOWN_CMD, frame->cmd);
        break;
    }
}
