#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HOST_PROTOCOL_MAX_PAYLOAD 256U
#define HOST_PROTOCOL_HEADER_SIZE 7U
#define HOST_PROTOCOL_OVERHEAD 13U
#define HOST_PROTOCOL_MAX_FRAME (HOST_PROTOCOL_MAX_PAYLOAD + HOST_PROTOCOL_OVERHEAD)
#define HOST_PROTOCOL_PARTIAL_TIMEOUT_MS 100U

enum {
    HOST_CMD_TARGET = 0x01,
    HOST_CMD_FEEDBACK = 0x02,
    HOST_CMD_HEARTBEAT = 0x03,     /* RDK -> H7: empty payload. */
    HOST_CMD_SESSION = 0x04,       /* Schema + reserved + RDK session ID. */
    HOST_CMD_HEARTBEAT_REPLY = 0x83,
    HOST_CMD_SESSION_REPLY = 0x84
};

typedef struct {
    uint8_t command;
    uint32_t sequence;
    uint16_t length;
    const uint8_t *payload; /* Valid only during the callback. */
} HostFrame_t;

typedef void (*HostFrameHandler_t)(const HostFrame_t *frame, void *context);

typedef struct {
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME];
    uint16_t used;
    uint32_t last_byte_ms;
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t format_errors;
    uint32_t partial_timeouts;
} HostParser_t;

uint32_t HostProtocol_Crc32(const uint8_t *data, size_t size);
size_t HostProtocol_Encode(uint8_t command, uint32_t sequence,
                         const uint8_t *payload, uint16_t length,
                         uint8_t *output, size_t capacity);
void HostProtocol_Reset(HostParser_t *parser);
void HostProtocol_Feed(HostParser_t *parser, const uint8_t *data, size_t size,
                       uint32_t now_ms, HostFrameHandler_t handler, void *context);
void HostProtocol_Expire(HostParser_t *parser, uint32_t now_ms,
                         HostFrameHandler_t handler, void *context);
uint16_t HostProtocol_ReadU16(const uint8_t *data);
uint32_t HostProtocol_ReadU32(const uint8_t *data);
float HostProtocol_ReadFloat(const uint8_t *data);
void HostProtocol_WriteU16(uint8_t *data, uint16_t value);
void HostProtocol_WriteU32(uint8_t *data, uint32_t value);
void HostProtocol_WriteFloat(uint8_t *data, float value);

#endif
