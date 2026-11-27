#include "host_protocol.h"
#include <float.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "Protocol requires IEEE 754 binary32");

uint16_t HostProtocol_ReadU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

uint32_t HostProtocol_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

void HostProtocol_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

void HostProtocol_WriteU32(uint8_t *data, uint32_t value)
{
    for (unsigned int i = 0; i < 4U; i++) {
        data[i] = (uint8_t)(value >> (8U * i));
    }
}

float HostProtocol_ReadFloat(const uint8_t *data)
{
    uint32_t word = HostProtocol_ReadU32(data);
    float value;
    memcpy(&value, &word, sizeof(value));
    return value;
}

void HostProtocol_WriteFloat(uint8_t *data, float value)
{
    uint32_t word;
    memcpy(&word, &value, sizeof(word));
    HostProtocol_WriteU32(data, word);
}

uint32_t HostProtocol_Crc32(const uint8_t *data, size_t size)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < size; i++) {
        crc ^= data[i];
        for (unsigned int bit = 0; bit < 8U; bit++) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return crc ^ UINT32_MAX;
}

size_t HostProtocol_Encode(uint8_t command, uint32_t sequence,
                         const uint8_t *payload, uint16_t length,
                         uint8_t *output, size_t capacity)
{
    size_t total = (size_t)length + HOST_PROTOCOL_OVERHEAD;
    if (length > HOST_PROTOCOL_MAX_PAYLOAD || output == NULL || capacity < total ||
        (length != 0U && payload == NULL)) {
        return 0;
    }
    output[0] = 0xA5;
    output[1] = 0x5A;
    output[2] = command;
    HostProtocol_WriteU16(output + 3, (uint16_t)sequence);
    HostProtocol_WriteU16(output + 5, length);
    if (length != 0U) {
        memcpy(output + HOST_PROTOCOL_HEADER_SIZE, payload, length);
    }
    size_t crc_offset = HOST_PROTOCOL_HEADER_SIZE + length;
    HostProtocol_WriteU32(output + crc_offset, HostProtocol_Crc32(output, crc_offset));
    output[crc_offset + 4U] = 0x0D;
    output[crc_offset + 5U] = 0x0A;
    return total;
}

void HostProtocol_Reset(HostParser_t *parser)
{
    /* Diagnostics survive a transport restart. */
    parser->used = 0;
}

static void DropPrefix(HostParser_t *parser, size_t count)
{
    parser->used = (uint16_t)(parser->used - count);
    memmove(parser->buffer, parser->buffer + count, parser->used);
}

static void ParseBuffered(HostParser_t *parser, HostFrameHandler_t handler, void *context)
{
    while (parser->used != 0U) {
        if (parser->buffer[0] != 0xA5 ||
            (parser->used >= 2U && parser->buffer[1] != 0x5A)) {
            DropPrefix(parser, 1);
            continue;
        }
        if (parser->used < HOST_PROTOCOL_HEADER_SIZE) {
            return;
        }
        uint16_t length = HostProtocol_ReadU16(parser->buffer + 5);
        if (length > HOST_PROTOCOL_MAX_PAYLOAD) {
            parser->format_errors++;
            DropPrefix(parser, 1);
            continue;
        }
        size_t total = length + HOST_PROTOCOL_OVERHEAD;
        if (parser->used < total) {
            return;
        }
        size_t crc_offset = HOST_PROTOCOL_HEADER_SIZE + length;
        if (parser->buffer[total - 2U] != 0x0D || parser->buffer[total - 1U] != 0x0A) {
            parser->format_errors++;
            DropPrefix(parser, 1);
            continue;
        }
        if (HostProtocol_ReadU32(parser->buffer + crc_offset) !=
            HostProtocol_Crc32(parser->buffer, crc_offset)) {
            parser->crc_errors++;
            DropPrefix(parser, 1);
            continue;
        }
        HostFrame_t frame = {
            .command = parser->buffer[2],
            .sequence = HostProtocol_ReadU16(parser->buffer + 3),
            .length = length,
            .payload = parser->buffer + HOST_PROTOCOL_HEADER_SIZE
        };
        parser->frames++;
        if (handler != NULL) {
            handler(&frame, context);
        }
        DropPrefix(parser, total);
    }
}

void HostProtocol_Expire(HostParser_t *parser, uint32_t now_ms,
                         HostFrameHandler_t handler, void *context)
{
    if (parser->used != 0U && now_ms - parser->last_byte_ms > HOST_PROTOCOL_PARTIAL_TIMEOUT_MS) {
        parser->partial_timeouts++;
        /* A corrupt length can hide a complete later frame: rescan before flushing. */
        while (parser->used != 0U) {
            DropPrefix(parser, 1);
            ParseBuffered(parser, handler, context);
        }
    }
}

void HostProtocol_Feed(HostParser_t *parser, const uint8_t *data, size_t size,
                       uint32_t now_ms, HostFrameHandler_t handler, void *context)
{
    HostProtocol_Expire(parser, now_ms, handler, context);
    for (size_t i = 0; i < size; i++) {
        /* ParseBuffered always consumes a complete maximum-sized candidate. */
        parser->buffer[parser->used++] = data[i];
        parser->last_byte_ms = now_ms;
        ParseBuffered(parser, handler, context);
    }
}
