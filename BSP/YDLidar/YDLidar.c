#include "YDLidar.h"

#include <math.h>
#include <string.h>

#define SCAN_HEADER_SIZE 10u
#define FULL_TURN_DEG 360.0f

static uint16_t read_le16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static int header_is_valid(const uint8_t *bytes)
{
    const uint16_t first = read_le16(bytes + 4);
    const uint16_t last = read_le16(bytes + 6);
    return bytes[3] != 0u && ((bytes[2] & 1u) == 0u || bytes[3] == 1u) &&
           (first & 1u) != 0u && (last & 1u) != 0u &&
           (first >> 1) <= 360u * 64u && (last >> 1) <= 360u * 64u;
}

static int checksum_is_valid(const uint8_t *bytes, size_t size)
{
    uint16_t checksum = 0;
    size_t i;

    for (i = 0; i < size; i += 2u)
    {
        if (i != 8u)
        {
            checksum ^= read_le16(bytes + i);
        }
    }
    return checksum == read_le16(bytes + 8);
}

static void emit_packet(const YDLidar *lidar, const uint8_t *bytes)//解包雷达扫描出的点
{
    const unsigned int count = bytes[3];
    const float first = (float)(read_le16(bytes + 4) >> 1) / 64.0f;
    const float last = (float)(read_le16(bytes + 6) >> 1) / 64.0f;
    float span = last - first;
    float step;
    unsigned int i;

    if ((bytes[2] & 1u) != 0u)
    {
        lidar->handler(lidar->context, YDLIDAR_SCAN_START, 0.0f, 0.0f);
    }
    if (span < 0.0f)
    {
        span += FULL_TURN_DEG;
    }
    step = count > 1u ? span / (float)(count - 1u) : 0.0f;
    for (i = 0; i < count; ++i)
    {
        const float range = (float)read_le16(bytes + SCAN_HEADER_SIZE + 2u * i) / 4.0f;
        float angle = first + step * (float)i;
        if (range > 0.0f)
        {
            const float correction = 21.8f * (155.3f - range) / (155.3f * range);
            angle += atanf(correction) * 57.2957795f;
        }
        while (angle >= FULL_TURN_DEG)
        {
            angle -= FULL_TURN_DEG;
        }
        if (angle < 0.0f)
        {
            angle += FULL_TURN_DEG;
        }
        lidar->handler(lidar->context, YDLIDAR_SCAN_POINT, angle, range);
    }
}

static void drain_packets(YDLidar *lidar)
{
    size_t pos = 0;
    while (pos < lidar->used)
    {
        const uint8_t *bytes = lidar->packet + pos;
        const size_t remaining = lidar->used - pos;
        size_t packet_size;

        if (bytes[0] != 0xAAu)
        {
            ++pos;
            continue;
        }
        if (remaining == 1u)
        {
            break;
        }
        if (bytes[1] != 0x55u)
        {
            ++pos;
            continue;
        }
        if (remaining < SCAN_HEADER_SIZE)
        {
            break;
        }
        if (header_is_valid(bytes))
        {
            packet_size = SCAN_HEADER_SIZE + 2u * bytes[3];
            if (remaining < packet_size)
            {
                break;
            }
            if (checksum_is_valid(bytes, packet_size))
            {
                emit_packet(lidar, bytes);
                pos += packet_size;
                continue;
            }
        }
        lidar->handler(lidar->context, YDLIDAR_SCAN_ERROR, 0.0f, 0.0f);
        ++pos;
    }
    if (pos != 0u)
    {
        lidar->used -= pos;
        if (lidar->used != 0u)
        {
            memmove(lidar->packet, lidar->packet + pos, lidar->used);
        }
    }
}

void YDLidar_Init(YDLidar *lidar, YDLidarHandler handler, void *context)
{
    lidar->used = 0;
    lidar->handler = handler;
    lidar->context = context;
}

void YDLidar_Feed(YDLidar *lidar, const uint8_t *bytes, size_t length)
{
    if (lidar->handler == NULL)
    {
        return;
    }
    while (length > 0u)
    {
        const size_t room = sizeof(lidar->packet) - lidar->used;
        const size_t copy = length < room ? length : room;

        memcpy(lidar->packet + lidar->used, bytes, copy);
        lidar->used += copy;
        bytes += copy;
        length -= copy;
        drain_packets(lidar);
    }
}
