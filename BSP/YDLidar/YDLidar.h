#ifndef YDLIDAR_H
#define YDLIDAR_H

#include <stddef.h>
#include <stdint.h>

#define YDLIDAR_X3_BAUD_RATE 115200u
#define YDLIDAR_X3_MAX_PACKET (10u + 2u * 255u)

typedef enum
{
    YDLIDAR_SCAN_START,
    YDLIDAR_SCAN_POINT,
    YDLIDAR_SCAN_ERROR
} YDLidarEvent;

/* Scan start precedes the first point. The next scan start closes the scan.
 * Only SCAN_POINT carries angle (degrees, clockwise) and range (mm). */
typedef void (*YDLidarHandler)(void *context, YDLidarEvent event,
                              float angle_deg, float range_mm);

typedef struct
{
    uint8_t packet[YDLIDAR_X3_MAX_PACKET];
    size_t used;
    YDLidarHandler handler;
    void *context;
} YDLidar;

void YDLidar_Init(YDLidar *lidar, YDLidarHandler handler, void *context);
/* Feed in byte order from one foreground context. Any chunk length is valid. */
void YDLidar_Feed(YDLidar *lidar, const uint8_t *bytes, size_t length);

#endif
