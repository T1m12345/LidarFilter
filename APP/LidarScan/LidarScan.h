#ifndef LIDAR_SCAN_H
#define LIDAR_SCAN_H

#include "Obstacle.h"
#include "YDLidar.h"

#define LIDAR_SCAN_BATCH_TURNS 5u//一次扫描的圈数
#define LIDAR_SCAN_MIN_MATCHES 3u//至少需要命中的圈数
#define LIDAR_SCAN_MATCH_ANGLE_DEG 3.0f//最多允许的偏差
#define LIDAR_SCAN_MATCH_RANGE_MM 80.0f

#if LIDAR_SCAN_MIN_MATCHES == 0 || LIDAR_SCAN_MIN_MATCHES > LIDAR_SCAN_BATCH_TURNS || \
    LIDAR_SCAN_BATCH_TURNS > 8
#error Invalid LiDAR scan consensus turn counts
#endif

typedef struct
{
    unsigned int target_count;
    ObstacleTarget target[OBSTACLE_TARGET_COUNT];
    unsigned int matched_turns[OBSTACLE_TARGET_COUNT];
} LidarScanResult;

typedef struct
{
    YDLidar lidar;
    ObstacleFilter filter;
    LidarScanResult result;
    ObstacleTarget history[OBSTACLE_TARGET_COUNT][LIDAR_SCAN_BATCH_TURNS];
    unsigned int turns_collected;
    bool active;
    bool have_scan_start;
    bool scan_bad;
    bool ready;
} LidarScan;

bool LidarScan_Init(LidarScan *scan, const ObstacleConfig *config);
/* Start a fresh capture after successful Init, ignoring any partial turn. */
void LidarScan_Start(LidarScan *scan);
void LidarScan_Stop(LidarScan *scan);
/* Run Start, Stop, Feed and TakeResult from the same foreground context. */
void LidarScan_Feed(LidarScan *scan, const uint8_t *bytes, size_t length);
/* Copies the latest completed batch once, including zero confirmed targets. */
bool LidarScan_TakeResult(LidarScan *scan, LidarScanResult *result);

#endif
