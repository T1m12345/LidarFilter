#include "LidarScan.h"

static void handle_lidar_event(void *context, YDLidarEvent event,
                               float angle_deg, float range_mm)
{
    LidarScan *scan = (LidarScan *)context;

    switch (event)
    {
    case YDLIDAR_SCAN_START:
        if (scan->have_scan_start && !scan->scan_bad)
        {
            scan->result.target_count = Obstacle_EndScan(&scan->filter, scan->result.target);
            scan->ready = true;
        }
        Obstacle_BeginScan(&scan->filter);
        scan->have_scan_start = true;
        scan->scan_bad = false;
        break;
    case YDLIDAR_SCAN_POINT:
        if (scan->have_scan_start && !scan->scan_bad)
        {
            Obstacle_AddPoint(&scan->filter, angle_deg, range_mm);
        }
        break;
    case YDLIDAR_SCAN_ERROR:
        scan->scan_bad = true;
        break;
    }
}

bool LidarScan_Init(LidarScan *scan, const ObstacleConfig *config)
{
    LidarScan_Stop(scan);
    return Obstacle_Init(&scan->filter, config);
}

void LidarScan_Start(LidarScan *scan)
{
    YDLidar_Init(&scan->lidar, handle_lidar_event, scan);
    scan->have_scan_start = false;
    scan->scan_bad = false;
    scan->ready = false;
    scan->active = true;
}

void LidarScan_Stop(LidarScan *scan)
{
    scan->active = false;
    scan->ready = false;
}

void LidarScan_Feed(LidarScan *scan, const uint8_t *bytes, size_t length)
{
    if (scan->active)
    {
        YDLidar_Feed(&scan->lidar, bytes, length);
    }
}

bool LidarScan_TakeResult(LidarScan *scan, LidarScanResult *result)            //扫描得到的点组
{
    if (!scan->ready)
    {

        return false;
    }
    *result = scan->result;
    scan->ready = false;
    return true;
}
