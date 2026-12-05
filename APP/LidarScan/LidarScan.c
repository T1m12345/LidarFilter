#include "LidarScan.h"

#include <math.h>

static float angle_gap(float angle_a, float angle_b)
{
    float gap = fabsf(angle_a - angle_b);
    if (gap > 180.0f)
    {
        gap = 360.0f - gap;
    }
    return gap;
}

static unsigned int select_target(const ObstacleTarget history[LIDAR_SCAN_BATCH_TURNS],
                                  ObstacleTarget *target)
{
    unsigned int compatible[LIDAR_SCAN_BATCH_TURNS] = {0};
    float pair_score[LIDAR_SCAN_BATCH_TURNS][LIDAR_SCAN_BATCH_TURNS] = {{0}};
    unsigned int valid_mask = 0;
    unsigned int best_mask = 0;
    unsigned int best_count = 0;
    unsigned int mask;
    unsigned int i;
    unsigned int j;
    ObstacleTarget empty = {0};

    *target = empty;
    for (i = 0; i < LIDAR_SCAN_BATCH_TURNS; ++i)
    {
        if (!history[i].valid)
        {
            continue;
        }
        valid_mask |= 1u << i;
        compatible[i] = 1u << i;

        for (j = 0; j < i; ++j)
        {
            float angle_difference;
            float range_difference;

            if (!history[j].valid)
            {
                continue;
            }

            angle_difference = angle_gap(history[i].surface_nearest_angle_deg,
                                         history[j].surface_nearest_angle_deg);
            range_difference = fabsf(history[i].surface_nearest_mm -
                                     history[j].surface_nearest_mm);
            if (angle_difference <= LIDAR_SCAN_MATCH_ANGLE_DEG &&
                range_difference <= LIDAR_SCAN_MATCH_RANGE_MM)
            {
                compatible[i] |= 1u << j;
                compatible[j] |= 1u << i;
                pair_score[i][j] = angle_difference / LIDAR_SCAN_MATCH_ANGLE_DEG +
                                   range_difference / LIDAR_SCAN_MATCH_RANGE_MM;
                pair_score[j][i] = pair_score[i][j];
            }
        }
    }

    /* Choose the largest set where every pair is within both tolerances. */
    for (mask = valid_mask; mask != 0u; mask = (mask - 1u) & valid_mask)
    {
        unsigned int count = 0;
        for (i = 0; i < LIDAR_SCAN_BATCH_TURNS; ++i)
        {
            if ((mask & (1u << i)) == 0u)
            {
                continue;
            }
            if ((compatible[i] & mask) != mask)
            {
                count = 0;
                break;
            }
            ++count;
        }
        if (count > best_count)
        {
            best_count = count;
            best_mask = mask;
        }
    }

    if (best_count >= LIDAR_SCAN_MIN_MATCHES)
    {
        float lowest_score = 2.0f * (float)LIDAR_SCAN_BATCH_TURNS;
        for (i = 0; i < LIDAR_SCAN_BATCH_TURNS; ++i)
        {
            float score = 0.0f;
            if ((best_mask & (1u << i)) == 0u)
            {
                continue;
            }
            for (j = 0; j < LIDAR_SCAN_BATCH_TURNS; ++j)
            {
                if ((best_mask & (1u << j)) != 0u)
                {
                    score += pair_score[i][j];
                }
            }
            if (score < lowest_score)
            {
                lowest_score = score;
                *target = history[i];
            }
        }
    }
    return best_count;
}

static void finish_turn(LidarScan *scan)
{
    ObstacleTarget turn_targets[OBSTACLE_TARGET_COUNT];
    unsigned int i;

    Obstacle_EndScan(&scan->filter, turn_targets);
    for (i = 0; i < OBSTACLE_TARGET_COUNT; ++i)
    {
        scan->history[i][scan->turns_collected] = turn_targets[i];
    }

    ++scan->turns_collected;
    if (scan->turns_collected < LIDAR_SCAN_BATCH_TURNS)
    {
        return;
    }

    scan->result.target_count = 0;
    for (i = 0; i < OBSTACLE_TARGET_COUNT; ++i)
    {
        scan->result.matched_turns[i] =
            select_target(scan->history[i], &scan->result.target[i]);
        if (scan->result.target[i].valid)
        {
            ++scan->result.target_count;
        }
    }

    scan->turns_collected = 0;
    scan->ready = true;
}

static void handle_lidar_event(void *context, YDLidarEvent event,
                               float angle_deg, float range_mm)
{
    LidarScan *scan = (LidarScan *)context;

    switch (event)
    {
    case YDLIDAR_SCAN_START:
        if (scan->have_scan_start && !scan->scan_bad)
        {
            finish_turn(scan);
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
    scan->turns_collected = 0;
    scan->result.target_count = 0;
    scan->result.matched_turns[0] = 0;
    scan->result.matched_turns[1] = 0;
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
