#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>
#include <stdint.h>

#define OBSTACLE_TARGET_COUNT 2u

typedef struct
{
    float angle_start_deg;
    float angle_end_deg;
    float range_min_mm;
    float range_max_mm;
    float max_angle_gap_deg;
    float max_range_gap_mm;
    uint16_t min_points;
} ObstacleWindow;

typedef struct
{
    /* car_angle = (reverse_angle ? -lidar_angle : lidar_angle) + yaw_offset */
    float yaw_offset_deg;
    bool reverse_angle;
    ObstacleWindow window[OBSTACLE_TARGET_COUNT];
} ObstacleConfig;

typedef struct
{
    bool valid;
    float angle_start_deg;
    float angle_end_deg;
    float direction_deg;
    float surface_nearest_angle_deg;
    float surface_nearest_mm;
    float surface_farthest_mm;
    uint32_t point_count;
} ObstacleTarget;

/* Storage for one point group. Callers can allocate ObstacleFilter statically. */
typedef struct
{
    uint32_t count;
    float first_angle;
    float first_range;
    float last_angle;
    float last_range;
    float min_angle;
    float max_angle;
    float nearest_angle;
    float min_range;
    float max_range;
    float angle_sum;
} ObstacleGroup;

typedef struct
{
    ObstacleGroup first;
    ObstacleGroup current;
    ObstacleGroup best;
} ObstacleWindowState;

typedef struct
{
    ObstacleConfig config;
    ObstacleWindowState state[OBSTACLE_TARGET_COUNT];
} ObstacleFilter;

/* Two disjoint angular windows, each 0 < width <= 180 degrees. */
bool Obstacle_Init(ObstacleFilter *filter, const ObstacleConfig *config);
void Obstacle_BeginScan(ObstacleFilter *filter);
/* Feed in scan order. Input angle may be signed or unsigned degrees. */
void Obstacle_AddPoint(ObstacleFilter *filter, float angle_deg, float range_mm);
/* Returns the number of valid target slots. Slots follow config.window order. */
unsigned int Obstacle_EndScan(const ObstacleFilter *filter,
                              ObstacleTarget targets[OBSTACLE_TARGET_COUNT]);

#endif
