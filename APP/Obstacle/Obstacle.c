#include "Obstacle.h"

#include <string.h>

static float abs_value(float value)
{
    return value < 0.0f ? -value : value;
}

static float angle_delta(float angle, float start_angle)
{
    float delta = angle - start_angle;
    while (delta < 0.0f)
    {
        delta += 360.0f;
    }
    while (delta >= 360.0f)
    {
        delta -= 360.0f;
    }
    return delta;
}

static float signed_angle(float angle)
{
    return angle_delta(angle, -180.0f) - 180.0f;
}

static bool window_is_valid(const ObstacleWindow *window)
{
    float width;
    if (!(window->angle_start_deg >= -180.0f && window->angle_start_deg <= 180.0f &&
          window->angle_end_deg >= -180.0f && window->angle_end_deg <= 180.0f))
    {
        return false;
    }
    width = angle_delta(window->angle_end_deg, window->angle_start_deg);
    return width > 0.0f && width <= 180.0f &&
           window->range_min_mm >= 0.0f && window->range_max_mm > window->range_min_mm &&
           window->range_max_mm <= 1000000.0f &&
           window->max_angle_gap_deg > 0.0f && window->max_angle_gap_deg <= width &&
           window->max_range_gap_mm > 0.0f && window->max_range_gap_mm <= 1000000.0f &&
           window->min_points != 0u;
}

static bool points_are_close(const ObstacleWindow *window, float angle_gap, float range_gap)
{
    return abs_value(angle_gap) <= window->max_angle_gap_deg &&
           abs_value(range_gap) <= window->max_range_gap_mm;
}

static void add_to_group(ObstacleGroup *group, float angle, float range)
{
    if (group->count == 0u)
    {
        group->first_angle = angle;
        group->first_range = range;
        group->min_angle = angle;
        group->max_angle = angle;
        group->nearest_angle = angle;
        group->min_range = range;
        group->max_range = range;
        group->angle_sum = 0.0f;
    }
    if (angle < group->min_angle) { group->min_angle = angle; }
    if (angle > group->max_angle) { group->max_angle = angle; }
    if (range < group->min_range)
    {
        group->min_range = range;
        group->nearest_angle = angle;
    }
    if (range > group->max_range) { group->max_range = range; }
    group->last_angle = angle;
    group->last_range = range;
    group->angle_sum += angle;
    ++group->count;
}

static void keep_best(ObstacleGroup *best, const ObstacleGroup *group)
{
    if (group->count > best->count ||
        (group->count != 0u && group->count == best->count &&
         group->min_range < best->min_range))
    {
        *best = *group;
    }
}

bool Obstacle_Init(ObstacleFilter *filter, const ObstacleConfig *config)
{
    const ObstacleWindow *a = &config->window[0];
    const ObstacleWindow *b = &config->window[1];

    if (!(config->yaw_offset_deg >= -360.0f && config->yaw_offset_deg <= 360.0f) ||
        !window_is_valid(a) || !window_is_valid(b) ||
        angle_delta(b->angle_start_deg, a->angle_start_deg) <=
            angle_delta(a->angle_end_deg, a->angle_start_deg) ||
        angle_delta(a->angle_start_deg, b->angle_start_deg) <=
            angle_delta(b->angle_end_deg, b->angle_start_deg))
    {
        return false;
    }
    filter->config = *config;
    Obstacle_BeginScan(filter);
    return true;
}

void Obstacle_BeginScan(ObstacleFilter *filter)
{
    memset(filter->state, 0, sizeof(filter->state));
}

void Obstacle_AddPoint(ObstacleFilter *filter, float angle_deg, float range_mm)//输入筛选范围
{
    unsigned int i;
    float car_angle;

    if (!(range_mm > 0.0f && angle_deg >= -360.0f && angle_deg <= 360.0f))
    {
        return;
    }
    car_angle = (filter->config.reverse_angle ? -angle_deg : angle_deg) +
                filter->config.yaw_offset_deg;

    for (i = 0; i < OBSTACLE_TARGET_COUNT; ++i)
    {
        const ObstacleWindow *window = &filter->config.window[i];
        ObstacleWindowState *state = &filter->state[i];
        ObstacleGroup *current = &state->current;
        const float local_angle = angle_delta(car_angle, window->angle_start_deg);
        const float width = angle_delta(window->angle_end_deg, window->angle_start_deg);

        if (local_angle > width ||
            !(range_mm >= window->range_min_mm && range_mm <= window->range_max_mm))
        {
            continue;
        }
        if (current->count != 0u &&
            !points_are_close(window, local_angle - current->last_angle,
                              range_mm - current->last_range))
        {
            if (state->first.count == 0u)
            {
                state->first = *current;
            }
            else
            {
                keep_best(&state->best, current);
            }
            current->count = 0u;
        }
        add_to_group(current, local_angle, range_mm);
    }
}

static ObstacleGroup best_group(const ObstacleWindow *window, const ObstacleWindowState *state)
{
    ObstacleGroup best = state->best;
    ObstacleGroup last = state->current;
    const ObstacleGroup *first = &state->first;

    /* An object at the scan boundary can appear at both ends of one scan. */
    if (first->count != 0u &&
        points_are_close(window, first->first_angle - last.last_angle,
                         first->first_range - last.last_range))
    {
        if (first->min_angle < last.min_angle) { last.min_angle = first->min_angle; }
        if (first->max_angle > last.max_angle) { last.max_angle = first->max_angle; }
        if (first->min_range < last.min_range)
        {
            last.min_range = first->min_range;
            last.nearest_angle = first->nearest_angle;
        }
        if (first->max_range > last.max_range) { last.max_range = first->max_range; }
        last.count += first->count;
        last.angle_sum += first->angle_sum;
    }
    else
    {
        keep_best(&best, first);
    }
    keep_best(&best, &last);
    return best;
}

unsigned int Obstacle_EndScan(const ObstacleFilter *filter,
                              ObstacleTarget targets[OBSTACLE_TARGET_COUNT])
{
    unsigned int i;
    unsigned int found = 0;
    for (i = 0; i < OBSTACLE_TARGET_COUNT; ++i)
    {
        const ObstacleWindow *window = &filter->config.window[i];
        const ObstacleGroup group = best_group(window, &filter->state[i]);
        ObstacleTarget result = {0};
        if (group.count >= window->min_points)
        {
            result.valid = true;
            result.angle_start_deg = signed_angle(window->angle_start_deg + group.min_angle);
            result.angle_end_deg = signed_angle(window->angle_start_deg + group.max_angle);
            result.direction_deg = signed_angle(window->angle_start_deg +
                                                group.angle_sum / (float)group.count);
            result.surface_nearest_angle_deg = signed_angle(window->angle_start_deg +
                                                            group.nearest_angle);
            result.surface_nearest_mm = group.min_range;
            result.surface_farthest_mm = group.max_range;
            result.point_count = group.count;
            ++found;
        }
        targets[i] = result;
    }
    return found;
}
