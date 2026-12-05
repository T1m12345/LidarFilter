# STM32 双圆柱雷达筛选

适用于 YDLIDAR X3 / X3 Pro 的 115200、8N1 单通道扫描数据。模块在两个角度窗口内分别筛选点组，累积多圈后返回重复出现的候选。方向以车头为 0°，输出范围为 −180° 到 +180°（不含 +180°）。表面距离单位为毫米。

| 目录 | 用途 |
| --- | --- |
| `BSP/YDLidar` | 标准 C 串口流解包、异或校验、角度校正和距离换算 |
| `APP/Obstacle` | 标准 C 筛选。可独立接收角度和距离，无需串口或 HAL |
| `APP/LidarScan` | 按需采集，按多圈命中次数确认每个窗口的候选 |
| `Port/STM32_HAL` | 经典 STM32Cube HAL 的 UART 循环 DMA 接入 |

## 接入 STM32Cube HAL

1. 在 Keil 或 CubeIDE 加入四个目录里的四个 `.c` 文件，并把四个目录加入头文件搜索路径。使用 GCC 时，如果链接阶段找不到 `atanf`，加入数学库 `-lm`。
2. 在目标工程配置专用 UART 为 115200、8N1。配置 RX DMA 为 Circular、外设与内存数据宽度为 Byte、内存地址递增，保留 CubeMX 生成的 UART 和 DMA 中断处理。例程通过前台轮询读取 DMA 位置，无需自定义 UART 接收回调。
3. 传入实际串口句柄。DMA 缓冲区须位于对应 DMA 可访问的 RAM。开启 D-cache 的芯片须将接收缓冲区放到非缓存区。若使用标准外设库、LL 或新版 HAL 接口，可以保留前三个模块，用自己的串口接收驱动在主循环调用 `LidarScan_Feed()`。从中断接收时，先缓存字节，再由主循环喂给模块。
4. 雷达需处于实际输出扫描数据的工作状态。供电、电平、启动和电机控制按你的雷达转接板接线。示例从 UART 接收已在输出的扫描流。

## 主循环接入示例

根据实测修改两个窗口。下面的数值仅用于说明，示例假设雷达原始 0° 对准车头且顺时针为正。`yaw_offset_deg` 用于补偿安装偏角，`reverse_angle` 用于翻转正负方向。每个角度窗口沿角度递增方向定义，允许跨 ±180°，两个窗口需分开。`target[0]` 和 `target[1]` 分别对应两个窗口。

```c
#include "LidarStm32.h"
#include "usart.h"

static LidarScan lidar_scan;
static LidarStm32 lidar_port;
static uint8_t lidar_rx[LIDAR_STM32_DMA_BUFFER_SIZE];
static const ObstacleConfig obstacle_config = {
    .yaw_offset_deg = 0.0f,
    .reverse_angle = false,
    .window = {
        {
            .angle_start_deg = -45.0f, .angle_end_deg = -5.0f,
            .range_min_mm = 200.0f, .range_max_mm = 1500.0f,
            .max_angle_gap_deg = 3.0f, .max_range_gap_mm = 80.0f,
            .min_points = 3
        },
        {
            .angle_start_deg = 5.0f, .angle_end_deg = 45.0f,
            .range_min_mm = 200.0f, .range_max_mm = 1500.0f,
            .max_angle_gap_deg = 3.0f, .max_range_gap_mm = 80.0f,
            .min_points = 3
        }
    }
};

/* 在主循环处理扫描请求时调用一次。huart5 按板子实际接线替换。 */
HAL_StatusTypeDef StartObstacleScan(void)
{
    if (lidar_port.running)
    {
        return HAL_BUSY;
    }
    if (!LidarScan_Init(&lidar_scan, &obstacle_config))
    {
        return HAL_ERROR;
    }
    return LidarStm32_Start(&lidar_port, &huart5, &lidar_scan, lidar_rx);
}

/* 扫描期间在 while (1) 反复调用，建议间隔不超过 20 ms。 */
HAL_StatusTypeDef PollObstacleScan(LidarScanResult *result, bool *found_both)
{
    HAL_StatusTypeDef status = LidarStm32_Poll(&lidar_port);
    *found_both = false;

    if (status == HAL_OK && LidarScan_TakeResult(&lidar_scan, result) &&
        result->target_count == OBSTACLE_TARGET_COUNT)
    {
        status = LidarStm32_Stop(&lidar_port);
        *found_both = (status == HAL_OK);
    }
    return status;
}
```

启动前扫描时，在按键事件后调用 `StartObstacleScan()`，成功后保持车辆处于等待状态，等 `found_both` 为真再进入行驶任务。应用可用 `HAL_GetTick()` 设定总等待时限，超时或 `HAL_ERROR` 时调用 `LidarStm32_Stop()` 并处理失败。`HAL_TIMEOUT` 表示本次轮询间隔过长，模块已开始重新同步，并重新统计多圈结果。

## 多圈确认结果

默认每累计 5 圈正常结束的扫描，发布一批结果。每个窗口每圈最多贡献一个候选，候选的位置取这一圈点组的最近表面回波。每个窗口分别寻找出现圈数最多的一组回波，同组任意两圈的回波角度差须不超过 3°，距离差须不超过 80 mm。至少命中 3 圈才把该窗口标记为有效。正常但漏检的圈计入 5 圈，已检测到坏包的圈跳过。可在 `APP/LidarScan/LidarScan.h` 修改圈数、命中要求以及角度和距离容差，角度和距离容差须大于 0。

`LidarScan_TakeResult()` 返回 `true` 表示拿到新一批结果。`matched_turns[i]` 是窗口 i 中相互接近的最多圈数。`target[i].valid` 为真时，`surface_nearest_angle_deg` 和 `surface_nearest_mm` 是同一个实测回波的角度和距离。其余点组字段也来自该回波所在的一圈。

## 用已解码的点验证筛选

独立使用 `Obstacle.c/.h` 时，先调用 `Obstacle_Init()`，每圈依次调用 `Obstacle_BeginScan()`、按扫描顺序反复调用 `Obstacle_AddPoint(&filter, angle_deg, range_mm)`，最后调用 `Obstacle_EndScan()`。用导出数据时，先确认角度参考方向，并统一距离到毫米。筛选会忽略距离 0，按相邻点的角度差和距离差分组，再选每个窗口里点数最多的一组。

输出的 `direction_deg` 是点组代表方向，`surface_nearest_mm` 是最近的圆柱表面回波。圆心坐标需要额外拟合。如果雷达安装位置偏离小车参考点，表面距离仍以雷达为原点。

协议参考见 [YDLidar-SDK Communication Protocol](https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/YDLidar-SDK-Communication-Protocol.md)。
