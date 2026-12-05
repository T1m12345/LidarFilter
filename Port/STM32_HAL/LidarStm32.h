#ifndef LIDAR_STM32_H
#define LIDAR_STM32_H

#include "main.h"
#include "LidarScan.h"

#define LIDAR_STM32_DMA_BUFFER_SIZE 1024u

typedef struct
{
    UART_HandleTypeDef *uart;
    LidarScan *scan;
    uint8_t *buffer;
    size_t read_pos;
    uint32_t last_poll_ms;
    bool running;
} LidarStm32;

/* Zero-initialize port before first use. The buffer must be DMA-accessible
 * and non-cacheable when D-cache is enabled. Configure RX DMA Circular. */
HAL_StatusTypeDef LidarStm32_Start(LidarStm32 *port, UART_HandleTypeDef *uart,
                                 LidarScan *scan,
                                 uint8_t buffer[LIDAR_STM32_DMA_BUFFER_SIZE]);
/* Call in the foreground at least every 20 ms at 115200 baud. */
HAL_StatusTypeDef LidarStm32_Poll(LidarStm32 *port);
HAL_StatusTypeDef LidarStm32_Stop(LidarStm32 *port);

#endif
