#include "LidarStm32.h"

/* 1024 bytes at 115200 8N1 take about 89 ms. Keep margin for decoding. */
#define MAX_POLL_INTERVAL_MS 40u

HAL_StatusTypeDef LidarStm32_Start(LidarStm32 *port, UART_HandleTypeDef *uart,
                                 LidarScan *scan,
                                 uint8_t buffer[LIDAR_STM32_DMA_BUFFER_SIZE])
{
    HAL_StatusTypeDef status;

    if (port->running)
    {
        return HAL_BUSY;
    }
    if (uart == NULL || uart->hdmarx == NULL || uart->hdmarx->Init.Mode != DMA_CIRCULAR)
    {
        return HAL_ERROR;
    }
    status = HAL_UART_Receive_DMA(uart, buffer, LIDAR_STM32_DMA_BUFFER_SIZE);
    if (status == HAL_OK)
    {
        port->uart = uart;
        port->scan = scan;
        port->buffer = buffer;
        port->read_pos = 0;
        port->last_poll_ms = HAL_GetTick();
        LidarScan_Start(scan);
        port->running = true;
    }
    return status;
}

HAL_StatusTypeDef LidarStm32_Poll(LidarStm32 *port)
{
    const uint32_t now = HAL_GetTick();
    uint32_t remaining;
    size_t write_pos;

    if (!port->running)
    {
        return HAL_OK;
    }
    if (port->uart->RxState != HAL_UART_STATE_BUSY_RX ||
        HAL_UART_GetError(port->uart) != HAL_UART_ERROR_NONE)
    {
        LidarScan_Stop(port->scan);
        return HAL_ERROR;
    }

    remaining = __HAL_DMA_GET_COUNTER(port->uart->hdmarx);
    write_pos = (LIDAR_STM32_DMA_BUFFER_SIZE - remaining) % LIDAR_STM32_DMA_BUFFER_SIZE;
    if (now - port->last_poll_ms > MAX_POLL_INTERVAL_MS)
    {
        /* The write index alone cannot distinguish a wrap from no new data. */
        port->read_pos = write_pos;
        port->last_poll_ms = now;
        LidarScan_Start(port->scan);
        return HAL_TIMEOUT;
    }
    port->last_poll_ms = now;

    if (write_pos < port->read_pos)
    {
        LidarScan_Feed(port->scan, port->buffer + port->read_pos,
                       LIDAR_STM32_DMA_BUFFER_SIZE - port->read_pos);
        port->read_pos = 0;
    }
    if (write_pos > port->read_pos)
    {
        LidarScan_Feed(port->scan, port->buffer + port->read_pos, write_pos - port->read_pos);
    }
    port->read_pos = write_pos;

    if (HAL_GetTick() - now > MAX_POLL_INTERVAL_MS)
    {
        LidarScan_Start(port->scan);
        return HAL_TIMEOUT;
    }
    if (port->uart->RxState != HAL_UART_STATE_BUSY_RX ||
        HAL_UART_GetError(port->uart) != HAL_UART_ERROR_NONE)
    {
        LidarScan_Stop(port->scan);
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef LidarStm32_Stop(LidarStm32 *port)
{
    HAL_StatusTypeDef status;

    if (!port->running)
    {
        return HAL_OK;
    }
    LidarScan_Stop(port->scan);
    status = HAL_UART_DMAStop(port->uart);
    if (status == HAL_OK)
    {
        port->running = false;
    }
    return status;
}
