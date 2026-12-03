#ifndef _IODEF_H_
#define _IODEF_H_

#pragma once

#include "driver/gpio.h"
#include "esp_log.h"

#define PROD_BOARD 1

#define SDCARD_MOUNT_POINT "/sdcard"

#if PROD_BOARD

#define ENABLE_WS2812 0      // 开启WS2812支持
#define ENABLE_LED_PGM 1     // 开启可编程LED支持
#define ENABLE_SD_MMC 0      // 开启SD卡支持
#define ENABLE_REAL_BMI270 0 // 开启IMU支持
#define ENABLE_ESP_NOW 0     // 开启ESP-NOW支持
#define ENABLE_SPI 1         // 开启SPI支持

// INPUT
#define IO_IMU_INT1 GPIO_NUM_21
#define IO_BUTTON_AUX GPIO_NUM_0
#define IO_VBAT_ADC GPIO_NUM_8

#define BAT_ADC_UNIT ADC_UNIT_1
#define BAT_ADC_CHANNEL ADC_CHANNEL_7
#define BAT_ADC_ATTEN ADC_ATTEN_DB_6
#define BAT_ADC_BITWIDTH ADC_BITWIDTH_12 // 默认 12 位分辨率

// OUTPUT
#define IO_WS2812_GPIO (-1)
#define IO_LED_PGM GPIO_NUM_14
#define IO_POWER_EN GPIO_NUM_17

// SD CARD
#define IO_SD_CMD GPIO_NUM_5
#define IO_SD_CLK GPIO_NUM_6
#define IO_SD_D0 GPIO_NUM_7

// SPIOUT
#define SPI2_CS_1 GPIO_NUM_10
#define SPI2_CS_2 GPIO_NUM_9
#define SPI2_MOSI GPIO_NUM_11
#define SPI2_SCLK GPIO_NUM_12
#define SPI2_MISO GPIO_NUM_13

// I2C
#define I2C_NUM_PORT I2C_NUM_0
#define I2C_IO_SDA GPIO_NUM_47
#define I2C_IO_SCL GPIO_NUM_48

#endif

// UWB role: 1 = initiator, 0 = responder
#define UWB_RANGING_INITIATOR 1
// 移动端 ID：仅用于区分事务，多移动端的避碰调度需要另行实现。
#define UWB_INITIATOR_ID 1
// 每个基站分别设置为 1、2、3；同一区域的基站 ID 不得重复。
#define UWB_RESPONDER_ID 1
// 三站定位时按 ID 1、2、3 分别关联原点、X+ 轴和 Y+ 轴基站。
// #define UWB_RESPONDER_IDS {1, 2, 3}
#define UWB_RESPONDER_IDS {1}

// 三基站坐标：基站 1 为原点，基站 2 位于 X+ 轴，基站 3 位于 Y+ 轴。
// 请改成实际的 O-B2 和 O-B3 距离，单位为米。
#define UWB_RESPONDER_2_X_DISTANCE_M 5.0
#define UWB_RESPONDER_3_Y_DISTANCE_M 5.0

// DW3000 hardware configuration
#define DW3000_GPIO_IRQ (-1)
#define DW3000_GPIO_RESET (-1)
#define DW3000_GPIO_WAKEUP (-1)
#define DW3000_SPI_MOSI SPI2_MOSI
#define DW3000_SPI_MISO SPI2_MISO
#define DW3000_SPI_CLK SPI2_SCLK
#define DW3000_SPI_CS SPI2_CS_1
#define DW3000_SPI_MAX_MHZ 10
#define DW3000_SPI_TRACE 0

#endif // _IODEF_H_