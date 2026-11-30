#ifndef _IODEF_H_
#define _IODEF_H_

#pragma once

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

#endif // _IODEF_H_