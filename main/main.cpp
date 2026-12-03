#include <chrono>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 0)
#include "esp_mac.h"
#endif

#include "iodef.h"

#include "button.hpp"
#include "neopixel.hpp"
#include "task.hpp"

#include "battery.h"
#include "ble_module.hpp"
#include "uwb_ranging.hpp"

using namespace std::chrono_literals;

static const char *TAG = "app_main";

static void blink_pgm_led(int count, int duration_ms);
static void main_loop(SoulBleService *bleService, espp::Button &aux_button);

extern "C" void app_main(void) {

  ESP_LOGI(TAG, "Setup");

  // 初始化GPIO
#if ENABLE_LED_PGM
  // init gpio
  ESP_LOGI(TAG, "Init GPIO for Prod Board");
  {
    // output
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << IO_LED_PGM) | (1ULL << IO_POWER_EN);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
  }
  gpio_set_level(IO_POWER_EN, 1);
  gpio_set_level(IO_LED_PGM, 0);
#endif

  // 1. 初始化 NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  // init buttons
  espp::Button aux_button({
      .name = "AUX Button",
      .gpio_num = IO_BUTTON_AUX,
      .active_level = espp::Interrupt::ActiveLevel::LOW,
      .pullup_enabled = false,
      .pulldown_enabled = false,
      .log_level = espp::Logger::Verbosity::WARN,
  });

#if ENABLE_LED_PGM
  gpio_set_level(IO_LED_PGM, 1);
#endif

  ESP_LOGI(TAG, "Starting DW3000 SS-TWR");
  ESP_ERROR_CHECK(uwb_ranging_start());

  // init ble
  ESP_LOGI(TAG, "Starting BLE");
  static SoulBleService *bleService = new SoulBleService();
  bleService->Create("RYUW_BBASE");

  std::this_thread::sleep_for(500ms);

  main_loop(bleService, aux_button);
}

void blink_pgm_led(int count, int duration_ms) {
  // 闪N下，然后熄灭
#if ENABLE_LED_PGM
  for (int i = 0; i < count; ++i) {
    gpio_set_level(IO_LED_PGM, 0);
    std::this_thread::sleep_for(1ms * duration_ms);
    gpio_set_level(IO_LED_PGM, 1);
  }
  std::this_thread::sleep_for(1ms * duration_ms);
  gpio_set_level(IO_LED_PGM, 0);
#endif
}

void main_loop(SoulBleService *bleService, espp::Button &aux_button) {

#if PROD_BOARD
  // init adc
  battery_adc_init();
  int batPercent = get_battery_percent();
  ESP_LOGI(TAG, "battery percentage: %d%%", batPercent);
#endif

  int print_stastics_countdown = 50;
  int batCheck = 0;

  ESP_LOGI(TAG, "Start");
  while (true) {

    if (aux_button.is_pressed()) {

      ESP_LOGI(TAG, "start calibrating");

#if ENABLE_LED_PGM
      gpio_set_level(IO_LED_PGM, 0);
#endif

      // 归零需要6s
      std::this_thread::sleep_for(1000ms);
#if ENABLE_LED_PGM
      gpio_set_level(IO_LED_PGM, 1);
#endif
      ESP_LOGI(TAG, "finish calibrating");
    }

#if PROD_BOARD
    if (--batCheck <= 0) {
      // 每隔60秒检查一次电池电量
      batPercent = get_battery_percent();
      batCheck = 600;
      ESP_LOGI(TAG, "battery percentage: %d%%", batPercent);
    }
#endif

    if (--print_stastics_countdown == 0) {
      print_stastics_countdown = 50;
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}