#include <chrono>
#include <cmath>
#include <inttypes.h>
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

static SoulBleService *bleService = NULL;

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
  bleService = new SoulBleService();
  bleService->Create("RYUW_LOCATOR");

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
#if UWB_RANGING_INITIATOR
  uint32_t last_position_round_id = 0;
  uint32_t last_range_round_id = 0;
#endif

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

#if UWB_RANGING_INITIATOR
    UwbRangeResult ranges[3] = {};
    size_t range_count = 0;
    if (uwb_ranging_get_results(ranges, 3, &range_count) == ESP_OK &&
        range_count == 3 && ranges[0].round_id != 0 &&
        ranges[0].round_id != last_range_round_id) {
      double distances[3] = {NAN, NAN, NAN};
      for (size_t index = 0; index < range_count; ++index) {
        if (ranges[index].responder_id >= 1 &&
            ranges[index].responder_id <= 3 && ranges[index].valid) {
          distances[ranges[index].responder_id - 1] = ranges[index].distance_m;
        }
      }
      ESP_LOGI(TAG,
               "Anchor distances: 1=%.3f m, 2=%.3f m, 3=%.3f m, round=%" PRIu32,
               distances[0], distances[1], distances[2], ranges[0].round_id);
      if (bleService) {
        char range_payload[64];
        const int length =
            snprintf(range_payload, sizeof(range_payload), "%.3f,%.3f,%.3f",
                     distances[0], distances[1], distances[2]);
        if (length > 0 && static_cast<size_t>(length) < sizeof(range_payload)) {
          bleService->WriteAnchorsData(range_payload, length, true);
        }
      }
      last_range_round_id = ranges[0].round_id;
    }

    UwbPosition position = {};
    if (uwb_ranging_get_position(&position) == ESP_OK &&
        position.round_id != 0 && position.round_id != last_position_round_id) {
      if (position.valid) {
        ESP_LOGI(TAG, "Initiator position: x=%.3f m, y=%.3f m, round=%" PRIu32,
                 position.x_m, position.y_m, position.round_id);

        if (bleService) {
          static char buf[48];
          sprintf(buf, "%.3f,%.3f", position.x_m, position.y_m);
          bleService->WritePositionData(buf, strlen(buf), true);
        }

      } else {
        ESP_LOGW(
            TAG,
            "Position skipped: incomplete or invalid ranging round=%" PRIu32,
            position.round_id);
      }
      last_position_round_id = position.round_id;
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}