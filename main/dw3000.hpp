#pragma once

#include <mutex>
#include <stddef.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "esp_err.h"

class Dw3000 {
public:
  enum class ChipSelect {
    CS1,
    CS2,
  };

  explicit Dw3000(ChipSelect chip_select, int clock_speed_hz = 10000000);
  ~Dw3000();

  Dw3000(const Dw3000 &) = delete;
  Dw3000 &operator=(const Dw3000 &) = delete;

  esp_err_t init();
  esp_err_t deinit();

  esp_err_t transfer(const uint8_t *tx_data, uint8_t *rx_data, size_t length);
  esp_err_t write(const uint8_t *data, size_t length);
  esp_err_t read(uint8_t *data, size_t length);

private:
  static std::mutex bus_mutex_;
  static size_t bus_users_;
  static bool bus_initialized_;

  int chip_select_gpio_;
  int clock_speed_hz_;
  spi_device_handle_t device_handle_ = nullptr;
};