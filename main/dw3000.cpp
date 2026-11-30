#include "dw3000.hpp"

#include "driver/gpio.h"
#include "iodef.h"

std::mutex Dw3000::bus_mutex_;
size_t Dw3000::bus_users_ = 0;
bool Dw3000::bus_initialized_ = false;

Dw3000::Dw3000(ChipSelect chip_select, int clock_speed_hz)
    : chip_select_gpio_(chip_select == ChipSelect::CS1 ? SPI2_CS_1 : SPI2_CS_2),
      clock_speed_hz_(clock_speed_hz) {}

Dw3000::~Dw3000() { deinit(); }

esp_err_t Dw3000::init() {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (device_handle_ != nullptr) {
    return ESP_OK;
  }
  if (clock_speed_hz_ <= 0) {
    return ESP_ERR_INVALID_ARG;
  }

  if (!bus_initialized_) {
    spi_bus_config_t bus_config = {};
    bus_config.mosi_io_num = SPI2_MOSI;
    bus_config.miso_io_num = SPI2_MISO;
    bus_config.sclk_io_num = SPI2_SCLK;
    bus_config.quadwp_io_num = -1;
    bus_config.quadhd_io_num = -1;

    const esp_err_t err =
        spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
      return err;
    }
    bus_initialized_ = true;
  }

  spi_device_interface_config_t device_config = {};
  device_config.clock_speed_hz = clock_speed_hz_;
  device_config.mode = 0;
  device_config.queue_size = 1;
  device_config.spics_io_num = chip_select_gpio_;
  const esp_err_t err =
      spi_bus_add_device(SPI2_HOST, &device_config, &device_handle_);
  if (err != ESP_OK) {
    if (bus_users_ == 0) {
      spi_bus_free(SPI2_HOST);
      bus_initialized_ = false;
    }
    return err;
  }

  ++bus_users_;
  return ESP_OK;
}

esp_err_t Dw3000::deinit() {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (device_handle_ == nullptr) {
    return ESP_OK;
  }

  const esp_err_t remove_err = spi_bus_remove_device(device_handle_);
  if (remove_err != ESP_OK) {
    return remove_err;
  }
  device_handle_ = nullptr;
  --bus_users_;

  if (bus_users_ == 0 && bus_initialized_) {
    const esp_err_t free_err = spi_bus_free(SPI2_HOST);
    if (free_err == ESP_OK) {
      bus_initialized_ = false;
    }
    return free_err;
  }

  return ESP_OK;
}

esp_err_t Dw3000::transfer(const uint8_t *tx_data, uint8_t *rx_data,
                           size_t length) {
  if (device_handle_ == nullptr || length == 0 ||
      (tx_data == nullptr && rx_data == nullptr)) {
    return ESP_ERR_INVALID_ARG;
  }

  spi_transaction_t transaction = {};
  transaction.length = length * 8;
  transaction.tx_buffer = tx_data;
  transaction.rx_buffer = rx_data;
  return spi_device_transmit(device_handle_, &transaction);
}

esp_err_t Dw3000::write(const uint8_t *data, size_t length) {
  if (data == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  return transfer(data, nullptr, length);
}

esp_err_t Dw3000::read(uint8_t *data, size_t length) {
  if (data == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  return transfer(nullptr, data, length);
}