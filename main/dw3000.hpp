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

  static constexpr uint32_t REG_DEVICE_ID = 0x00000000;
  static constexpr uint32_t REG_SYS_STATUS = 0x00000044;
  static constexpr uint32_t REG_SYS_STATUS_HI = 0x00000048;
  static constexpr uint32_t SYS_STATUS_SPICRCE_MASK = 1U << 2;
  static constexpr size_t DEVICE_ID_LENGTH = 4;
  static constexpr size_t REGISTER_WORD_LENGTH = 4;

  static constexpr uint8_t CMD_TX = 0x01;
  static constexpr uint8_t CMD_RX = 0x02;
  static constexpr uint8_t CMD_TXRXOFF = 0x00;

  explicit Dw3000(ChipSelect chip_select, int clock_speed_hz = 10000000);
  ~Dw3000();

  Dw3000(const Dw3000 &) = delete;
  Dw3000 &operator=(const Dw3000 &) = delete;

  esp_err_t init();
  esp_err_t deinit();

  esp_err_t transfer(const uint8_t *tx_data, uint8_t *rx_data, size_t length);
  esp_err_t write(const uint8_t *data, size_t length);
  esp_err_t read(uint8_t *data, size_t length);

  esp_err_t readRegister(uint32_t register_id, uint16_t offset, uint8_t *data,
                         size_t length);
  esp_err_t writeRegister(uint32_t register_id, uint16_t offset,
                          const uint8_t *data, size_t length);
  esp_err_t readRegister8(uint32_t register_id, uint16_t offset,
                          uint8_t &value);
  esp_err_t readRegister16(uint32_t register_id, uint16_t offset,
                           uint16_t &value);
  esp_err_t readRegister32(uint32_t register_id, uint16_t offset,
                           uint32_t &value);
  esp_err_t writeRegister8(uint32_t register_id, uint16_t offset,
                           uint8_t value);
  esp_err_t writeRegister16(uint32_t register_id, uint16_t offset,
                            uint16_t value);
  esp_err_t writeRegister32(uint32_t register_id, uint16_t offset,
                            uint32_t value);
  esp_err_t readDeviceId(uint32_t &device_id);
  esp_err_t readSystemStatus(uint32_t &status);
  esp_err_t readSystemStatusHigh(uint32_t &status);
  esp_err_t clearSystemStatus(uint32_t mask);
  esp_err_t clearSystemStatusHigh(uint32_t mask);
  esp_err_t forceTrxOff();
  esp_err_t startTx();
  esp_err_t startRx();

private:
  esp_err_t transferRegister(uint32_t register_id, uint16_t offset,
                             uint8_t *read_data, const uint8_t *write_data,
                             size_t length);
  esp_err_t sendFastCommand(uint8_t command);

  static std::mutex bus_mutex_;
  static size_t bus_users_;
  static bool bus_initialized_;

  int chip_select_gpio_;
  int clock_speed_hz_;
  spi_device_handle_t device_handle_ = nullptr;
};