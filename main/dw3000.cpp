#include "dw3000.hpp"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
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

esp_err_t Dw3000::readRegister(uint32_t register_id, uint16_t offset,
                               uint8_t *data, size_t length) {
  if (data == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  return transferRegister(register_id, offset, data, nullptr, length);
}

esp_err_t Dw3000::writeRegister(uint32_t register_id, uint16_t offset,
                                const uint8_t *data, size_t length) {
  if (data == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  return transferRegister(register_id, offset, nullptr, data, length);
}

esp_err_t Dw3000::readRegister8(uint32_t register_id, uint16_t offset,
                                uint8_t &value) {
  return readRegister(register_id, offset, &value, sizeof(value));
}

esp_err_t Dw3000::readRegister16(uint32_t register_id, uint16_t offset,
                                 uint16_t &value) {
  uint8_t data[2] = {};
  const esp_err_t err = readRegister(register_id, offset, data, sizeof(data));
  if (err == ESP_OK) {
    value =
        static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
  }
  return err;
}

esp_err_t Dw3000::readRegister32(uint32_t register_id, uint16_t offset,
                                 uint32_t &value) {
  uint8_t data[REGISTER_WORD_LENGTH] = {};
  const esp_err_t err = readRegister(register_id, offset, data, sizeof(data));
  if (err == ESP_OK) {
    value = static_cast<uint32_t>(data[0]) |
            (static_cast<uint32_t>(data[1]) << 8) |
            (static_cast<uint32_t>(data[2]) << 16) |
            (static_cast<uint32_t>(data[3]) << 24);
  }
  return err;
}

esp_err_t Dw3000::writeRegister8(uint32_t register_id, uint16_t offset,
                                 uint8_t value) {
  return writeRegister(register_id, offset, &value, sizeof(value));
}

esp_err_t Dw3000::writeRegister16(uint32_t register_id, uint16_t offset,
                                  uint16_t value) {
  const uint8_t data[] = {static_cast<uint8_t>(value),
                          static_cast<uint8_t>(value >> 8)};
  return writeRegister(register_id, offset, data, sizeof(data));
}

esp_err_t Dw3000::writeRegister32(uint32_t register_id, uint16_t offset,
                                  uint32_t value) {
  const uint8_t data[] = {
      static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
      static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
  return writeRegister(register_id, offset, data, sizeof(data));
}

esp_err_t Dw3000::readDeviceId(uint32_t &device_id) {
  uint8_t data[DEVICE_ID_LENGTH] = {};
  const esp_err_t err = readRegister(REG_DEVICE_ID, 0, data, sizeof(data));
  if (err != ESP_OK) {
    return err;
  }

  device_id = static_cast<uint32_t>(data[0]) |
              (static_cast<uint32_t>(data[1]) << 8) |
              (static_cast<uint32_t>(data[2]) << 16) |
              (static_cast<uint32_t>(data[3]) << 24);
  return ESP_OK;
}

esp_err_t Dw3000::readSystemStatus(uint32_t &status) {
  return readRegister32(REG_SYS_STATUS, 0, status);
}

esp_err_t Dw3000::readSystemStatusHigh(uint32_t &status) {
  return readRegister32(REG_SYS_STATUS_HI, 0, status);
}

esp_err_t Dw3000::clearSystemStatus(uint32_t mask) {
  return writeRegister32(REG_SYS_STATUS, 0, mask);
}

esp_err_t Dw3000::clearSystemStatusHigh(uint32_t mask) {
  return writeRegister32(REG_SYS_STATUS_HI, 0, mask);
}

esp_err_t Dw3000::forceTrxOff() { return sendFastCommand(CMD_TXRXOFF); }

esp_err_t Dw3000::startTx() { return sendFastCommand(CMD_TX); }

esp_err_t Dw3000::startRx() { return sendFastCommand(CMD_RX); }

esp_err_t Dw3000::sendFastCommand(uint8_t command) {
  if (device_handle_ == nullptr || command > 0x1F) {
    return ESP_ERR_INVALID_ARG;
  }

  const uint8_t header = static_cast<uint8_t>((command << 1) | 0x01);
  return write(&header, sizeof(header));
}

esp_err_t Dw3000::transferRegister(uint32_t register_id, uint16_t offset,
                                   uint8_t *read_data,
                                   const uint8_t *write_data, size_t length) {
  const uint64_t address = static_cast<uint64_t>(register_id) + offset;
  if (device_handle_ == nullptr || offset > 0x7F ||
      (register_id & 0xFFE0FF80U) != 0 || (address & 0xFFE0FF80ULL) != 0 ||
      length == 0 || length > SIZE_MAX / 8 ||
      ((read_data == nullptr) == (write_data == nullptr))) {
    return ESP_ERR_INVALID_ARG;
  }

  const uint16_t register_file = (address >> 16) & 0x1F;
  const uint16_t register_offset = address & 0x7F;
  const uint16_t mode = write_data != nullptr ? 0x8000 : 0x0000;
  const uint16_t encoded_address =
      (register_file << 9) | (register_offset << 2);
  uint8_t header[2] = {
      static_cast<uint8_t>((mode | encoded_address) >> 8),
      static_cast<uint8_t>(encoded_address | (mode & 0x03)),
  };
  const size_t header_length = register_offset == 0 ? 1 : 2;
  if (header_length == 2) {
    header[0] |= 0x40;
  }

  esp_err_t err = spi_device_acquire_bus(device_handle_, portMAX_DELAY);
  if (err != ESP_OK) {
    return err;
  }

  spi_transaction_t header_transaction = {};
  header_transaction.flags = SPI_TRANS_CS_KEEP_ACTIVE;
  header_transaction.length = header_length * 8;
  header_transaction.tx_buffer = header;
  err = spi_device_transmit(device_handle_, &header_transaction);

  if (err == ESP_OK) {
    spi_transaction_t data_transaction = {};
    data_transaction.length = length * 8;
    data_transaction.tx_buffer = write_data;
    data_transaction.rx_buffer = read_data;
    err = spi_device_transmit(device_handle_, &data_transaction);
  }

  spi_device_release_bus(device_handle_);
  return err;
}