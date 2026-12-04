#include "ble_module.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "esp_log.h"
#include "iodef.h"
#include "uwb_ranging.hpp"

#define BLE_SERVER_NAME "EEG-DEV"

static const char *TAG = "ble_module";

// control service
#define CMD_SERVICE_UUID "0001"
#define CMD_CONFIG_CHAR_UUID "0002"
#define CMD_OTA_CHAR_UUID "0003"
#define CMD_MODE_CHAR_UUID "0004"
#define CMD_WIFI_CHAR_UUID "0005"
#define CMD_IMU_CHAR_UUID "0006"
#define CMD_EEG_CHAR_UUID "0007"
#define CMD_UPLOAD_CHAR_UUID "0008"
#define CMD_EXPLORE_CHAR_UUID "0009"
#define CMD_PLAY_MUSIC_CHAR_UUID "000A"
#define CMD_STOP_MUSIC_CHAR_UUID "000B"
#define CMD_DOWNLOAD_FILE_CHAR_UUID "000C"
#define CMD_LIST_MODES_CHAR_UUID "000D"
#define CMD_SET_MODE_CHAR_UUID "000E"

// UWB ranger
#define CMD_SET_UWB_RANGER_ENABLE_CHAR_UUID "0011"
#define CMD_SET_UWB_ANCHOR_CONFIG_CHAR_UUID "0012"

// data service
#define DUMMY_SERVICE_UUID "0001"
#define DATA_SERVICE_UUID "0002"
#define DATA_GENERAL_EVENT_CHAR_UUID "0003"
#define DATA_EEG_CHAR_UUID "0004"
#define DATA_HEART_RATE_CHAR_UUID "0005"
#define DATA_IMU_CHAR_UUID "0006"
#define DATA_BATTERY_CHAR_UUID "0007"
#define DATA_DEVINFO_CHAR_UUID "0008"
#define DATA_FILELIST_CHAR_UUID "0009"
#define DATA_FILE_CONTENT_CHAR_UUID "000A"
#define DATA_MODE_LIST_CHAR_UUID "000B"
#define DATA_UWB_RANGER_POS_CHAR_UUID "0011"
#define DATA_UWB_ANCHORS_CHAR_UUID "0012"

SoulBleService::SoulBleService()
    : m_pServer(NULL), m_pCmdService(NULL), m_pDataService(NULL),
      m_pAdvertising(NULL), m_pSetUwbRangerEnableCharacteristic(NULL),
      m_pAnchorConfigCharacteristic(NULL), m_pRangerDataCharacteristic(NULL),
      m_pAnchorDataCharacteristic(NULL) {}

SoulBleService::~SoulBleService() { Destroy(); }

bool SoulBleService::Create(const std::string &devName) {

  ESP_LOGI(TAG, "Initializing NimBLE");
  if (!NimBLEDevice::init(devName)) {
    ESP_LOGE(TAG, "NimBLE initialization failed");
    return false;
  }
  ESP_LOGI(TAG, "NimBLE host synchronized");

  m_pServer = NimBLEDevice::createServer();
  if (m_pServer == nullptr) {
    ESP_LOGE(TAG, "Failed to create GATT server");
    return false;
  }
  m_pServer->setCallbacks(this);
  ESP_LOGI(TAG, "GATT server created");

  m_pCmdService = m_pServer->createService(CMD_SERVICE_UUID);
  if (m_pCmdService == nullptr) {
    ESP_LOGE(TAG, "Failed to create command service");
    return false;
  }
  ESP_LOGI(TAG, "Command service created");

  m_pSetUwbRangerEnableCharacteristic = m_pCmdService->createCharacteristic(
      CMD_SET_UWB_RANGER_ENABLE_CHAR_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
          NIMBLE_PROPERTY::READ_ENC | NIMBLE_PROPERTY::WRITE_ENC);
  m_pSetUwbRangerEnableCharacteristic->setCallbacks(this);

  m_pAnchorConfigCharacteristic = m_pCmdService->createCharacteristic(
      CMD_SET_UWB_ANCHOR_CONFIG_CHAR_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
          NIMBLE_PROPERTY::READ_ENC | NIMBLE_PROPERTY::WRITE_ENC);
  m_pAnchorConfigCharacteristic->setCallbacks(this);

  m_pDataService = m_pServer->createService(DATA_SERVICE_UUID);
  if (m_pDataService == nullptr) {
    ESP_LOGE(TAG, "Failed to create data service");
    return false;
  }
  ESP_LOGI(TAG, "Data service created");

  m_pRangerDataCharacteristic = m_pDataService->createCharacteristic(
      DATA_UWB_RANGER_POS_CHAR_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  m_pRangerDataCharacteristic->setCallbacks(this);

  m_pAnchorDataCharacteristic = m_pDataService->createCharacteristic(
      DATA_UWB_ANCHORS_CHAR_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  m_pAnchorDataCharacteristic->setCallbacks(this);

  // Create an advertising instance and add the services to the advertised data
  m_pAdvertising = NimBLEDevice::getAdvertising();
  m_pAdvertising->addServiceUUID(m_pCmdService->getUUID());
  m_pAdvertising->addServiceUUID(m_pDataService->getUUID());
  m_pAdvertising->enableScanResponse(true);
  m_pAdvertising->start();

  ESP_LOGI(TAG, "BLE advertising started");
  return true;
}

void SoulBleService::Destroy() {}

// NimBLEServerCallbacks
void SoulBleService::onConnect(NimBLEServer *pServer,
                               NimBLEConnInfo &connInfo) {
  printf("Client connected:\n%s", connInfo.toString().c_str());

  /**
   *  We can use the connection handle here to ask for different connection
   * parameters. Args: connection handle, min connection interval, max
   * connection interval latency, supervision timeout. Units; Min/Max
   * Intervals: 1.25 millisecond increments. Latency: number of intervals
   * allowed to skip. Timeout: 10 millisecond increments.
   */
  pServer->updateConnParams(connInfo.getConnHandle(), 24, 48, 0, 180);
}

void SoulBleService::onDisconnect(NimBLEServer *pServer,
                                  NimBLEConnInfo &connInfo, int reason) {
  printf("Client disconnected - start advertising\n");
  NimBLEDevice::startAdvertising();
}

void SoulBleService::onMTUChange(uint16_t MTU, NimBLEConnInfo &connInfo) {
  printf("MTU updated: %u for connection ID: %u\n", MTU,
         connInfo.getConnHandle());
}

/********************* Security handled here *********************/
uint32_t SoulBleService::onPassKeyDisplay() {
  printf("Server Passkey Display\n");
  /**
   * This should return a random 6 digit number for security
   *  or make your own static passkey as done here.
   */
  return 123456;
}

void SoulBleService::onConfirmPassKey(NimBLEConnInfo &connInfo,
                                      uint32_t pass_key) {
  printf("The passkey YES/NO number: %" PRIu32 "\n", pass_key);
  /** Inject false if passkeys don't match. */
  NimBLEDevice::injectConfirmPasskey(connInfo, true);
}

void SoulBleService::onAuthenticationComplete(NimBLEConnInfo &connInfo) {
  /** Check that encryption was successful, if not we disconnect the client */
  if (!connInfo.isEncrypted()) {
    NimBLEDevice::getServer()->disconnect(connInfo.getConnHandle());
    printf("Encrypt connection failed - disconnecting client\n");
    return;
  }

  printf("Secured connection to: %s\n",
         connInfo.getAddress().toString().c_str());
}

void SoulBleService::onRead(NimBLECharacteristic *pCharacteristic,
                            NimBLEConnInfo &connInfo) {
  if (pCharacteristic == m_pAnchorConfigCharacteristic) {
    char payload[96] = {};
    size_t used = 0;
    for (uint8_t id = 1; id <= 3; ++id) {
      UwbAnchorConfig anchor = {};
      if (uwb_ranging_get_anchor(id, &anchor) != ESP_OK) {
        continue;
      }
      const int written = snprintf(
          payload + used, sizeof(payload) - used, "%s%u,%.6f,%.6f,%.6f",
          used == 0 ? "" : "\n", anchor.id, static_cast<double>(anchor.x_m),
          static_cast<double>(anchor.y_m), static_cast<double>(anchor.z_m));
      if (written < 0 ||
          static_cast<size_t>(written) >= sizeof(payload) - used) {
        break;
      }
      used += static_cast<size_t>(written);
    }
    pCharacteristic->setValue(reinterpret_cast<const uint8_t *>(payload), used);
  }
  printf("%s : onRead(), value: %s\n",
         pCharacteristic->getUUID().toString().c_str(),
         pCharacteristic->getValue().c_str());
}

void SoulBleService::onWrite(NimBLECharacteristic *pCharacteristic,
                             NimBLEConnInfo &connInfo) {
  printf("%s : onWrite(), value: %s\n",
         pCharacteristic->getUUID().toString().c_str(),
         pCharacteristic->getValue().c_str());

  if (pCharacteristic == m_pAnchorConfigCharacteristic) {
    const std::string value = pCharacteristic->getValue();
    if (value.empty() || value.find('\0') != std::string::npos) {
      ESP_LOGW(TAG, "Invalid anchor config text");
      return;
    }
    char *cursor = nullptr;
    char *end = nullptr;
    errno = 0;
    const unsigned long id = strtoul(value.c_str(), &cursor, 10);
    if (cursor == value.c_str() || errno == ERANGE || id == 0 || id > 255 ||
        *cursor != ',') {
      ESP_LOGW(TAG, "Invalid anchor config; expected id,x,y,z");
      return;
    }
    UwbAnchorConfig anchor = {};
    anchor.id = static_cast<uint8_t>(id);
    float *coordinates[] = {&anchor.x_m, &anchor.y_m, &anchor.z_m};
    for (float *coordinate : coordinates) {
      const char *start = cursor + 1;
      errno = 0;
      const float parsed = strtof(start, &end);
      if (end == start || errno == ERANGE || !std::isfinite(parsed)) {
        ESP_LOGW(TAG, "Invalid anchor coordinate");
        return;
      }
      *coordinate = parsed;
      cursor = end;
      if (coordinate != coordinates[2]) {
        if (*cursor != ',') {
          ESP_LOGW(TAG, "Invalid anchor config; expected id,x,y,z");
          return;
        }
      } else if (*cursor != '\0') {
        ESP_LOGW(TAG, "Unexpected trailing data in anchor config");
        return;
      }
    }
    const esp_err_t err = uwb_ranging_set_anchor(&anchor);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Anchor config rejected: id=%u err=%s", anchor.id,
               esp_err_to_name(err));
    } else {
      ESP_LOGI(TAG, "Anchor configured: id=%u x=%.3f y=%.3f z=%.3f", anchor.id,
               static_cast<double>(anchor.x_m), static_cast<double>(anchor.y_m),
               static_cast<double>(anchor.z_m));
    }
  } else if (pCharacteristic == m_pSetUwbRangerEnableCharacteristic) {
    // TODO: 设置使能
  }
}

/**
 *  The value returned in code is the NimBLE host return code.
 */
void SoulBleService::onStatus(NimBLECharacteristic *pCharacteristic, int code) {
  // printf("Notification/Indication return code: %d, %s\n", code,
  //        NimBLEUtils::returnCodeToString(code));
}

/** Peer subscribed to notifications/indications */
void SoulBleService::onSubscribe(NimBLECharacteristic *pCharacteristic,
                                 NimBLEConnInfo &connInfo, uint16_t subValue) {
  std::string str = "Client ID: ";
  str += connInfo.getConnHandle();
  str += " Address: ";
  str += connInfo.getAddress().toString();
  if (subValue == 0) {
    str += " Unsubscribed to ";
  } else if (subValue == 1) {
    str += " Subscribed to notifications for ";
  } else if (subValue == 2) {
    str += " Subscribed to indications for ";
  } else if (subValue == 3) {
    str += " Subscribed to notifications and indications for ";
  }
  str += std::string(pCharacteristic->getUUID());

  printf("%s\n", str.c_str());
}

void SoulBleService::onWrite(NimBLEDescriptor *pDescriptor,
                             NimBLEConnInfo &connInfo) {
  std::string dscVal = pDescriptor->getValue();
  printf("Descriptor written value: %s\n", dscVal.c_str());
}

void SoulBleService::onRead(NimBLEDescriptor *pDescriptor,
                            NimBLEConnInfo &connInfo) {
  printf("%s Descriptor read\n", pDescriptor->getUUID().toString().c_str());
}

bool SoulBleService::WritePositionData(const void *data, int len, bool notify,
                                       bool indicate) {

  NimBLEService *pSvc = m_pDataService;
  if (pSvc) {
    NimBLECharacteristic *pChr = m_pRangerDataCharacteristic;
    if (pChr) {
      pChr->setValue((const uint8_t *)data, len);
      if (notify && m_pServer->getConnectedCount()) {
        pChr->notify();
      }
      // 暂不支持indicator
      // if (indicate && m_pServer->getConnectedCount()) {
      //   pChr->indicate();
      //   m_indicatingChar = pChr;
      //   if (xSemaphoreTake(m_txSemaphore, pdMS_TO_TICKS(5000)) != pdTRUE) {
      //     ESP_LOGE(TAG, "Indicate ACK 超时，可能连接断开");
      //     return false;
      //   }
      // }
      return true;
    }
  }

  return false;
}

bool SoulBleService::WriteAnchorsData(const void *data, int len, bool notify,
                                      bool indicate) {

  NimBLEService *pSvc = m_pDataService;
  if (pSvc) {
    NimBLECharacteristic *pChr = m_pAnchorDataCharacteristic;
    if (pChr) {
      pChr->setValue((const uint8_t *)data, len);
      if (notify && m_pServer->getConnectedCount()) {
        pChr->notify();
      }
      // 暂不支持indicator
      // if (indicate && m_pServer->getConnectedCount()) {
      //   pChr->indicate();
      //   m_indicatingChar = pChr;
      //   if (xSemaphoreTake(m_txSemaphore, pdMS_TO_TICKS(5000)) != pdTRUE) {
      //     ESP_LOGE(TAG, "Indicate ACK 超时，可能连接断开");
      //     return false;
      //   }
      // }
      return true;
    }
  }

  return false;
}