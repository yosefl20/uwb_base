#pragma once

#include <NimBLEDevice.h>

class SoulBleService : public NimBLEServerCallbacks,
                       public NimBLECharacteristicCallbacks,
                       public NimBLEDescriptorCallbacks {
public:
  SoulBleService();
  ~SoulBleService();

  bool Create(const std::string &devName);
  void Destroy();

  bool WriteData(const void *data, int len, bool notify = false,
                 bool indicate = false);

public:
  // NimBLEServerCallbacks
  void onConnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo) override;
  void onDisconnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo,
                    int reason) override;
  void onMTUChange(uint16_t MTU, NimBLEConnInfo &connInfo) override;
  uint32_t onPassKeyDisplay() override;
  void onConfirmPassKey(NimBLEConnInfo &connInfo, uint32_t pass_key) override;
  void onAuthenticationComplete(NimBLEConnInfo &connInfo) override;

public:
  // CharacteristicCallbacks
  void onRead(NimBLECharacteristic *pCharacteristic,
              NimBLEConnInfo &connInfo) override;
  void onWrite(NimBLECharacteristic *pCharacteristic,
               NimBLEConnInfo &connInfo) override;
  void onStatus(NimBLECharacteristic *pCharacteristic, int code) override;
  void onSubscribe(NimBLECharacteristic *pCharacteristic,
                   NimBLEConnInfo &connInfo, uint16_t subValue) override;

public:
  // NimBLEDescriptorCallbacks
  void onWrite(NimBLEDescriptor *pDescriptor,
               NimBLEConnInfo &connInfo) override;
  void onRead(NimBLEDescriptor *pDescriptor, NimBLEConnInfo &connInfo) override;

private:
  NimBLEServer *m_pServer;
  NimBLEService *m_pCmdService;
  NimBLEService *m_pDataService;
  NimBLEAdvertising *m_pAdvertising;

  NimBLECharacteristic *m_pResponderXCmdCharacteristic;
  NimBLECharacteristic *m_pResponderYCmdCharacteristic;

  NimBLECharacteristic *m_pRangerDataCharacteristic;

public:
  // 业务用属性，暂时先这样
  float x_axis_distance;
  float y_axis_distance;
};