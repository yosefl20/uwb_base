#include "uwb_ranging.hpp"

#include <cmath>
#include <inttypes.h>
#include <string.h>

#include "deca_device_api.h"
#include "deca_probe_interface.h"
#include "dw3000_deca_regs.h"
extern "C" {
#include "dw3000_hw.h"
#include "dw3000_spi.h"
}
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iodef.h"

namespace {

constexpr char TAG[] = "uwb_range";
// 四帧协议与旧版两帧协议隔离。
constexpr uint8_t kFrameMagic = 0xD5;
constexpr uint8_t kPollType = 0x01;
constexpr uint8_t kResponseType = 0x02;
constexpr uint8_t kFinalType = 0x03;
constexpr uint8_t kReportType = 0x04;
constexpr size_t kPollLength = 5;
constexpr size_t kResponseLength = 5;
constexpr size_t kFinalLength = 17;
constexpr size_t kReportLength = 10;
constexpr uint8_t kResponderIds[] = UWB_RESPONDER_IDS;
constexpr size_t kResponderCount =
    sizeof(kResponderIds) / sizeof(kResponderIds[0]);
struct AnchorConfigStorage {
  uint8_t id;
  float x_m;
  float y_m;
  float z_m;
};
AnchorConfigStorage kAnchors[] = {
    {1, 0.0, 0.0, 0.0},
    {2, 1.0, 0.0, 0.0},
    {3, 0.0, 1.0, 0.0},
};
portMUX_TYPE anchors_mutex = portMUX_INITIALIZER_UNLOCKED;
constexpr bool validResponderIds() {
  if (kResponderCount == 0) {
    return false;
  }
  for (size_t index = 0; index < kResponderCount; ++index) {
    if (kResponderIds[index] == 0) {
      return false;
    }
    for (size_t previous = 0; previous < index; ++previous) {
      if (kResponderIds[index] == kResponderIds[previous]) {
        return false;
      }
    }
  }
  return true;
}
static_assert(validResponderIds(), "Responder IDs must be nonzero and unique");
static_assert(UWB_INITIATOR_ID > 0 && UWB_INITIATOR_ID <= 255,
              "Initiator ID must be in 1..255");
static_assert(UWB_RESPONDER_ID > 0 && UWB_RESPONDER_ID <= 255,
              "Responder ID must be in 1..255");
portMUX_TYPE results_mutex = portMUX_INITIALIZER_UNLOCKED;
UwbRangeResult published_results[kResponderCount] = {};
bool results_ready = false;
constexpr size_t kRxBufferLength = 32;
constexpr uint32_t kRxTimeoutUus = 40000;
// 1 ms 在当前轮询/SPI 路径下已出现 delayed TX 失败，先用 2 ms 验证调度余量。
constexpr uint32_t kReplyDelayUs = 2000;
constexpr uint32_t kRangePeriodMs = 500;
constexpr uint32_t kInterResponderDelayMs = 20;
constexpr int64_t kResultMaxAgeUs = 2000000;
constexpr uint64_t kDtuPerUsNumerator = 638976;
constexpr uint64_t kDtuPerUsDenominator = 10;
constexpr uint32_t kEventMask =
    DWT_INT_TXFRS_BIT_MASK | DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXPHE_BIT_MASK |
    DWT_INT_RXFCE_BIT_MASK | DWT_INT_RXFSL_BIT_MASK | DWT_INT_RXFTO_BIT_MASK |
    DWT_INT_RXPTO_BIT_MASK | DWT_INT_RXSTO_BIT_MASK | DWT_INT_CIAERR_BIT_MASK;
constexpr uint64_t kTimestamp40Mask = (1ULL << 40) - 1;
// DW3000 延迟发送时间以 512 DTU 为步进，因此清除时间戳最低 9 位。
constexpr uint64_t kDelayedTxMask =
    kTimestamp40Mask & ~static_cast<uint64_t>(0x1FF);
// DW3000 时间单位：1 DTU = 1 / (499.2 MHz * 128) 秒。
constexpr double kDtuSeconds = 1.0 / (499.2e6 * 128.0);
constexpr double kSpeedOfLightMps = 299702547.0;
// Makerfabs/libdeca 的默认 64 MHz PRF 天线延迟；两端必须使用相同的校准值。
constexpr uint16_t kAntennaDelayDtu = 16368;
constexpr uint32_t kMaxIntervalDtu =
    (kDtuPerUsNumerator * 40000ULL) / kDtuPerUsDenominator;

double calculateTofDtu(uint32_t poll_tx, uint32_t response_rx,
                       uint32_t final_tx, uint32_t poll_rx,
                       uint32_t response_tx, uint32_t final_rx) {
  const uint32_t round_a = response_rx - poll_tx;
  const uint32_t reply_a = final_tx - response_rx;
  const uint32_t reply_b = response_tx - poll_rx;
  const uint32_t round_b = final_rx - response_tx;
  if (round_a == 0 || reply_a == 0 || reply_b == 0 || round_b == 0 ||
      round_a > kMaxIntervalDtu || reply_a > kMaxIntervalDtu ||
      reply_b > kMaxIntervalDtu || round_b > kMaxIntervalDtu) {
    return NAN;
  }
  const double numerator = static_cast<double>(round_a) * round_b -
                           static_cast<double>(reply_a) * reply_b;
  const double denominator =
      static_cast<double>(round_a) + round_b + reply_a + reply_b;
  return numerator / denominator;
}

enum class RoleState {
  // initiator 空闲待发起；responder 初始化后进入 Listening。
  Ready,
  // initiator 已发 Poll，等待对应序号的 Response。
  WaitingForResponse,
  // responder 正在接收 Poll。
  Listening,
  // responder 已安排 delayed Response，等待 TX 完成事件。
  WaitingForResponseTx,
  // responder 接收器重启失败，等待任务稍后重试。
  RxRecovery,
  WaitingForFinalTx,
  WaitingForReport,
  WaitingForFinal,
  WaitingForReportTx,
};

class RangingApp {
public:
  RangingApp() {
    // 驱动 ISR 中发生相应事件时调用这些回调；回调只采集数据/置标志，
    // 状态机和较重的日志、测距计算留在周期任务中执行。
    callbacks_.cbTxDone = txDoneCallback;
    callbacks_.cbRxOk = rxOkCallback;
    callbacks_.cbRxTo = rxTimeoutCallback;
    callbacks_.cbRxErr = rxErrorCallback;
  }

  esp_err_t start() {
    instance_ = this;
    // 先完成芯片和射频配置，再启动负责轮询 ISR 与推进角色状态机的 FreeRTOS
    // 任务。
    const esp_err_t err = init();
    if (err != ESP_OK) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      return err;
    }

    if (xTaskCreatePinnedToCore(taskEntry, "uwb_range", 4096, this, 5, nullptr,
                                1) != pdPASS) {
      return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
  }

  esp_err_t init() {
    // 初始化 SPI、探测芯片并运行 DW3000
    // 驱动初始化；任一步失败都不启动测距任务。
    esp_err_t err = dw3000_hw_init();
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "DW3000 SPI init failed: %s", esp_err_to_name(err));
      return err;
    }

    if (dwt_probe(const_cast<dwt_probe_s *>(&dw3000_probe_interf)) < 0) {
      ESP_LOGE(TAG, "DW3000 probe failed");
      return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(2));
    const int32_t init_result = dwt_initialise(DWT_DW_INIT);
    if (init_result == DWT_ERROR) {
      ESP_LOGE(TAG, "DW3000 calibration/init failed");
      return ESP_FAIL;
    }

    const uint32_t device_id = dwt_readdevid();
    if (device_id != DWT_DW3000_DEV_ID) {
      ESP_LOGE(TAG, "Unexpected DW3000 device ID: 0x%08" PRIx32, device_id);
      return ESP_ERR_NOT_SUPPORTED;
    }

    dw3000_spi_speed_fast();

    dwt_config_t config = {};
    // 两端必须使用一致的 PHY 参数，否则无法可靠完成帧同步和解码。
    config.chan = 9;
    config.txPreambLength = DWT_PLEN_64;
    config.rxPAC = DWT_PAC8;
    config.txCode = 11;
    config.rxCode = 11;
    config.sfdType = DWT_SFD_IEEE_4Z;
    config.dataRate = DWT_BR_6M8;
    config.phrMode = DWT_PHRMODE_STD;
    config.phrRate = DWT_PHRRATE_STD;
    config.sfdTO = 65;
    config.stsMode = DWT_STS_MODE_OFF;
    config.stsLength = DWT_STS_LEN_64;
    config.pdoaMode = DWT_PDOA_M0;

    if (dwt_configure(&config) != DWT_SUCCESS) {
      ESP_LOGE(TAG, "DW3000 PHY configuration failed");
      return ESP_FAIL;
    }

    dwt_txconfig_t tx_config = {};
    tx_config.PGdly = 0x34;
    tx_config.power = 0xfefefefe;
    tx_config.PGcount = 0;
    dwt_configuretxrf(&tx_config);
    dwt_settxantennadelay(kAntennaDelayDtu);
    dwt_setrxantennadelay(kAntennaDelayDtu);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);
    dwt_setcallbacks(&callbacks_);
    dwt_setinterrupt(kEventMask, 0, DWT_ENABLE_INT_ONLY);
    dwt_setrxtimeout(0);

    ESP_LOGI(TAG, "DW3000 ready, ID=0x%08" PRIx32 ", channel 9, 6.8 Mbps",
             device_id);
    ESP_LOGI(TAG, "Reply delay=%" PRIu32 " us, antenna delay=%u DTU",
             kReplyDelayUs, static_cast<unsigned>(kAntennaDelayDtu));
    ESP_LOGI(TAG, "Antenna delay readback: tx=%u rx=%u DTU",
             static_cast<unsigned>(dwt_gettxantennadelay()),
             static_cast<unsigned>(dwt_getrxantennadelay()));
    ESP_LOGI(TAG,
             "PHY readback: chan_ctrl=0x%08" PRIx32 " tx_fctrl=0x%08" PRIx32
             " dtune0=0x%08" PRIx32,
             dwt_read_reg(CHAN_CTRL_ID), dwt_read_reg(TX_FCTRL_ID),
             dwt_read_reg(DTUNE0_ID));
#if UWB_RANGING_INITIATOR
    // initiator 由定时状态机主动发起 Poll。
    ESP_LOGI(TAG, "Role: initiator, id=%u, responders=%u", UWB_INITIATOR_ID,
             static_cast<unsigned>(kResponderCount));
    state_ = RoleState::Ready;
#else
    // responder 不主动发起测距，启动时先打开接收并持续等待 Poll。
    ESP_LOGI(TAG, "Role: responder, id=%u", UWB_RESPONDER_ID);
    dwt_writesysstatuslo(kEventMask);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
      ESP_LOGE(TAG, "Could not enable initial RX");
      return ESP_FAIL;
    }
    state_ = RoleState::Listening;
#endif
    return ESP_OK;
  }

  void process() {
    // 本项目通过任务轮询驱动 ISR，而不是依赖外部 GPIO 中断；ISR
    // 会调用上面注册的回调。
    dwt_isr();

#if UWB_RANGING_INITIATOR
    // 编译期角色开关决定当前芯片运行哪一侧的状态机。
    processInitiator();
#else
    processResponder();
#endif
    const TickType_t now = xTaskGetTickCount();
    if (static_cast<int32_t>(now - next_status_tick_) >= 0 &&
        (state_ == RoleState::Ready || state_ == RoleState::RxRecovery)) {
      ESP_LOGI(TAG, "Polling active, state=%u", static_cast<unsigned>(state_));
#if !UWB_RANGING_INITIATOR
      const uint32_t receiver_status = dwt_readsysstatuslo();
      const uint32_t receiver_state = dwt_read_reg(SYS_STATE_LO_ID);
      const uint32_t system_config = dwt_read_reg(SYS_CFG_ID);
      uint32_t status_after_crc_clear = receiver_status;
      if ((receiver_status & SYS_STATUS_SPICRCE_BIT_MASK) != 0) {
        dwt_writesysstatuslo(SYS_STATUS_SPICRCE_BIT_MASK);
        status_after_crc_clear = dwt_readsysstatuslo();
      }
      ESP_LOGI(TAG,
               "RX snapshot: status=0x%08" PRIx32 " sys_state=0x%08" PRIx32
               " sys_cfg=0x%08" PRIx32 " spi_crc_enabled=%u"
               " after_crc_clear=0x%08" PRIx32,
               receiver_status, receiver_state, system_config,
               static_cast<unsigned>(
                   (system_config & SYS_CFG_SPI_CRC_BIT_MASK) != 0),
               status_after_crc_clear);
#endif
      next_status_tick_ = now + pdMS_TO_TICKS(5000);
    }
  }

  void onTxDone() {
    const RoleState completed_state = state_;
    if (completed_state == RoleState::WaitingForFinalTx) {
      state_ = RoleState::WaitingForReport;
    } else if (completed_state == RoleState::WaitingForResponseTx) {
      state_ = RoleState::WaitingForFinal;
    }
    const uint32_t actual_tx = dwt_readtxtimestamplo32();
    if (completed_state == RoleState::WaitingForResponse) {
      if (actual_tx != poll_tx_timestamp_) {
        rx_error_status_ = dwt_readsysstatuslo();
        rx_error_flags_ = 0;
        rx_timeout_ = false;
        rx_error_ = true;
      }
    } else if (completed_state == RoleState::WaitingForResponseTx) {
      response_tx_timestamp_ = actual_tx;
    } else if (completed_state == RoleState::WaitingForFinalTx &&
               actual_tx != final_tx_timestamp_) {
      rx_error_status_ = dwt_readsysstatuslo();
      rx_error_flags_ = 0;
      rx_timeout_ = false;
      rx_error_ = true;
    }
    phase_started_tick_ = xTaskGetTickCount();
    tx_done_ = true;
  }

  void onRxOk(const dwt_cb_data_t *status) {
    if ((status->rx_flags & DWT_CB_DATA_RX_FLAG_CER) != 0U ||
        (status->status & SYS_STATUS_CIAERR_BIT_MASK) != 0U) {
      rx_pending_ = false;
      onRxError(status, false);
      return;
    }
    rx_timestamp_us_ = esp_timer_get_time();
    // RX 回调先复制帧和硬件 RX 时间戳，再置 rx_pending_ 通知任务处理，
    // 避免等到任务下一轮时 RX 数据区或硬件寄存器已被后续事件覆盖。
    rx_length_ = status->datalength;
    const size_t copy_length =
        rx_length_ < sizeof(rx_buffer_) ? rx_length_ : sizeof(rx_buffer_);
    dwt_readrxdata(rx_buffer_, static_cast<uint16_t>(copy_length), 0);
    uint8_t raw_timestamp[5] = {};
    uint8_t adjusted_timestamp[5] = {};
    dwt_readrxtimestampunadj(raw_timestamp);
    dwt_readrxtimestamp(adjusted_timestamp, DWT_COMPAT_NONE);
    // 两个 API 都返回 little-endian 的 5 字节时间戳；raw 不含接收天线延迟校正，
    // adjusted 则包含驱动配置的 RX 天线延迟。正式 DS-TWR 流程使用 adjusted 值，
    // raw 值保留用于诊断时间戳基准差异。
    rx_timestamp_40_ = static_cast<uint64_t>(raw_timestamp[0]) |
                       (static_cast<uint64_t>(raw_timestamp[1]) << 8) |
                       (static_cast<uint64_t>(raw_timestamp[2]) << 16) |
                       (static_cast<uint64_t>(raw_timestamp[3]) << 24) |
                       (static_cast<uint64_t>(raw_timestamp[4]) << 32);
    adjusted_rx_timestamp_40_ =
        static_cast<uint64_t>(adjusted_timestamp[0]) |
        (static_cast<uint64_t>(adjusted_timestamp[1]) << 8) |
        (static_cast<uint64_t>(adjusted_timestamp[2]) << 16) |
        (static_cast<uint64_t>(adjusted_timestamp[3]) << 24) |
        (static_cast<uint64_t>(adjusted_timestamp[4]) << 32);
    uint8_t ipatov_timestamp[5] = {};
    dwt_readrxtimestamp_ipatov(ipatov_timestamp);
    ipatov_rx_timestamp_40_ =
        static_cast<uint64_t>(ipatov_timestamp[0]) |
        (static_cast<uint64_t>(ipatov_timestamp[1]) << 8) |
        (static_cast<uint64_t>(ipatov_timestamp[2]) << 16) |
        (static_cast<uint64_t>(ipatov_timestamp[3]) << 24) |
        (static_cast<uint64_t>(ipatov_timestamp[4]) << 32);
    rx_timestamp_status_ = status->status;
    rx_timestamp_ = static_cast<uint32_t>(rx_timestamp_40_);
    rx_pending_ = true;
  }

  void logRxTimestamp() const {
    ESP_LOGI(TAG,
             "RX timestamp check: status=0x%08" PRIx32
             " cia_done=%u raw=0x%010" PRIx64 " adjusted=0x%010" PRIx64
             " ipatov=0x%010" PRIx64,
             rx_timestamp_status_,
             (rx_timestamp_status_ & SYS_STATUS_CIADONE_BIT_MASK) != 0U,
             rx_timestamp_40_, adjusted_rx_timestamp_40_,
             ipatov_rx_timestamp_40_);
  }

  void onRxError(const dwt_cb_data_t *status, bool timeout) {
    rx_error_status_ = status->status;
    rx_error_flags_ = status->rx_flags;
    rx_timeout_ = timeout;
    rx_error_ = true;
  }

private:
  static uint32_t readU32(const uint8_t *data) {
    // 测距帧中的时间戳字段按 little-endian 传输。
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
  }

  static void writeU32(uint8_t *data, uint32_t value) {
    // 将时间戳低 32 位按 little-endian 顺序写入空中帧。
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
    data[2] = static_cast<uint8_t>(value >> 16);
    data[3] = static_cast<uint8_t>(value >> 24);
  }

  bool isFrame(uint8_t type, uint8_t initiator_id, uint8_t responder_id,
               uint8_t sequence, size_t length) const {
    // 只有长度、magic、类型、设备 ID
    // 和序号全部匹配，才把接收帧交给本次事务处理。
    return rx_pending_ && rx_length_ == length + FCS_LEN &&
           rx_buffer_[0] == kFrameMagic && rx_buffer_[1] == type &&
           rx_buffer_[2] == initiator_id && rx_buffer_[3] == responder_id &&
           rx_buffer_[4] == sequence;
  }

  void clearEvents() {
    // 清空软件事件标志并写 1 清除芯片状态位，避免上一轮事件串入下一轮。
    tx_done_ = false;
    rx_pending_ = false;
    rx_error_ = false;
    rx_timeout_ = false;
    rx_error_status_ = 0;
    rx_error_flags_ = 0;
    rx_length_ = 0;
    dwt_writesysstatuslo(kEventMask);
  }

  bool startPoll() {
    // Poll 携带发起端、目标基站及序号；仅被点名的基站可以应答。
    uint8_t frame[kPollLength] = {kFrameMagic, kPollType, UWB_INITIATOR_ID,
                                  kResponderIds[responder_index_], sequence_};
    uint8_t system_time_high[4] = {};
    dwt_readsystime(system_time_high);
    const uint64_t target =
        delayedTxTime(static_cast<uint64_t>(readU32(system_time_high)) << 8);
    poll_tx_timestamp_ = static_cast<uint32_t>(target + kAntennaDelayDtu);
    return startDelayedFrame(frame, sizeof(frame), target,
                             RoleState::WaitingForResponse);
  }

  void processInitiator() {
    if (state_ == RoleState::Ready) {
      // 每次只向一个基站发送 Poll；结果先写本轮缓存，不覆盖已发布快照。
      if (static_cast<int32_t>(xTaskGetTickCount() - next_poll_tick_) >= 0) {
        sequence_++;
        round_results_[responder_index_] = {kResponderIds[responder_index_],
                                            sequence_,
                                            round_id_,
                                            NAN,
                                            0,
                                            false};
        if (!startPoll()) {
          ESP_LOGW(TAG, "Poll TX start failed, responder=%u",
                   kResponderIds[responder_index_]);
          finishInitiatorAttempt();
        }
      }
      return;
    }

    if (state_ != RoleState::WaitingForResponse &&
        state_ != RoleState::WaitingForFinalTx &&
        state_ != RoleState::WaitingForReport) {
      return;
    }

    if (xTaskGetTickCount() - phase_started_tick_ >= pdMS_TO_TICKS(100)) {
      ESP_LOGW(TAG,
               "DS-TWR #%u stage=%u watchdog: SYS_STATUS=0x%08" PRIx32
               ", SYS_ENABLE_LO=0x%08" PRIx32 ", tx_start=%" PRId32
               ", tx_done=%u",
               sequence_, static_cast<unsigned>(state_),
               dwt_read_reg(SYS_STATUS_ID), dwt_read_reg(SYS_ENABLE_LO_ID),
               last_tx_start_result_, tx_done_ ? 1U : 0U);
      finishInitiatorAttempt();
      return;
    }

    if (rx_pending_ && !rx_error_) {
      if (state_ == RoleState::WaitingForResponse && tx_done_ &&
          isFrame(kResponseType, UWB_INITIATOR_ID,
                  kResponderIds[responder_index_], sequence_,
                  kResponseLength)) {
        response_rx_timestamp_ =
            static_cast<uint32_t>(adjusted_rx_timestamp_40_);
        response_raw_timestamp_ = rx_timestamp_40_;
        if (!startFinal()) {
          ESP_LOGW(TAG, "Final TX start failed, responder=%u #%u",
                   kResponderIds[responder_index_], sequence_);
          finishInitiatorAttempt();
        }
      } else if (state_ == RoleState::WaitingForReport && tx_done_ &&
                 !rx_error_ &&
                 isFrame(kReportType, UWB_INITIATOR_ID,
                         kResponderIds[responder_index_], sequence_,
                         kReportLength)) {
        const uint32_t distance_mm = readU32(&rx_buffer_[6]);
        if (rx_buffer_[5] == 1 && distance_mm < 1000000) {
          round_results_[responder_index_].distance_m = distance_mm / 1000.0;
          round_results_[responder_index_].timestamp_us = rx_timestamp_us_;
          round_results_[responder_index_].valid = true;
        } else {
          ESP_LOGW(TAG, "DS-TWR report invalid, responder=%u #%u status=%u",
                   kResponderIds[responder_index_], sequence_, rx_buffer_[5]);
        }
        finishInitiatorAttempt();
      } else {
        if (rx_error_ || !restartTransactionRx()) {
          finishInitiatorAttempt();
        }
      }
      return;
    }

    if (rx_error_) {
      ESP_LOGW(TAG,
               "DS-TWR responder=%u #%u stage=%u RX %s: status=0x%08" PRIx32
               " flags=0x%02x",
               kResponderIds[responder_index_], sequence_,
               static_cast<unsigned>(state_), rx_timeout_ ? "timeout" : "error",
               rx_error_status_, static_cast<unsigned>(rx_error_flags_));
      finishInitiatorAttempt();
      return;
    }
  }

  bool restartTransactionRx() {
    rx_pending_ = false;
    rx_length_ = 0;
    dwt_setrxtimeout(kRxTimeoutUus);
    return dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS;
  }

  bool startFinal() {
    const uint64_t target = delayedTxTime(adjusted_rx_timestamp_40_);
    final_tx_timestamp_ = static_cast<uint32_t>(target + kAntennaDelayDtu);
    uint8_t frame[kFinalLength] = {kFrameMagic, kFinalType, UWB_INITIATOR_ID,
                                   kResponderIds[responder_index_], sequence_};
    writeU32(&frame[5], poll_tx_timestamp_);
    writeU32(&frame[9], response_rx_timestamp_);
    writeU32(&frame[13], final_tx_timestamp_);
    return startDelayedFrame(frame, sizeof(frame), target,
                             RoleState::WaitingForFinalTx);
  }

  void finishInitiatorAttempt() {
    // 无论成功、接收错误或 watchdog
    // 超时，都统一关掉当前收发、清事件并安排下一轮。
    dwt_forcetrxoff();
    clearEvents();
    state_ = RoleState::Ready;
    auto &result = round_results_[responder_index_];
    if (!result.valid) {
      result.timestamp_us = esp_timer_get_time();
    }
    ESP_LOGI(TAG,
             "Range round=%" PRIu32 " responder=%u valid=%u distance=%.3f m",
             round_id_, result.responder_id,
             static_cast<unsigned>(result.valid), result.distance_m);
    if (response_raw_timestamp_ != 0) {
      ESP_LOGI(TAG,
               "Response timestamp #%u: poll_tx=0x%08" PRIx32
               " raw=0x%010" PRIx64 " adjusted=0x%08" PRIx32
               " raw_minus_adjusted=%" PRIu32,
               sequence_, poll_tx_timestamp_, response_raw_timestamp_,
               response_rx_timestamp_,
               static_cast<uint32_t>(response_raw_timestamp_) -
                   response_rx_timestamp_);
      response_raw_timestamp_ = 0;
    }
    ++responder_index_;
    const bool round_complete = responder_index_ == kResponderCount;
    if (round_complete) {
      // 全部基站尝试结束才发布；缺站保留无效标志，绝不拿上轮距离补齐。
      portENTER_CRITICAL(&results_mutex);
      memcpy(published_results, round_results_, sizeof(published_results));
      results_ready = true;
      portEXIT_CRITICAL(&results_mutex);
      ESP_LOGI(TAG, "Range round=%" PRIu32 " complete", round_id_);
      responder_index_ = 0;
      ++round_id_;
    }
    next_poll_tick_ =
        xTaskGetTickCount() +
        pdMS_TO_TICKS(round_complete ? kRangePeriodMs : kInterResponderDelayMs);
  }

  void processResponder() {
    if (state_ == RoleState::RxRecovery) {
      // 接收器恢复采用定时重试，避免在任务循环中对失败的 SPI/射频操作忙等。
      const TickType_t now = xTaskGetTickCount();
      if (static_cast<int32_t>(now - next_rx_retry_tick_) >= 0) {
        next_rx_retry_tick_ = now + pdMS_TO_TICKS(100);
        retryResponderRx();
      }
      return;
    }

    if ((state_ == RoleState::WaitingForResponseTx ||
         state_ == RoleState::WaitingForFinal ||
         state_ == RoleState::WaitingForReportTx) &&
        (rx_error_ ||
         xTaskGetTickCount() - phase_started_tick_ >= pdMS_TO_TICKS(100))) {
      ESP_LOGW(TAG,
               "DS-TWR responder abort: id=%u #%u stage=%u RX_error=%u"
               " status=0x%08" PRIx32,
               initiator_id_, sequence_, static_cast<unsigned>(state_),
               static_cast<unsigned>(rx_error_), rx_error_status_);
      if (state_ == RoleState::WaitingForFinal) {
        const uint32_t expected_tx = static_cast<uint32_t>(
            delayedTxTime(poll_rx_timestamp_) + kAntennaDelayDtu);
        ESP_LOGW(TAG,
                 "Response TX check #%u: poll_raw=0x%010" PRIx64
                 " poll_rx=0x%08" PRIx32 " resp_tx=0x%08" PRIx32
                 " expected_tx=0x%08" PRIx32 " clock_poll=%d",
                 sequence_, poll_raw_timestamp_, poll_rx_timestamp_,
                 response_tx_timestamp_, expected_tx,
                 static_cast<int>(poll_clock_offset_));
      }
      recoverResponderRx();
      return;
    }

    if (state_ == RoleState::Listening && rx_pending_ && !rx_error_) {
      // 只响应发给本基站的 Poll；其他基站的事务丢弃后继续监听。
      if (rx_length_ == kPollLength + FCS_LEN && rx_buffer_[0] == kFrameMagic &&
          rx_buffer_[1] == kPollType && rx_buffer_[2] != 0 &&
          rx_buffer_[3] == UWB_RESPONDER_ID) {
        initiator_id_ = rx_buffer_[2];
        sequence_ = rx_buffer_[4];
        if (!startResponse()) {
          ESP_LOGW(TAG, "Response TX start failed");
          recoverResponderRx();
        }
      } else {
        recoverResponderRx();
      }
      return;
    }

    if (state_ == RoleState::Listening && rx_error_) {
      // 接收错误不结束服务，清除错误状态并重新使能 RX。
      ESP_LOGW(TAG, "Responder RX %s: status=0x%08" PRIx32 " flags=0x%02x",
               rx_timeout_ ? "timeout" : "error", rx_error_status_,
               static_cast<unsigned>(rx_error_flags_));
      recoverResponderRx();
      return;
    }

    if (state_ == RoleState::WaitingForFinal && rx_pending_ && !rx_error_) {
      if (isFrame(kFinalType, initiator_id_, UWB_RESPONDER_ID, sequence_,
                  kFinalLength)) {
        final_rx_timestamp_ = static_cast<uint32_t>(adjusted_rx_timestamp_40_);
        poll_tx_timestamp_ = readU32(&rx_buffer_[5]);
        response_rx_timestamp_ = readU32(&rx_buffer_[9]);
        final_tx_timestamp_ = readU32(&rx_buffer_[13]);
        const double tof_dtu = calculateTofDtu(
            poll_tx_timestamp_, response_rx_timestamp_, final_tx_timestamp_,
            poll_rx_timestamp_, response_tx_timestamp_, final_rx_timestamp_);
        report_distance_m_ = tof_dtu * kDtuSeconds * kSpeedOfLightMps;
        report_valid_ =
            report_distance_m_ >= 0.0 && report_distance_m_ < 1000.0;
        if (!startReport()) {
          ESP_LOGW(TAG, "Report TX start failed, id=%u #%u", initiator_id_,
                   sequence_);
          recoverResponderRx();
        } else {
          final_clock_offset_ = dwt_readclockoffset();
        }
      } else if (!restartTransactionRx()) {
        recoverResponderRx();
      }
      return;
    }

    if (state_ == RoleState::WaitingForReportTx && tx_done_) {
      recoverResponderRx();
      ESP_LOGI(TAG,
               "DS-TWR id=%u responder=%u #%u: valid=%u distance=%.3f m"
               " poll_rx=0x%08" PRIx32 " resp_tx=0x%08" PRIx32
               " final_rx=0x%08" PRIx32,
               initiator_id_, UWB_RESPONDER_ID, sequence_,
               static_cast<unsigned>(report_valid_), report_distance_m_,
               poll_rx_timestamp_, response_tx_timestamp_, final_rx_timestamp_);
      ESP_LOGI(TAG,
               "DS intervals #%u: poll_tx=0x%08" PRIx32 " resp_rx=0x%08" PRIx32
               " final_tx=0x%08" PRIx32 " Ra=%" PRIu32 " Da=%" PRIu32
               " Db=%" PRIu32 " Rb=%" PRIu32,
               sequence_, poll_tx_timestamp_, response_rx_timestamp_,
               final_tx_timestamp_, response_rx_timestamp_ - poll_tx_timestamp_,
               final_tx_timestamp_ - response_rx_timestamp_,
               response_tx_timestamp_ - poll_rx_timestamp_,
               final_rx_timestamp_ - response_tx_timestamp_);
      logRxTimestamp();
      ESP_LOGI(TAG,
               "Poll RX check #%u: raw=0x%010" PRIx64 " adjusted=0x%08" PRIx32
               " raw_minus_adjusted=%" PRIu32 " clock_poll=%d clock_final=%d",
               sequence_, poll_raw_timestamp_, poll_rx_timestamp_,
               static_cast<uint32_t>(poll_raw_timestamp_) - poll_rx_timestamp_,
               static_cast<int>(poll_clock_offset_),
               static_cast<int>(final_clock_offset_));
      return;
    }
  }

  static uint64_t delayedTxTime(uint64_t rx_time) {
    return (rx_time +
            (kDtuPerUsNumerator * kReplyDelayUs) / kDtuPerUsDenominator) &
           kDelayedTxMask;
  }

  bool startResponse() {
    poll_rx_timestamp_ = static_cast<uint32_t>(adjusted_rx_timestamp_40_);
    poll_raw_timestamp_ = rx_timestamp_40_;
    uint8_t frame[kResponseLength] = {kFrameMagic, kResponseType, initiator_id_,
                                      UWB_RESPONDER_ID, sequence_};
    const bool started = startDelayedFrame(
        frame, sizeof(frame), delayedTxTime(adjusted_rx_timestamp_40_),
        RoleState::WaitingForResponseTx);
    if (started) {
      poll_clock_offset_ = dwt_readclockoffset();
    }
    return started;
  }

  bool startReport() {
    uint8_t frame[kReportLength] = {kFrameMagic, kReportType, initiator_id_,
                                    UWB_RESPONDER_ID, sequence_};
    frame[5] = report_valid_ ? 1 : 0;
    if (report_valid_) {
      const uint32_t distance_mm =
          static_cast<uint32_t>(report_distance_m_ * 1000.0 + 0.5);
      writeU32(&frame[6], distance_mm < 1000000 ? distance_mm : 999999);
    }
    return startDelayedFrame(frame, sizeof(frame),
                             delayedTxTime(adjusted_rx_timestamp_40_),
                             RoleState::WaitingForReportTx);
  }

  bool startDelayedFrame(uint8_t *frame, size_t length, uint64_t target,
                         RoleState waiting_state) {
    dwt_forcetrxoff();
    clearEvents();
    dwt_setrxaftertxdelay(0);
    dwt_setrxtimeout(kRxTimeoutUus);
    if (dwt_writetxdata(length, frame, 0) != DWT_SUCCESS) {
      return false;
    }
    dwt_writetxfctrl(length + FCS_LEN, 0, 1);
    dwt_setdelayedtrxtime(static_cast<uint32_t>(target >> 8));
    state_ = waiting_state;
    phase_started_tick_ = xTaskGetTickCount();
    const uint8_t tx_mode =
        DWT_START_TX_DELAYED | (waiting_state == RoleState::WaitingForReportTx
                                    ? 0
                                    : DWT_RESPONSE_EXPECTED);
    last_tx_start_result_ = dwt_starttx(tx_mode);
    if (last_tx_start_result_ != DWT_SUCCESS) {
      uint8_t system_time_high[4] = {};
      dwt_readsystime(system_time_high);
      const uint64_t system_time_40 =
          static_cast<uint64_t>(readU32(system_time_high)) << 8;
      int64_t target_delta =
          static_cast<int64_t>((target - system_time_40) & kTimestamp40Mask);
      if (target_delta >= (1LL << 39)) {
        target_delta -= (1LL << 40);
      }
      ESP_LOGW(TAG,
               "Delayed TX rejected: stage=%u rc=%" PRId32
               " status=0x%08" PRIx32 " sys_state=0x%08" PRIx32
               " target_delta_dtu=%" PRId64 " target=0x%010" PRIx64,
               static_cast<unsigned>(waiting_state), last_tx_start_result_,
               dwt_readsysstatuslo(), dwt_read_reg(SYS_STATE_LO_ID),
               target_delta, target);
      return false;
    }
    return true;
  }

  void recoverResponderRx() {
    // 应答完成或启动失败后统一回到接收态；若立即重启失败则交给 RxRecovery
    // 状态重试。
    dwt_forcetrxoff();
    clearEvents();
    dwt_setrxtimeout(0);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
      ESP_LOGE(TAG, "RX re-enable failed; retrying");
      state_ = RoleState::RxRecovery;
      next_rx_retry_tick_ = xTaskGetTickCount() + pdMS_TO_TICKS(100);
      return;
    }
    state_ = RoleState::Listening;
  }

  void retryResponderRx() {
    // 执行一次接收恢复尝试，成功回到 Listening，失败则等待下一次定时重试。
    dwt_forcetrxoff();
    clearEvents();
    dwt_setrxtimeout(0);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS) {
      ESP_LOGI(TAG, "RX recovery succeeded");
      state_ = RoleState::Listening;
    } else {
      ESP_LOGW(TAG, "RX recovery retry failed");
    }
  }

  static void txDoneCallback(const dwt_cb_data_t *) {
    // 静态 C 回调转发到唯一的应用实例。
    if (instance_ != nullptr) {
      instance_->onTxDone();
    }
  }

  static void rxOkCallback(const dwt_cb_data_t *status) {
    if (instance_ != nullptr) {
      instance_->onRxOk(status);
    }
  }

  static void rxTimeoutCallback(const dwt_cb_data_t *status) {
    // timeout 与 RX 错误统一转成软件标志，由角色状态机决定恢复方式。
    if (instance_ != nullptr) {
      instance_->onRxError(status, true);
    }
  }

  static void rxErrorCallback(const dwt_cb_data_t *status) {
    if (instance_ != nullptr) {
      instance_->onRxError(status, false);
    }
  }

  static void taskEntry(void *arg) {
    auto *app = static_cast<RangingApp *>(arg);
    while (true) {
      // 每轮先处理芯片事件，再推进状态机；不足一个 tick 时仅让出同优先级任务。
      app->process();
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }

  static RangingApp *instance_;
  dwt_callbacks_s callbacks_ = {};
  RoleState state_ = RoleState::Ready;
  uint8_t sequence_ = 0;
  uint8_t initiator_id_ = 0;
  size_t responder_index_ = 0;
  uint32_t round_id_ = 1;
  UwbRangeResult round_results_[kResponderCount] = {};
  uint8_t rx_buffer_[kRxBufferLength] = {};
  uint16_t rx_length_ = 0;
  uint32_t rx_timestamp_ = 0;
  uint64_t rx_timestamp_40_ = 0;
  uint64_t adjusted_rx_timestamp_40_ = 0;
  uint64_t ipatov_rx_timestamp_40_ = 0;
  uint32_t rx_timestamp_status_ = 0;
  int64_t rx_timestamp_us_ = 0;
  uint32_t poll_tx_timestamp_ = 0;
  uint32_t response_rx_timestamp_ = 0;
  uint64_t response_raw_timestamp_ = 0;
  uint32_t final_tx_timestamp_ = 0;
  uint32_t poll_rx_timestamp_ = 0;
  uint64_t poll_raw_timestamp_ = 0;
  int16_t poll_clock_offset_ = 0;
  int16_t final_clock_offset_ = 0;
  uint32_t response_tx_timestamp_ = 0;
  uint32_t final_rx_timestamp_ = 0;
  double report_distance_m_ = NAN;
  bool report_valid_ = false;
  TickType_t next_poll_tick_ = 0;
  TickType_t phase_started_tick_ = 0;
  bool tx_done_ = false;
  int32_t last_tx_start_result_ = DWT_ERROR;
  bool rx_pending_ = false;
  bool rx_error_ = false;
  uint32_t rx_error_status_ = 0;
  uint8_t rx_error_flags_ = 0;
  bool rx_timeout_ = false;
  TickType_t next_status_tick_ = 0;
  TickType_t next_rx_retry_tick_ = 0;
};

RangingApp *RangingApp::instance_ = nullptr;
RangingApp ranging_app;

} // namespace

esp_err_t uwb_ranging_start() { return ranging_app.start(); }

esp_err_t uwb_ranging_set_anchor(const UwbAnchorConfig *anchor) {
  if (anchor == nullptr || !std::isfinite(anchor->x_m) ||
      !std::isfinite(anchor->y_m) || !std::isfinite(anchor->z_m) ||
      anchor->x_m < -10000.0f || anchor->x_m > 10000.0f ||
      anchor->y_m < -10000.0f || anchor->y_m > 10000.0f ||
      anchor->z_m < -10000.0f || anchor->z_m > 10000.0f) {
    return ESP_ERR_INVALID_ARG;
  }
  for (size_t index = 0; index < kResponderCount; ++index) {
    if (kAnchors[index].id == anchor->id) {
      portENTER_CRITICAL(&anchors_mutex);
      kAnchors[index].x_m = anchor->x_m;
      kAnchors[index].y_m = anchor->y_m;
      kAnchors[index].z_m = anchor->z_m;
      portEXIT_CRITICAL(&anchors_mutex);
      return ESP_OK;
    }
  }
  return ESP_ERR_NOT_FOUND;
}

esp_err_t uwb_ranging_get_anchor(uint8_t id, UwbAnchorConfig *anchor) {
  if (anchor == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  for (size_t index = 0; index < kResponderCount; ++index) {
    if (kAnchors[index].id == id) {
      portENTER_CRITICAL(&anchors_mutex);
      anchor->id = kAnchors[index].id;
      anchor->x_m = kAnchors[index].x_m;
      anchor->y_m = kAnchors[index].y_m;
      anchor->z_m = kAnchors[index].z_m;
      portEXIT_CRITICAL(&anchors_mutex);
      return ESP_OK;
    }
  }
  return ESP_ERR_NOT_FOUND;
}

esp_err_t uwb_ranging_get_results(UwbRangeResult *results, size_t capacity,
                                  size_t *count) {
  if (count == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  *count = kResponderCount;
  if (results == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (capacity < kResponderCount) {
    return ESP_ERR_INVALID_SIZE;
  }
  portENTER_CRITICAL(&results_mutex);
  const bool ready = results_ready;
  if (ready) {
    memcpy(results, published_results, sizeof(published_results));
  }
  portEXIT_CRITICAL(&results_mutex);
  if (ready) {
    const int64_t now_us = esp_timer_get_time();
    for (size_t index = 0; index < kResponderCount; ++index) {
      if (now_us - results[index].timestamp_us > kResultMaxAgeUs) {
        results[index].valid = false;
        results[index].distance_m = NAN;
      }
    }
  }
  return ready ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t uwb_ranging_get_position(UwbPosition *position) {
  if (position == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  *position = {};
  position->x_m = NAN;
  position->y_m = NAN;

  UwbRangeResult results[kResponderCount] = {};
  size_t count = 0;
  const esp_err_t result =
      uwb_ranging_get_results(results, kResponderCount, &count);
  if (result != ESP_OK) {
    return result;
  }
  position->round_id = results[0].round_id;
  if (count != kResponderCount || kResponderCount != 3) {
    return ESP_OK;
  }

  AnchorConfigStorage anchors[3] = {};
  portENTER_CRITICAL(&anchors_mutex);
  memcpy(anchors, kAnchors, sizeof(anchors));
  portEXIT_CRITICAL(&anchors_mutex);

  const UwbRangeResult *anchor_ranges[3] = {};
  for (size_t index = 0; index < count; ++index) {
    const UwbRangeResult &range = results[index];
    if (!range.valid || !std::isfinite(range.distance_m) ||
        range.distance_m < 0.0 ||
        (index > 0 && range.round_id != results[0].round_id)) {
      return ESP_OK;
    }
    for (size_t anchor_index = 0;
         anchor_index < sizeof(anchors) / sizeof(anchors[0]); ++anchor_index) {
      if (range.responder_id == anchors[anchor_index].id) {
        anchor_ranges[anchor_index] = &range;
        break;
      }
    }
  }
  if (anchor_ranges[0] == nullptr || anchor_ranges[1] == nullptr ||
      anchor_ranges[2] == nullptr) {
    return ESP_OK;
  }

  const double origin_squared =
      anchor_ranges[0]->distance_m * anchor_ranges[0]->distance_m;
  const double dx2 = anchors[1].x_m - anchors[0].x_m;
  const double dy2 = anchors[1].y_m - anchors[0].y_m;
  const double dx3 = anchors[2].x_m - anchors[0].x_m;
  const double dy3 = anchors[2].y_m - anchors[0].y_m;
  const double determinant = dx2 * dy3 - dy2 * dx3;
  const double scale = hypot(dx2, dy2) * hypot(dx3, dy3);
  if (!std::isfinite(determinant) || !std::isfinite(scale) || scale == 0.0 ||
      fabs(determinant) <= 1e-6 * scale) {
    return ESP_OK;
  }
  const double rhs2 =
      (origin_squared -
       anchor_ranges[1]->distance_m * anchor_ranges[1]->distance_m + dx2 * dx2 +
       dy2 * dy2) /
      2.0;
  const double rhs3 =
      (origin_squared -
       anchor_ranges[2]->distance_m * anchor_ranges[2]->distance_m + dx3 * dx3 +
       dy3 * dy3) /
      2.0;
  position->x_m = anchors[0].x_m + (rhs2 * dy3 - dy2 * rhs3) / determinant;
  position->y_m = anchors[0].y_m + (dx2 * rhs3 - rhs2 * dx3) / determinant;
  position->valid =
      std::isfinite(position->x_m) && std::isfinite(position->y_m);
  return ESP_OK;
}