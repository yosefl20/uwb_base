#include "uwb_ranging.hpp"

#include <inttypes.h>
#include <math.h>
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
// 新版寻址协议与旧版 0xD3 隔离，防止旧固件把基站 ID 当作序号。
constexpr uint8_t kFrameMagic = 0xD4;
// 帧类型用于区分发起端的 Poll 和应答端的 Response。
constexpr uint8_t kPollType = 0x01;
constexpr uint8_t kResponseType = 0x02;
// Poll 只含帧头；Response 另带 responder 的 Poll RX、Response TX 时间戳。
constexpr size_t kPollLength = 5;
constexpr size_t kResponseLength = 13;
constexpr uint8_t kResponderIds[] = UWB_RESPONDER_IDS;
constexpr size_t kResponderCount =
    sizeof(kResponderIds) / sizeof(kResponderIds[0]);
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
        (state_ == RoleState::Ready || state_ == RoleState::Listening ||
         state_ == RoleState::RxRecovery)) {
      ESP_LOGI(TAG, "Polling active, state=%u", static_cast<unsigned>(state_));
      next_status_tick_ = now + pdMS_TO_TICKS(5000);
    }
  }

  void onTxDone() {
#if UWB_RANGING_INITIATOR
    if (state_ == RoleState::WaitingForResponse) {
      // 只在发送 Poll 后记录 initiator 的 TX 时间，供后续 RTT 计算使用。
      // lo32 API 返回完整 40 位时间戳的 bits 31:0，可直接参与低 32
      // 位时间差计算。
      const uint32_t tx_timestamp_low = dwt_readtxtimestamplo32();
      uint8_t standard_timestamp[5] = {};
      dwt_readtxtimestamp(standard_timestamp);
      const uint64_t standard_tx_timestamp =
          static_cast<uint64_t>(standard_timestamp[0]) |
          (static_cast<uint64_t>(standard_timestamp[1]) << 8) |
          (static_cast<uint64_t>(standard_timestamp[2]) << 16) |
          (static_cast<uint64_t>(standard_timestamp[3]) << 24) |
          (static_cast<uint64_t>(standard_timestamp[4]) << 32);
      poll_tx_timestamp_ = tx_timestamp_low;
      poll_tx_timestamp_40_ = standard_tx_timestamp;
      poll_tx_standard_timestamp_40_ = standard_tx_timestamp;
    }
#else
    if (state_ == RoleState::WaitingForResponseTx) {
      // Response 真正发出后记录实际 TX 时间，和计划时间比较以便诊断 delayed
      // TX。
      const uint32_t tx_timestamp_low = dwt_readtxtimestamplo32();
      response_actual_tx_timestamp_ = (response_tx_time_ & ~0xffffffffULL) |
                                      static_cast<uint64_t>(tx_timestamp_low);
      response_tx_timestamp_pending_ = true;
    }
#endif
    tx_done_ = true;
  }

  void onRxOk(const dwt_cb_data_t *status) {
    if ((status->rx_flags & DWT_CB_DATA_RX_FLAG_CER) != 0U ||
        (status->status & SYS_STATUS_CIAERR_BIT_MASK) != 0U) {
      rx_pending_ = false;
      rx_error_ = true;
      ESP_LOGW(TAG,
               "RX timestamp rejected: CIA error, status=0x%08" PRIx32
               " flags=0x%02x",
               status->status, static_cast<unsigned>(status->rx_flags));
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
    // adjusted 则包含驱动配置的 RX 天线延迟。正式 SS-TWR 流程使用 adjusted 值，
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
#if UWB_RANGING_INITIATOR
    rx_clock_offset_raw_ = dwt_readclockoffset();
#endif
    rx_timestamp_ = static_cast<uint32_t>(rx_timestamp_40_);
    rx_pending_ = true;
  }

  void onRxError() { rx_error_ = true; }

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
    rx_length_ = 0;
    dwt_writesysstatuslo(kEventMask);
  }

  bool startPoll() {
    // Poll 携带发起端、目标基站及序号；仅被点名的基站可以应答。
    uint8_t frame[kPollLength] = {kFrameMagic, kPollType, UWB_INITIATOR_ID,
                                  kResponderIds[responder_index_], sequence_};
    clearEvents();
    // 设置等待响应超时，并让芯片在 Poll 发完后自动转入接收状态。
    dwt_setrxtimeout(kRxTimeoutUus);
    if (dwt_writetxdata(sizeof(frame), frame, 0) != DWT_SUCCESS) {
      return false;
    }
    dwt_writetxfctrl(sizeof(frame) + FCS_LEN, 0, 1);
    last_tx_start_result_ =
        dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);
    if (last_tx_start_result_ != DWT_SUCCESS) {
      return false;
    }
    state_ = RoleState::WaitingForResponse;
    response_wait_started_tick_ = xTaskGetTickCount();
    return true;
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

    if (state_ != RoleState::WaitingForResponse) {
      return;
    }

    if (rx_pending_) {
      if (isFrame(kResponseType, UWB_INITIATOR_ID,
                  kResponderIds[responder_index_], sequence_,
                  kResponseLength)) {
        // 响应帧携带 responder 收到 Poll 的时间和计划发送 Response 的时间。
        // 两者之差是 responder turnaround，32 位减法允许计数器回绕。
        const uint32_t poll_rx_ts = readU32(&rx_buffer_[5]);
        const uint32_t response_tx_ts = readU32(&rx_buffer_[9]);
        const uint32_t response_turnaround = response_tx_ts - poll_rx_ts;
        const int32_t clock_offset_raw = rx_clock_offset_raw_;
        // 驱动返回的时钟偏差以 2^26 为比例因子；ratio 用于把 responder 的
        // turnaround 换算到 initiator 的时钟尺度。
        const double clock_offset_ratio =
            static_cast<double>(clock_offset_raw) / (1U << 26);
        const uint32_t raw_poll_round_trip = rx_timestamp_ - poll_tx_timestamp_;
        // vendor 的 SS-TWR 实现使用 adjusted RX timestamp，因此正式测距采用
        // adjusted RTT；raw 结果仅用于诊断两种 RX 时间戳之间的差异。
        const uint32_t adjusted_poll_round_trip =
            static_cast<uint32_t>(adjusted_rx_timestamp_40_) -
            poll_tx_timestamp_;
        // SS-TWR：ToF = (initiator RTT - responder turnaround 经时钟偏差校正) /
        // 2。
        const double raw_tof_dtu = (static_cast<double>(raw_poll_round_trip) -
                                    static_cast<double>(response_turnaround) *
                                        (1.0 - clock_offset_ratio)) /
                                   2.0;
        const double adjusted_tof_dtu =
            (static_cast<double>(adjusted_poll_round_trip) -
             static_cast<double>(response_turnaround) *
                 (1.0 - clock_offset_ratio)) /
            2.0;
        const double distance_m =
            adjusted_tof_dtu * kDtuSeconds * kSpeedOfLightMps;
        const double adjusted_distance_m =
            adjusted_tof_dtu * kDtuSeconds * kSpeedOfLightMps;
        const double corrected_residual_dtu =
            static_cast<double>(adjusted_poll_round_trip) -
            static_cast<double>(response_turnaround) *
                (1.0 - clock_offset_ratio);
        const int64_t uncorrected_residual_dtu =
            static_cast<int64_t>(adjusted_poll_round_trip) -
            static_cast<int64_t>(response_turnaround);
        {
          ESP_LOGI(TAG,
                   "Poll TX timestamps: lo32=0x%08" PRIx32
                   " full=0x%010" PRIx64,
                   poll_tx_timestamp_, poll_tx_timestamp_40_);
          ESP_LOGI(
              TAG,
              "SS-TWR id=%u responder=%u #%u: %.2f m, tof=%.2f dtu, "
              "poll_rtt=%" PRIu32 " response_turn=%" PRIu32
              " poll_tx=0x%08" PRIx32 " poll_rx=0x%08" PRIx32
              " resp_tx=0x%08" PRIx32 " resp_rx=0x%08" PRIx32 " clkoff=%.9f",
              UWB_INITIATOR_ID, kResponderIds[responder_index_], sequence_,
              distance_m, adjusted_tof_dtu, adjusted_poll_round_trip,
              response_turnaround, poll_tx_timestamp_, poll_rx_ts,
              response_tx_ts, static_cast<uint32_t>(adjusted_rx_timestamp_40_),
              clock_offset_ratio);
          ESP_LOGI(TAG,
                   "SS-TWR diagnostic: clock_offset_raw=%" PRId32
                   " corrected_residual=%.2f dtu"
                   " uncorrected_residual=%" PRId64 " dtu",
                   clock_offset_raw, corrected_residual_dtu,
                   uncorrected_residual_dtu);
          ESP_LOGI(TAG,
                   "SS-TWR RX basis: raw_rtt=%" PRIu32 " raw=%.2f m, "
                   "adjusted_rtt=%" PRIu32 " adjusted=%.2f m",
                   raw_poll_round_trip,
                   raw_tof_dtu * kDtuSeconds * kSpeedOfLightMps,
                   adjusted_poll_round_trip, adjusted_distance_m);
          ESP_LOGI(TAG,
                   "SS-TWR timestamps: rx_raw=0x%010" PRIx64
                   " rx_adjusted=0x%010" PRIx64,
                   rx_timestamp_40_, adjusted_rx_timestamp_40_);
        }
        if (!(distance_m >= 0.0 && distance_m < 1000.0)) {
          ESP_LOGW(TAG, "SS-TWR id=%u #%u rejected (%.2f m)", UWB_INITIATOR_ID,
                   sequence_, distance_m);
        } else {
          round_results_[responder_index_].distance_m = distance_m;
          round_results_[responder_index_].timestamp_us = rx_timestamp_us_;
          round_results_[responder_index_].valid = true;
        }
        finishInitiatorAttempt();
      } else {
        // 收到的可能是其他设备或旧事务的帧；丢弃后重新打开接收继续等本次
        // Response。
        ESP_LOGD(TAG, "Ignoring unrelated frame while waiting for id=%u #%u",
                 UWB_INITIATOR_ID, sequence_);
        clearEvents();
        dwt_setrxtimeout(kRxTimeoutUus);
        if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
          ESP_LOGW(TAG, "RX restart failed while waiting for response");
          finishInitiatorAttempt();
        }
      }
      return;
    }

    if (rx_error_) {
      // 硬件报告接收错误或超时，本轮无法形成完整时间戳对，结束事务后再按周期重试。
      ESP_LOGW(TAG, "SS-TWR responder=%u #%u RX error/timeout",
               kResponderIds[responder_index_], sequence_);
      finishInitiatorAttempt();
      return;
    }

    if (xTaskGetTickCount() - response_wait_started_tick_ >=
        pdMS_TO_TICKS(100)) {
      // 软件 watchdog 覆盖硬件 RX timeout；打印寄存器快照便于区分 TX 未完成、
      // RX 未开启或响应丢失等情况。
      ESP_LOGW(TAG,
               "SS-TWR #%u response wait watchdog: SYS_STATUS=0x%08" PRIx32
               ", SYS_ENABLE_LO=0x%08" PRIx32 ", tx_start=%" PRId32
               ", tx_done=%u",
               sequence_, dwt_read_reg(SYS_STATUS_ID),
               dwt_read_reg(SYS_ENABLE_LO_ID), last_tx_start_result_,
               tx_done_ ? 1U : 0U);
      finishInitiatorAttempt();
      return;
    }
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

    if (state_ == RoleState::Listening && rx_pending_) {
      // 只响应发给本基站的 Poll；其他基站的事务丢弃后继续监听。
      if (rx_length_ == kPollLength + FCS_LEN && rx_buffer_[0] == kFrameMagic &&
          rx_buffer_[1] == kPollType && rx_buffer_[3] == UWB_RESPONDER_ID) {
        initiator_id_ = rx_buffer_[2];
        sequence_ = rx_buffer_[4];
        if (!startResponse()) {
          ESP_LOGW(TAG, "Response TX start failed");
          recoverResponderRx();
        }
      } else {
        // 非 Poll 帧与当前角色无关，清理后继续监听。
        clearEvents();
        if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
          ESP_LOGW(TAG, "RX restart failed after unrelated frame");
          recoverResponderRx();
        }
      }
      return;
    }

    if (state_ == RoleState::Listening && rx_error_) {
      // 接收错误不结束服务，清除错误状态并重新使能 RX。
      clearEvents();
      if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
        ESP_LOGW(TAG, "RX restart failed after receive error");
      } else {
        ESP_LOGI(TAG, "RX restarted after receive error");
      }
      return;
    }

    if (state_ == RoleState::WaitingForResponseTx && tx_done_) {
      ESP_LOGI(TAG, "Poll id=%u #%u received", initiator_id_, sequence_);
      ESP_LOGI(TAG,
               "Poll RX timestamps: raw=0x%010" PRIx64 " adjusted=0x%010" PRIx64
               " low32=0x%08" PRIx32,
               rx_timestamp_40_, adjusted_rx_timestamp_40_, rx_timestamp_);
      // 应答发完后恢复持续接收，准备处理下一次 Poll。
      ESP_LOGI(TAG, "Response #%u sent", sequence_);
      if (response_tx_timestamp_pending_) {
        ESP_LOGI(TAG,
                 "Response timestamps: scheduled=0x%010" PRIx64
                 " actual=0x%010" PRIx64 " delta=%" PRId64,
                 response_tx_time_, response_actual_tx_timestamp_,
                 static_cast<int64_t>(response_actual_tx_timestamp_ -
                                      response_tx_time_));
        response_tx_timestamp_pending_ = false;
      }
      recoverResponderRx();
    }
  }

  bool startResponse() {
    // responder 在收到 Poll 后安排延迟应答。DW3000 的延迟 TX 寄存器使用
    // 时间戳右移 8 位的格式，目标时间还需按 512 DTU 向下对齐。
    const uint64_t response_tx_time =
        (adjusted_rx_timestamp_40_ +
         (kDtuPerUsNumerator * kReplyDelayUs) / kDtuPerUsDenominator) &
        kDelayedTxMask;
    response_tx_time_ = response_tx_time;
    uint8_t frame[kResponseLength] = {kFrameMagic, kResponseType, initiator_id_,
                                      UWB_RESPONDER_ID, sequence_};
    // 回传 adjusted RX 时间戳和 delayed TX 时间戳，供 initiator 计算
    // responder turnaround；这与 vendor SS-TWR 的时间戳基准一致。
    writeU32(&frame[5], static_cast<uint32_t>(adjusted_rx_timestamp_40_));
    // 与 Makerfabs/libdeca 一致：回传 TX 时间戳时加上 TX 天线延迟，
    // 使该字段对应实际空中发射参考点。
    writeU32(&frame[9],
             static_cast<uint32_t>((response_tx_time + kAntennaDelayDtu) &
                                   kTimestamp40Mask));

    dwt_forcetrxoff();
    // 填好应答帧后配置 delayed TX。调度失败时保留寄存器和系统时间快照，
    // 便于判断目标时间是否已过或芯片是否处于不允许发送的状态。
    clearEvents();
    dwt_setrxtimeout(0);
    if (dwt_writetxdata(sizeof(frame), frame, 0) != DWT_SUCCESS) {
      return false;
    }
    dwt_writetxfctrl(sizeof(frame) + FCS_LEN, 0, 1);
    dwt_setdelayedtrxtime(static_cast<uint32_t>(response_tx_time >> 8));
    const uint32_t status_before_start = dwt_readsysstatuslo();
    const int32_t tx_result = dwt_starttx(DWT_START_TX_DELAYED);
    if (tx_result != DWT_SUCCESS) {
      // 本驱动 SYS_TIME 只提供 40 位系统时间的高 32 位；低 8 位补零。
      // 失败后读取的时间仅用于诊断，不能当作发送命令瞬间的精确余量。
      uint8_t system_time_high[4] = {};
      dwt_readsystime(system_time_high);
      const uint64_t system_time_40 =
          static_cast<uint64_t>(readU32(system_time_high)) << 8;
      int64_t target_delta = static_cast<int64_t>(
          (response_tx_time - system_time_40) & kTimestamp40Mask);
      if (target_delta >= (1LL << 39)) {
        target_delta -= (1LL << 40);
      }
      const uint32_t status_after_start = dwt_readsysstatuslo();
      const uint32_t status_hi_after_start = dwt_readsysstatushi();
      const uint32_t system_state = dwt_read_reg(SYS_STATE_LO_ID);
      ESP_LOGW(TAG,
               "Delayed response TX rejected: rc=%" PRId32
               " status_before=0x%08" PRIx32 " status_after=0x%08" PRIx32
               " status_hi=0x%08" PRIx32 " hpdwarn=%u"
               " sys_state=0x%08" PRIx32 " now=0x%010" PRIx64
               " target_delta_dtu=%" PRId64 " tx_time=0x%010" PRIx64
               " rx_time=0x%010" PRIx64,
               tx_result, status_before_start, status_after_start,
               status_hi_after_start,
               (status_after_start & SYS_STATUS_HPDWARN_BIT_MASK) != 0,
               system_state, system_time_40, target_delta, response_tx_time,
               rx_timestamp_40_);
      return false;
    }
    state_ = RoleState::WaitingForResponseTx;
    return true;
  }

  void recoverResponderRx() {
    // 应答完成或启动失败后统一回到接收态；若立即重启失败则交给 RxRecovery
    // 状态重试。
    dwt_forcetrxoff();
    clearEvents();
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

  static void rxTimeoutCallback(const dwt_cb_data_t *) {
    // timeout 与 RX 错误统一转成软件标志，由角色状态机决定恢复方式。
    if (instance_ != nullptr) {
      instance_->onRxError();
    }
  }

  static void rxErrorCallback(const dwt_cb_data_t *) {
    if (instance_ != nullptr) {
      instance_->onRxError();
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
  int64_t rx_timestamp_us_ = 0;
  int32_t rx_clock_offset_raw_ = 0;
  uint64_t response_tx_time_ = 0;
  uint64_t response_actual_tx_timestamp_ = 0;
  uint32_t poll_tx_timestamp_ = 0;
  uint64_t poll_tx_timestamp_40_ = 0;
  uint64_t poll_tx_standard_timestamp_40_ = 0;
  TickType_t next_poll_tick_ = 0;
  TickType_t response_wait_started_tick_ = 0;
  bool tx_done_ = false;
  bool response_tx_timestamp_pending_ = false;
  int32_t last_tx_start_result_ = DWT_ERROR;
  bool rx_pending_ = false;
  bool rx_error_ = false;
  TickType_t next_status_tick_ = 0;
  TickType_t next_rx_retry_tick_ = 0;
};

RangingApp *RangingApp::instance_ = nullptr;
RangingApp ranging_app;

} // namespace

esp_err_t uwb_ranging_start() { return ranging_app.start(); }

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