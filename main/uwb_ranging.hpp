#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

struct UwbRangeResult {
  uint8_t responder_id;
  uint8_t sequence;
  uint32_t round_id;
  double distance_m;
  int64_t timestamp_us;
  bool valid;
};

struct UwbPosition {
  uint32_t round_id;
  double x_m;
  double y_m;
  bool valid;
};

struct UwbAnchorConfig {
  uint8_t id;
  float x_m;
  float y_m;
  float z_m;
};

esp_err_t uwb_ranging_start();
// 更新指定基站坐标；坐标单位为米。
esp_err_t uwb_ranging_set_anchor(const UwbAnchorConfig *anchor);
// 读取指定基站坐标；坐标单位为米。
esp_err_t uwb_ranging_get_anchor(uint8_t id, UwbAnchorConfig *anchor);
// 返回最近完成的一整轮；count 返回所需容量。尚无完整轮次时返回
// ESP_ERR_INVALID_STATE。无效或超过 2 秒的距离为 NAN，valid 为 false。
// timestamp_us 使用 esp_timer_get_time() 的启动后时间；失败时记录尝试结束时间。
esp_err_t uwb_ranging_get_results(UwbRangeResult *results, size_t capacity,
                                  size_t *count);
// 按静态锚点坐标表将最近一整轮测距解算为二维位置。
// 结果轮次不完整、距离无效或坐标几何不满足时返回 ESP_OK，
// 但 position.valid 为 false。
esp_err_t uwb_ranging_get_position(UwbPosition *position);