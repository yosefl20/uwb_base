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

esp_err_t uwb_ranging_start();
// 返回最近完成的一整轮；count 返回所需容量。尚无完整轮次时返回
// ESP_ERR_INVALID_STATE。无效或超过 2 秒的距离为 NAN，valid 为 false。
// timestamp_us 使用 esp_timer_get_time() 的启动后时间；失败时记录尝试结束时间。
esp_err_t uwb_ranging_get_results(UwbRangeResult *results, size_t capacity,
                                  size_t *count);