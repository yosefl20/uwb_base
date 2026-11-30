#include "battery.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

#include "iodef.h"

static const char *TAG = "app_main";

// adc
static adc_oneshot_unit_handle_t adc1_handle;
static adc_cali_handle_t adc1_cali_handle = NULL;
static bool has_cali = false;
// 分压电阻比例：(5.1k + 10k) / 5.1k = 2.9607843137
#define DIVIDER_RATIO 2.9607843137f

// 初始化 ADC1 及其校准
extern "C" void battery_adc_init(void) {
  // 1. 初始化 ADC 单元
  adc_oneshot_unit_init_cfg_t init_config = {
      .unit_id = BAT_ADC_UNIT,
  };
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

  // 2. 配置 ADC 通道（设置衰减和分辨率）
  adc_oneshot_chan_cfg_t config = {
      .atten = BAT_ADC_ATTEN,
      .bitwidth = BAT_ADC_BITWIDTH,
  };
  ESP_ERROR_CHECK(
      adc_oneshot_config_channel(adc1_handle, BAT_ADC_CHANNEL, &config));

// 3. 注册 ESP32-S3 的曲线校准（Curve Fitting Scheme）
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  adc_cali_curve_fitting_config_t cali_config = {
      .unit_id = BAT_ADC_UNIT,
      .atten = BAT_ADC_ATTEN,
      .bitwidth = BAT_ADC_BITWIDTH,
  };
  esp_err_t ret =
      adc_cali_create_scheme_curve_fitting(&cali_config, &adc1_cali_handle);
  if (ret == ESP_OK) {
    has_cali = true;
    ESP_LOGI(TAG, "ADC 校准初始化成功 (Curve Fitting)");
  } else {
    ESP_LOGW(TAG, "ADC 校准初始化失败，原因: %s", esp_err_to_name(ret));
  }
#endif
}

// 读取 4.2V 电池电压（单位：V）
extern "C" float get_battery_voltage(void) {
  int raw_val = 0;
  int voltage_mv = 0;

  // 1. 读取原始 ADC 数值
  ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, BAT_ADC_CHANNEL, &raw_val));

  // 2. 如果校准成功，转换为精准的毫伏值
  if (has_cali) {
    ESP_ERROR_CHECK(
        adc_cali_raw_to_voltage(adc1_cali_handle, raw_val, &voltage_mv));
  } else {
    // 如果未校准，使用 2.5dB 理论满量程 1420mV 进行粗略换算
    voltage_mv = (raw_val * 1420) / 4095;
  }

  // 3. 通过分压比例换算为电池的实际电压（mV 转 V）
  float battery_voltage = ((float)voltage_mv * DIVIDER_RATIO) / 1000.0f;

  ESP_LOGI(TAG, "Raw: %d, Pin Voltage: %d mV, Battery Voltage: %.2f V", raw_val,
           voltage_mv, battery_voltage);
  return battery_voltage;
}

extern "C" int get_battery_percent(void) {
  float vol = get_battery_voltage();
  if (vol >= 4.2f)
    return 100;
  else if (vol <= 3.3f)
    return 0;
  else
    return 100 * (vol - 3.3f) / (4.2f - 3.3f);
}