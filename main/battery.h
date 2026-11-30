#ifndef _BATTERY_H_
#define _BATTERY_H_

#ifdef __cplusplus
extern "C" {
#endif

void battery_adc_init(void);
float get_battery_voltage(void);
int get_battery_percent(void);

#ifdef __cplusplus
}
#endif

#endif // _BATTERY_H_