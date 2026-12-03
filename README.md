# UWB定位主机 (Soul UWB Master)

## 硬件

- MCU： Esp32 S3 N4
- Flash： 4MB
- UWB: 安信可 BU03
- 按键：开机，Reset，Boot

## IO定义

| IO          | 类型      | 功能       |
| ----------- | --------- | ---------- |
| 0           | 输入      | 自定义按键 |
| 5           | SD卡      | CMD        |
| 6           | SD卡      | CLK        |
| 7           | SD卡      | D0         |
| 8           | 输入(ADC) | 电池电压   |
| 9           | SPI       | CS2        |
| 10          | SPI       | CS1        |
| 11          | SPI       | MOSI       |
| 12          | SPI       | SCLK       |
| 13          | SPI       | MISO       |
| 14          | 输出      | 蓝色LED    |
| 17          | 输出      | 电源使能   |
| 21          | 输入      | IMU中断1   |
| 47          | I2C       | SDA        |
| 48          | I2C       | SCL        |
| 1,2,4,40    | 扩展IO    |            |
| 41,42,45,46 | 扩展IO    |            |

## LED模式定义

| 状态 | 指示灯 | 说明 |
| ---- | ------ | ---- |
| 关机 | 熄灭   |
| 工作 | 常亮   |

## 私有无线指令

## 固件

### 多基站 SS-TWR 测距

在 `main/iodef.h` 中配置各块板，然后分别编译烧录：

| 设备   | UWB_RANGING_INITIATOR | UWB_INITIATOR_ID | UWB_RESPONDER_ID |
| ------ | --------------------- | ---------------- | ---------------- |
| 移动端 | 1                     | 1                | 不使用           |
| 基站 1 | 0                     | 不使用           | 1                |
| 基站 2 | 0                     | 不使用           | 2                |
| 基站 3 | 0                     | 不使用           | 3                |

移动端的 `UWB_RESPONDER_IDS` 默认是 `{1, 2, 3}`，可按实际部署调整。
当前工程保留基站角色配置；基站 ID 必须唯一，范围为 1..255。

测距流程：移动端向列表中的一个基站发送 Poll，只有目标基站延迟 5 ms 应答。
移动端同时校验发起端 ID、基站 ID、序号和帧长度，再按原有 SS-TWR 公式计算距离。
成功、异常距离、接收超时或发送失败都会结束当前尝试并推进到下一基站；
站间等待 20 ms，整轮结束后等待 500 ms 再开始下一轮。缺席基站不会阻塞其余基站。

新版空中帧使用 magic `0xD4`，多字节时间戳采用小端序，以下长度不含硬件 FCS：

| 帧       | 布局                                                  | 长度    |
| -------- | ----------------------------------------------------- | ------- |
| Poll     | magic / type / initiator_id / responder_id / sequence | 5 字节  |
| Response | 同上帧头 / poll_rx_ts / response_tx_ts                | 13 字节 |

两个时间戳各 4 字节，偏移分别为 5、9；Response 的 TX 时间仍包含 TX 天线延迟。
移动端与全部基站都必须更新，新协议不兼容旧版 `0xD3` 固件。

`uwb_ranging_get_results(results, capacity, &count)` 将最近完整轮次复制给调用方，
支持跨任务读取。`count` 返回所需数组长度；容量不足返回 `ESP_ERR_INVALID_SIZE`，
尚未完成一轮或本机为基站时返回 `ESP_ERR_INVALID_STATE`。
每项包含 `responder_id`、`sequence`、`round_id`、`distance_m`、`timestamp_us`、`valid`。
时间使用启动后的微秒数；有效样本记录接收事件时间，失败项记录尝试结束时间。
异常距离或失败项的 `valid=false` 且距离为 `NAN`；读取时超过 2 秒的样本也会失效。
仅接受有限且满足 `0 <= distance_m < 1000` 的距离，不将负值钳位为零。

后续定位应按基站 ID 关联已知坐标，检查同一 `round_id`、所有所需项的 `valid`
及采样时间差，再进行解算。各基站依次采样，并非同一时刻的同步观测。
目前未接入坐标求解，也未实现多个移动端之间的避碰时隙调度。

## NVS

编辑nvs数据文件：

```
vim nvs_default.cvs
```

分区生成：

```
${ESP_IDF_PATH}/components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py generate nvs_default.cvs nvs_default.bin 0x10000
```

分区烧录

```
esptool.py --chip esp32s3 --port /dev/cu.usbmodem11201 write_flash 0x9000 nvs_default.bin
```
