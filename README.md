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

### 多基站四帧 DS-TWR 测距

在 `main/iodef.h` 中配置各块板，然后分别编译烧录：

| 设备   | UWB_RANGING_INITIATOR | UWB_INITIATOR_ID | UWB_RESPONDER_ID |
| ------ | --------------------- | ---------------- | ---------------- |
| 移动端 | 1                     | 1                | 不使用           |
| 基站 1 | 0                     | 不使用           | 1                |
| 基站 2 | 0                     | 不使用           | 2                |
| 基站 3 | 0                     | 不使用           | 3                |

当前 `UWB_RESPONDER_IDS` 为 `{1}`；三基站部署时改为 `{1, 2, 3}`。
当前工程配置为移动端（`UWB_RANGING_INITIATOR=1`、`UWB_INITIATOR_ID=1`）；
编译基站固件时将角色改为 `0`，并配置对应的 `UWB_RESPONDER_ID`。
基站 ID 必须唯一，范围为 1..255。

测距流程：移动端向列表中的一个基站发送 Poll，目标基站延迟 2 ms 发送 Response；
移动端收到后延迟 2 ms 发送 Final，基站计算距离，再延迟 2 ms 发送 Report。
两端校验发起端 ID、基站 ID、序号和帧长度；移动端收到有效 Report 后才记录距离。
成功、异常距离、接收超时或发送失败都会结束当前尝试并推进到下一基站；
站间等待 20 ms，整轮结束后等待 500 ms 再开始下一轮。缺席基站不会阻塞其余基站。

新版空中帧使用 magic `0xD5`，多字节字段采用小端序，以下长度不含硬件 FCS：

| 帧       | 布局                                                  | 长度    |
| -------- | ----------------------------------------------------- | ------- |
| Poll     | magic / type / initiator_id / responder_id / sequence | 5 字节  |
| Response | 同上帧头                                              | 5 字节  |
| Final    | 同上帧头 / poll_tx_ts / response_rx_ts / final_tx_ts  | 17 字节 |
| Report   | 同上帧头 / valid / distance_mm                        | 10 字节 |

Final 携带移动端三个硬件时间戳的低 32 位，各 4 字节，偏移为 5、9、13；
Final TX 时间由对齐后的延迟发送目标加 TX 天线延迟预测，并在发送完成时核对。
基站结合本机 Poll RX、实际 Response TX、Final RX 时间戳计算非对称 DS-TWR：
`ToF = (RA * RB - DA * DB) / (RA + RB + DA + DB)`，其中
`RA = response_rx - poll_tx`、`DA = final_tx - response_rx`、
`DB = response_tx - poll_rx`、`RB = final_rx - response_tx`。
时间差先做无符号 32 位减法以处理回绕，再用浮点数计算乘积；零间隔或超过 40 ms 的间隔无效。
Report 的偏移 5 是 1 字节有效标志（1 有效、0 无效），偏移 6 是 4 字节无符号毫米距离。
有效距离四舍五入到毫米，上限为 999999 mm；无效报告的距离字段为 0，必须结合有效标志使用。
每个事务接收阶段的硬件超时为 40000 UUS，另有 100 ms 软件阶段 watchdog；
失败后移动端推进至下一基站，基站恢复连续监听。
移动端与全部基站都必须更新，新协议不兼容旧版 `0xD3`、`0xD4` 固件。
当前仍是单移动端依次访问基站，不包含多移动端仲裁或 TDMA。

`uwb_ranging_get_results(results, capacity, &count)` 将最近完整轮次复制给调用方，
支持跨任务读取。`count` 返回所需数组长度；容量不足返回 `ESP_ERR_INVALID_SIZE`，
尚未完成一轮或本机为基站时返回 `ESP_ERR_INVALID_STATE`。
每项包含 `responder_id`、`sequence`、`round_id`、`distance_m`、`timestamp_us`、`valid`。
时间使用启动后的微秒数；有效样本记录接收事件时间，失败项记录尝试结束时间。
异常距离或失败项的 `valid=false` 且距离为 `NAN`；读取时超过 2 秒的样本也会失效。
仅接受有限且满足 `0 <= distance_m < 1000` 的距离，不将负值钳位为零。

后续定位应按基站 ID 关联已知坐标，检查同一 `round_id`、所有所需项的 `valid`
及采样时间差，再进行解算。各基站依次采样，并非同一时刻的同步观测。
当前移动端已支持三基站二维坐标解算。坐标约定为：基站 1 是原点
`O=(0,0)`，基站 2 位于 X+ 轴 `B2=(Lx,0)`，基站 3 位于 Y+ 轴
`B3=(0,Ly)`。请在 `main/iodef.h` 中将
`UWB_RESPONDER_2_X_DISTANCE_M` 和 `UWB_RESPONDER_3_Y_DISTANCE_M`
改成实际的 `Lx`、`Ly`，单位为米。

每一整轮三个距离均有效时，移动端距离基站 1、2、3 的测量值分别为
`d1`、`d2`、`d3`，坐标按以下公式计算：

```text
x = (d1^2 - d2^2 + Lx^2) / (2 * Lx)
y = (d1^2 - d3^2 + Ly^2) / (2 * Ly)
```

日志输出格式为 `Initiator position: x=... m, y=... m`。公式只保证平面几何
解算，基站间距、基站共面程度和测距误差会直接影响坐标精度；三个基站依次测量，
移动端快速移动时一轮内也可能产生运动误差。
目前未实现多个移动端之间的避碰时隙调度。

### 单基站实测基线（2026-12-03）

单移动端与基站 1 的四帧 DS-TWR 已完成实测。所提供的基站日志中，
连续 #1～#23 均为 `valid=1`，未出现此前的大负距离或接收超时；
移动端所提供的 #1～#12 与基站对应序号的距离逐条一致，确认这些轮次的 Report 已收到。

| 指标             | 结果          |
| ---------------- | ------------- |
| 基站有效测距样本 | 23 / 23       |
| 平均距离         | 23.09 cm      |
| 中位数           | 23.10 cm      |
| 最小～最大距离   | 16.7～28.4 cm |
| 标准差（总体）   | 2.82 cm       |

上述数值仅描述本次短样本的测距分布；本次记录未重新确认真实间距，
不作为绝对测距误差或长期成功率指标。当前精度已接受，保留现有参数作为后续验证基线，
暂不增加距离补偿或滤波。

当前基线使用 channel 9、6.8 Mbps，TX/RX 天线延迟均为 16368 DTU；
Response、Final、Report 的延迟均为 2 ms，站间等待 20 ms，整轮结束后等待 500 ms。
基站的 Poll/Final 频偏诊断读取放在对应 Response/Report 延迟发送命令提交之后；
现有对比尚不足以认定该调整是此前异常的唯一原因。

下一步验证单移动端依次轮询三个基站时的测距成功率、距离稳定性及二维定位结果。
三基站轮询和二维解算已有代码支持，尚未完成本次硬件实测；当前两个定位基线长度配置均为
5.0 m，部署时须与实际基站坐标一致。多移动端仲裁与 TDMA 仍未实现。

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
