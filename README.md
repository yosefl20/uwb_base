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
