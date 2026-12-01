# 封闭空间多源环境监测终端（ESP32-C3）

基于 ESP32-C3 的封闭空间多元环境监测终端。复现并改造自开源项目
[abdurrafayk900-ship-it/esp32-env-monitor](https://github.com/abdurrafayk900-ship-it/esp32-env-monitor)（MIT），
完成平台迁移、传感器扩展、报警逻辑与 Web 交互的完整实现。

## 功能

- **多源感知**：SHT30 温湿度（I²C 0x44/0x45）、BH1750 光照（0x23）、MQ-2 可燃气体与 MQ-135 空气质量（ADC1）
- **本地闭环**：0.96" OLED 实时显示，蜂鸣器 + LED 三级声光报警，断网时本地链路独立工作
- **自适应模型**：冷启动预热保护、动态基线学习、迟滞与趋势预警、虚高基线自愈
- **Web 交互**：实时仪表盘、历史曲线、在线阈值配置（NVS 掉电保存）、一键消警、手动重学基线、CSV 导出
- **网络**：AP + STA 双模；网页扫描周边热点、异步连接、验证成功后才写入 NVS，掉线自愈

## 硬件连接

| 功能 | ESP32-C3 引脚 |
|---|---|
| I²C SDA / SCL | GPIO5 / GPIO6 |
| MQ-2 AOUT | GPIO0（ADC1_CH0） |
| MQ-135 AOUT | GPIO1（ADC1_CH1） |
| 有源蜂鸣器 | GPIO3 |
| 报警 LED | GPIO4 |
| 板载心跳 LED | GPIO7 |
| DHT11（可选） | GPIO10 |
| BOOT 按键 | GPIO9 |

> ESP32-C3 开启 Wi-Fi 后 ADC2 不可用，两路模拟气体必须接 ADC1（GPIO0~4）。

## 目录结构

```
firmware/
  envmon_c3/        主固件（Arduino）
    envmon_c3.ino   采样、报警、Web 服务、Wi-Fi 状态机
    page.h          内置网页（HTML/CSS/JS）
    README.md       版本记录、接口说明、实测与排障
    THIRD_PARTY.md  第三方代码与许可说明
  hw_selftest/      硬件自检固件
LICENSE             本项目许可证（MIT）
LICENSES/           第三方许可证原文
```

## 构建与烧录

1. 安装 Arduino ESP32 core 4.x，库：`Adafruit SHT31`、`Adafruit BusIO`、`BH1750`、`U8g2`。
2. 开发板选择 **ESP32C3 Dev Module**，Flash 4MB，Partition 按固件体积选择。
3. `USB CDC On Boot` 需按开发板串口芯片设置：CH340 板设为 `default`，原生 USB 板设为 `Enabled`。
4. 编译并烧录 `firmware/envmon_c3/envmon_c3.ino`。

仓库不包含自动烧录脚本与 Wi-Fi 凭据；STA 账号密码由设备网页配网后写入 NVS。
设备自身热点的默认密码为 `12345678`，仅用于首次配网，部署时建议在固件中修改。

## 许可证

本项目自身代码以 **MIT** 许可证发布，见根目录 [`LICENSE`](LICENSE)。

本项目复现自 `abdurrafayk900-ship-it/esp32-env-monitor`，其原始代码同样采用 MIT。
原版权声明与许可全文保存在 [`LICENSES/esp32-env-monitor-MIT.txt`](LICENSES/esp32-env-monitor-MIT.txt)，
复现内容与改造点详见 [`firmware/envmon_c3/THIRD_PARTY.md`](firmware/envmon_c3/THIRD_PARTY.md)。

## 致谢

- 复现基线：[esp32-env-monitor](https://github.com/abdurrafayk900-ship-it/esp32-env-monitor)（MIT，Copyright (c) 2026 Abdur Rafay Khan）
- 其他参考项目及其许可说明见 `firmware/envmon_c3/THIRD_PARTY.md`