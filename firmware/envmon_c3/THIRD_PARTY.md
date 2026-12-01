# 第三方代码与许可

本项目以 **abdurrafayk900-ship-it/esp32-env-monitor** 为复现基线，原项目采用 MIT 许可证。

- 基线仓库：https://github.com/abdurrafayk900-ship-it/esp32-env-monitor
- 基线许可证：MIT（Copyright (c) 2026 Abdur Rafay Khan）
- 许可全文：[`LICENSES/esp32-env-monitor-MIT.txt`](../../LICENSES/esp32-env-monitor-MIT.txt)
- 复现内容：传感器采样流程、WiFi + WebServer 结构、JSON 数据接口、阈值报警与声光输出、5V→3.3V 分压设计。
- 本项目改造：ESP32-C3 引脚重排（I2C 5/6、ADC1 0/1）、BME280→SHT30、增加 MQ-2、板载 OLED（U8g2 软件 I2C）、自适应基线（中值+MAD）、三级报警+迟滞、趋势预警、安全评分、Web 配置、NVS 持久化、报警日志与 CSV、AP+STA 双模。

参考（未复制代码）：
- Farizrmd/esp32-air-quality-monitor（MIT）：历史曲线与校准流程思路
- 28anmol/ESP32-Environmental-Monitoring（MIT）：PM2.5/MQ-135 PPM 换算思路
- yumobuilds/yumo-pulse（PolyForm Noncommercial）：ESP32-C3 + OLED + Web 平台参考
- guohj2021/ESP32-FreeRTOS-BEM280-MQ5-0.96OLED-AliyunIoT（无许可证）：仅阅读思路，未复制

使用/修改 MIT 代码时，请在本文件与源码头部保留原版权与许可声明。

本项目自身新增与改造代码以 MIT 许可证发布，见仓库根目录 `LICENSE`。