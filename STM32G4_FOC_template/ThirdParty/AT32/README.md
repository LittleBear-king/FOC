# AT32M412 第三方库（Vendor）

本目录包含从雅特力 `AT32M412_LV_MC_Library_Porject_V2.1.5`（下载包）引入的文件，
用于将 ODrive 风格算法移植到 AT32M412-LV-Motor-EV 评估板。

## 目录结构

```
ThirdParty/AT32/
├── FirmwareLibrary/          # 雅特力标准外设固件库（AT32M412_416_Firmware_Library）
│   ├── drivers/              # 外设驱动（adc/tmr/cmp/op/spi/usart/can 等）
│   └── cmsis/                # CMSIS 内核 + 设备支持（含启动文件与链接脚本）
└── BSP/                      # 从 pmsm_foc_magnetic_encoder 工程提取的板级支持
    ├── at32m412_416_clock.c  # 系统时钟配置（180MHz PLL）
    ├── at32m412_416_clock.h
    └── at32m412_416_conf.h   # 外设模块使能配置
```

## 来源与许可

- 来源：`C:\Users\Admin\Downloads\AT32M412_LV_MC_Library_Porject_V2.1.5`
- 工程：`at32m412_lv_motor_ev/at32m412/pmsm_foc_magnetic_encoder`
  （用户已在该工程上以 KTH7824 编码器方案跑通）
- 版权：雅特力科技（Artery Technology），BSP 文件头部有版权与免责声明
- 固件库版本：`AT32M412_416_Firmware_Library V2.0.1`

## 说明

- 原始的 `KTH7824.c/.h`（mclib 版）未引入：本项目使用自带的
  `Odriver/Drivers/KTH7824/kth7824.c` 驱动 + `at32m412.cpp` 中的 SPI2 后端。
- `mclib`（雅特力电机控制库）未引入：本次移植保留项目自身算法，仅复用固件库与 BSP。
- `at32m412_416_clock.c` 已移除对 `mc_lib.h` 的依赖（改用 `at32m412_416_conf.h`）。
