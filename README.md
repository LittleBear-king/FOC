# FOC NextGen – pure C11 research & industrial motor-control platform

独立重写分支；不依赖旧仓库固件。当前不是实机可上电发布版本。
详见 [architecture](docs/architecture.md)、[验证计划](docs/validation.md)。

```sh
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
```

## 调试入口
```sh
./build-host/test_control
./build-host/foc_benchmark
cd tools
python3 -m pyfoc --port /dev/ttyUSB0 --baud 2000000 probe
python3 -m pyfoc --port /dev/ttyUSB0 --baud 2000000 capture --seconds 5 capture.csv
```

SDK 串口功能依赖 pyserial。以上命令需要兼容协议的板端实现；当前主机验证仅覆盖 C/Python 仿真数据，不提供电机使能或在线写参。

## 图形上位机的离线入口
```sh
./build-host/foc_capture build-host/sil.focbin
PYTHONPATH=tools python3 -m pyfoc.replay build-host/sil.focbin build-host/sil.csv
# 浏览器打开 tools/studio/index.html，导入 build-host/sil.csv
```

时域、XY、FFT、主/旁路有效角度、故障和采样间隔视图，不发送电机指令。FFT 接受均匀采样，时间基依赖输入的 L1 频率。实际固件 DMA 与板级控制仍未接入；见 [STM32G4 端口验收契约](platform/stm32g4/README.md)。

## 电机发声
新增独立 MUSIC 模式、限流音符序列和用户自备 CSV 导入器。见 [电机发声设计与验收](docs/motor-music.md)；宿主命令 `./build-host/test_music` 可复现实测的仿真数据。没有真实电机声学或上电验证，UART 暂不开放音乐控制。

## ARM Cortex-M4F
已实际交叉编译全部静态库，新增对象级 ABI 与符号门禁及 CI 入口。详见 [交叉编译与静态验收](docs/cortex-m4f-build.md)；不是可刷机固件。

## 版本化电机参数（离线）
支持固定 FPC1 二进制记录、CRC32、兼容身份、版本 CAS 与可信范围校验；[参数事务](docs/parameter-transaction.md)。PC 可 pack/inspect；不支持在线写参或 Flash 持久化。

## 低速无感研究
新增 [HFI / IPD 增量电感离线可观性](docs/saliency-identification.md)；返回模 π 轴向及质量指标，绝不输出磁极方向或直接驱动硬件。

## 多工况软件在环
`./build-host/test_sil_matrix` 输出可机器解析的 PI/DPCC 对照 CSV；9×2 工况，[矩阵与证据边界](docs/sil-matrix.md)。

## 工程审查与修复
[2026-12-30 全库审计](docs/audit/2026-12-30/README.md)，含已复现的 P0/P1、覆盖率、复现附件和修复状态。后续加入 [只读遥测 v2 与安全录波导出](docs/telemetry-v2.md)。实际板型、物理保护、WCET与低速无感启动仍未完成验收。
