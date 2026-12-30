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
