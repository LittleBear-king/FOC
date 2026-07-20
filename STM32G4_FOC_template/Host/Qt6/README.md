# Odriver Qt6 Host

这是基于 Qt 6 / QML 的串口上位机初始版本。

## 构建

使用 Qt Creator 打开 `Host/Qt6/CMakeLists.txt`，选择包含 Qt Quick、Qt SerialPort 和 Qt Charts 的 Qt 6 Kit，然后配置并构建 `OdriverHost`。

命令行构建示例：

```powershell
cmake -S Host/Qt6 -B Host/Qt6/build -G Ninja -DCMAKE_PREFIX_PATH=C:/Qt/6.x.x/msvc2022_64
cmake --build Host/Qt6/build
```

## 当前功能

- Qt Quick/QML 主界面
- 串口枚举、打开和关闭
- 921600 baud、8N1 串口设置
- 固定帧头、长度、序号和 CRC16 的二进制协议解析
- 实时状态显示
- 参数写入入口
- 故障清除入口
- 波形数据缓存和实时曲线显示

当前固件还没有接入对应的串口协议服务，因此上位机需要在固件协议实现后进行联调。
