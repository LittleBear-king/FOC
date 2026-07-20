# Flash 配置存储

## 1. 当前布局

STM32G431 内部 Flash 为 128 KiB。链接脚本给应用保留前 112 KiB，最后 16 KiB 用于 NVM：

```text
应用：0x08000000 .. 0x0801BFFF
NVM ：0x0801C000 .. 0x0801FFFF
```

NVM 分为两个 8 KiB slot。实现位于 `Odriver/Platform/Storage/nvm_flash.c`，配置宏位于 `Odriver/Platform/product_config.h`，布局必须与 `STM32G431XX_FLASH.ld` 一致。

## 2. 双槽提交

每个 slot 包含头部、配置 payload 和校验信息。保存时写入另一个 slot，最后写入有效标记；启动时选择 sequence 最大且校验有效的 slot。写入中断时，旧 slot 仍可使用。

```text
读取两个 slot
  -> 选择最新有效 slot
  -> 读取并校验配置
  -> 应用配置

保存
  -> 确认所有电机未 armed
  -> 擦除备用 slot
  -> 写 payload 和 CRC
  -> 提交有效标记
  -> 复位重新加载
```

## 3. 运行入口

- `ODrive::save_configuration()`：保存配置。
- `ODrive::erase_configuration()`：擦除配置并恢复默认值。
- CANopen `0x2400`：通过设备命令触发保存、擦除和复位。
- `ODrive::clear_errors()` 不会擦除 NVM，只清除运行时错误状态。

## 4. 安全约束

- 电机 armed 或输出 PWM 时禁止擦写 Flash。
- Flash 擦写会阻塞 CPU，可能导致控制中断丢失。
- 下载器的 full chip erase 会擦掉 NVM，调试保存功能时应使用只擦应用区的方式。
- 增加应用代码后必须检查是否仍小于 112 KiB；不能覆盖 NVM 区。

## 5. 验证清单

1. 首次启动无有效 slot 时使用默认配置。
2. 修改一个配置，保存后自动复位并能恢复修改值。
3. 擦除后复位，配置恢复默认值。
4. 保存过程中断电，重启仍能读取旧 slot。
5. 人为破坏 CRC，系统拒绝该 slot 并选择另一 slot 或默认配置。
6. armed 状态保存被拒绝，且不产生 Flash 写操作。
