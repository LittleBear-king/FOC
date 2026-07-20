# CANopen 对象字典临时工作区

此目录用于通过 CANopenEditor 维护和生成本工程的 CANopenNode 对象字典。

建议目录结构：

```text
Tools/CANopenOD/
├── ODrive_G4_CANopen.xpd
├── generated/
│   ├── OD.c
│   ├── OD.h
│   └── ODrive_G4_CANopen.eds
└── README.md
```

使用原则：

1. `.xpd` 文件作为对象字典的源文件。
2. CANopenEditor 的输出先生成到 `generated/`。
3. 生成结果验证通过前，不覆盖 `Tools/CANopenOD/generated/OD.h` 和 `Tools/CANopenOD/generated/OD.c`。
4. 不要长期手工修改生成的 `OD.c` 和 `OD.h`。

初始模板位于：

```text
Middlewares/Third_Party/CANopenNode/example/DS301_profile.xpd
```
