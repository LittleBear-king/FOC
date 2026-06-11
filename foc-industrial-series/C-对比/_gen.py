# -*- coding: utf-8 -*-
"""Generate C05 FW comparison document."""
target = r"C:\baidunetdiskdownload\ODrive-master\ODrive-master\docs\foc-industrial-series\C-对比\C05-弱磁控制策略对比.md"

lines = []
def a(s=""):
    lines.append(s)

# TITLE
a("# FOC弱磁控制策略全对比：从理论到工程实践")
a()
a("> **文档版本**: v1.0  ")
a("> **分析对象**: ODrive / VESC / SimpleFOC / ST MCSDK  ")
a("> **核心发现**: ODrive当前版本(v0.5.x)没有独立弱磁控制模块，仅有电压饱和时的简单积分衰减处理  ")
a("> **分析维度**: 8个技术维度 × 4个开源项目 = 覆盖弱磁控制全链路  ")
a("> **代码引用**: 所有代码片段均来自实际源码文件，标注文件名和行号  ")
print("Phase 1 done, lines:", len(lines))

with open(target, "w", encoding="utf-8-sig") as f:
    f.write("\n".join(lines))
print("Phase 1 written")
