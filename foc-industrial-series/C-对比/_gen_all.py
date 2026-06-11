# -*- coding: utf-8 -*-
"""Generate full C05 FW comparison document."""
target = r"C:\baidunetdiskdownload\ODrive-master\ODrive-master\docs\foc-industrial-series\C-对比\C05-弱磁控制策略对比.md"

import os
existing = ""
if os.path.exists(target):
    with open(target, "r", encoding="utf-8-sig") as f:
        existing = f.read()

with open(target, "w", encoding="utf-8-sig") as f:
    f.write(existing)  # Keep sections 1-7

with open(target, "a", encoding="utf-8") as f:
