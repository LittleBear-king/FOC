# Common 通用算法库

该目录只放和具体电机控制、MCU 外设无关的基础算法，目标是让它能被 FOC、通信、参数管理、测试工具复用。

- `common_math.*`
  浮点绝对值/限幅、角度归一化、`sin/cos` 等基础数学工具。
- `common_pi.*`
  带积分限幅和简单抗饱和的通用 PI 控制器。
- `common_filter.*`
  一阶低通滤波器，适合电流、速度、母线电压等信号的轻量滤波。
- `common_ramp.*`
  斜坡限速器，适合速度给定、启动频率、电流给定的变化率限制。

约定：Common 层不包含 `stm32xxx_hal.h`，也不包含 FOC 专有的 Clarke/Park/SVPWM。
