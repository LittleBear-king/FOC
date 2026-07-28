# Experience

For low-voltage, low-resistance PMSM bring-up, do not assume the upstream example's startup alignment voltage is safe. Keep D-axis alignment small until these are verified:

- phase order
- current polarity
- encoder electrical offset
- current loop stability

Do not use manual debugger writes to `Sguan.status` as a power-stage stop. Add or use an explicit PWM output disable path when a true stop is needed.

