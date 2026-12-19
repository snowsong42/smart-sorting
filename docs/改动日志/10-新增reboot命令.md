# 新增 reboot 命令

2026-12-20

- `logic/console.cpp`：`reboot` → 打印 `REBOOTING` → `Serial.flush()` → `delay(50)` → `NVIC_SystemReset()`。
  只软复位 MCU；三台驱动器不断电（USB CDC 会断开再重新枚举）。不检查 busy，与旧工程实现一致。
- `help` 与 `docs/系统逻辑.md` 的串口命令列表补充 `reboot`。
