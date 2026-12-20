# 坐标标定台适配 release 工程

2026-12-20

- 把 `main/tool` 的标定台复制到 `release/tool/`：`coord_gui.py`、`corexy_panel.py`、`corexy_link.py`、`test_coord_gui.py`、`标定台.cmd`、`README.md`。
- 主控映射来源改为 release 的 `src/config.h`：读取 `cam1OriginU` / `cam1OriginV` 与 `cam1Plane[3][2]`，按 `geometry.cpp` 同一单应公式计算（`du=u-originU`，`dv=v-originV`，`d=1+H20·du+H21·dv`）。工具不再引用 `src/vision_geometry.h`（release 没有该文件）。
- 串口状态适配 release 的 `status` 四行：`INIT=` / `XY10=` / `M1=` / `OMEGA state=`。`ready_xy` 由 `STATE=2`、`CAL=1`、`MOVING=0`、rpm、`INIT` 与 `Z_US<=servoUpLimitUs` 得到；`HOLD=1`（夹着件）也给出原因并锁住动作。命令回显前缀改为 release 的 `GO XY10=` / `STEP10=` / `GRIP move queued=` 等。
- Z 上限/下限与夹爪边界从 release 的 `src/config.h` 读取（`servoStartUs`、`servoUpLimitUs`、`zProbeMaxUs`、`gripClosedNetPulses`、`gripOpenNetPulses`）；主机状态里不再有 `Z_MAX_US`。
- 地图/查询/方程窗口文字与 `README.md` 改为“主控映射（config.h 单应）”；候选拟合仍为仿射，仅供对照。
- 测试同步为新状态格式与 release 常量，新增单应读取/原点自检用例；`python tool\test_coord_gui.py -v` 9 项通过。
- 未改主控固件；未提交；未烧录。
