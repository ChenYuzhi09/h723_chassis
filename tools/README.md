# H723 工具入口

| 用途 | 入口 |
| --- | --- |
| Keil 工程同步 | [sync_keil.bat](sync_keil.bat) 调用 [keil_sync.py](keil_sync.py) |
| DAP 连接 | [dap_openocd.cfg](dap_openocd.cfg) |
| Ozone IMU 采集 | [imu.jdebug](ozone/imu.jdebug) · [采集记录模板](ozone/capture_notes_template.md) |
| IMU 主机检查 | [imu_tests 的 CMake 入口](imu_tests/CMakeLists.txt) |
| 单轴系统辨识 | [fit_axis_identification.py](sysid/fit_axis_identification.py) 拟合惯量、阻尼和力矩偏置 · [录波与拟合说明](../doc/axis_identification.md) |

实车原始录波和临时结果存到 `h723_chassis/tmp/`。
