# 风标迎角与侧滑角串口驱动

ArduPlane 在独立 UART 上接收 ESP32-C3 采集板的测量值。两路可以独立开关、校零和反向。当前只用于机载日志和地面站显示，不改变 AHRS 估算、原生 AOA_SSA 消息、解锁判定或控制输出。本驱动与测试由 AI 辅助编写。

## MK1 单侧滑角配置

以一代 FlyingRC H7Wlite 的 `MatekH743-bdshot` 为例。如果 R4 空闲，采集板 TX（GPIO21）接飞控 R4（UART4_RX，SERIAL6），两端共地。采集板需供电，单向接收无需连接飞控 T4。保留 USART1（SERIAL2）的舵机协议 52。串口编号取决于具体板型，驱动本身不固定端口。

| 参数 | 示例值 | 用途 |
| --- | --- | --- |
| `SERIAL6_PROTOCOL` | 53 | 本分支的风标协议。只分配一个串口 |
| `SERIAL6_BAUD` | 115 | 115200 bit/s |
| `SERIAL6_OPTIONS` | 0 | 普通 UART，8N1 |
| `VANE_MASK` | 2 | 0 默认关闭，1 仅迎角，2 仅侧滑角，3 两路 |
| `VANE_SSA_OFS` / `VANE_AOA_OFS` | 0 | 对应风标在物理零位时采集板输出的角度，单位为度 |
| `VANE_SSA_REV` / `VANE_AOA_REV` | 0 | 0 保持方向，1 反向 |
| `VANE_GCS_HZ` | 5 | 各通道的地面站发送频率上限，0 关闭，最大 10 Hz |

修改串口设置后重启飞控。若改用其他空闲串口，只替换表中 SERIAL6 的编号。通道开关和校准参数在运行中可调。需要在未解锁时记录机载日志，可在台架测试期间设置 `LOG_DISARMED=1`，结束后恢复原值。

## 校准和检查

1. 以侧滑角为例，将风标固定在机身定义的零位，读取 `VANE.RawSSA` 或 USB 监视器的原始读数。采集板如果已经在此位置归零，通常保留 `VANE_SSA_OFS=0`。监视器的临时置零不会同步给飞控。
2. 将该读数填入 `VANE_SSA_OFS`。飞控先减去零位，再按 REV 反向，最后折算到 [−180°, 180°)。例如零位为 350°、板端读数为 2°，未反向时显示 +12°。向已知正方向轻拨风标，确认正负号。重新设置板端零位后应重新核对飞控偏置。
3. 在 Mission Planner 的 MAVLink Inspector 查看 `NAMED_VALUE_FLOAT` 的 `VANE_SSA` 或 `VANE_AOA`，单位为度。启用通道无效时发送 NaN。通道关闭或遥测关闭后停止发送，地面站可能保留旧值，需检查消息时间。
4. DataFlash 的 `VANE` 日志包含启用位 `Mask`、有效位 `Valid`、原始角度 `RawAOA/RawSSA` 和校正角度 `AOA/SSA`。两个掩码的最低位对应迎角，次低位对应侧滑角。只启用侧滑角且读数有效时，两列均为 2。禁用或无效的角度记为 NaN。

## 协议与时序

硬件 UART 每帧 11 字节，依次为 `AA 55`、迎角、侧滑角和两个角度共 8 字节的累加和低 8 位。角度为小端 IEEE 754 单精度浮点数。板端有效范围为 [0°, 360°)。无效角度只影响自身通道。校验失败的帧整帧丢弃，连续 250 ms 没有正确帧时清除有效位并记录一次失效。持续异常时发送限频提示，数据恢复后自动继续。

采集板目标为 100 Hz。驱动每次调度批量读取，逐帧提交日志，实际记录受飞控日志设置和负载限制。帧中没有序号、采集时刻或编码器状态字，`TimeUS` 为飞控解码或判定超时的时刻。同批帧的时间戳可能很接近。USB 文本调试口不能代替该二进制协议。

## 编译和回归测试

在 WSL 的 ArduPilot 根目录运行。SITL 默认包含风标和舵机驱动，硬件目标需要显式启用两者。

```sh
source ~/venv-ardupilot/bin/activate
export PATH=/opt/gcc-arm-none-eabi-10-2020-q4-major/bin:$PATH
./waf configure --board sitl --no-submodule-update
./waf plane -j5
python -B libraries/AP_AirAngle/tests/sitl_air_angle.py
python -B libraries/AP_FeetechSTS/tests/test_sts_sitl.py

./waf configure --board MatekH743-bdshot --enable-FeetechSTS --enable-AirAngle --out=build/FlyingRC_H7WliteMK1 --no-submodule-update
./waf plane -j5
```

板端产物为 `build/FlyingRC_H7WliteMK1/MatekH743-bdshot/bin/arduplane.apj`。仿真使用隔离的临时目录和虚拟串口，无法验证实物的连线、安装方向或机械零位。
