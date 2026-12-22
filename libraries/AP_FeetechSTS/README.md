# 飞特 STS3032 串口驱动（ArduPlane）

本分支用 FE-URT-2 转换飞控的普通 UART 和舵机的单线半双工总线。驱动按飞特 [FT-SCS 协议](https://ftservo.github.io/ftservo-wiki/reference/protocol/ft-scs/)同步写入目标位置，轮询读取[当前位置](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/)。限单圈位置模式，每圈 4096 个计数，支持一条总线、最多 8 台舵机。代码由用户与 AI 辅助开发，台架实测另行进行。

## 编译和仿真

在 ArduPilot 根目录运行。第一组命令生成仿真版本并在临时目录中测试虚拟串口。第二组生成指定的 Matek 双向 DShot 板端版本。

```sh
source ~/venv-ardupilot/bin/activate
export PATH=/opt/gcc-arm-none-eabi-10-2020-q4-major/bin:$PATH

./waf configure --board sitl
./waf plane
python3 libraries/AP_FeetechSTS/tests/test_sts_sitl.py

./waf configure --board MatekH743-bdshot --enable-FeetechSTS --out=build/FlyingRC_H7WliteMK1
./waf plane
```

板端文件在 `build/FlyingRC_H7WliteMK1/MatekH743-bdshot/bin/arduplane.apj`。本地 Plane 4.7.3 用单独的 `MatekH743-bdshot` 板型选择双向 DShot。此功能用于电调，STS 走独立串口。不要仅凭引脚兼容判断固件能否用于其他板卡。该版本 Matek 的 IMU 探测列表未包含 [H7Wlite MK2 当前规格](https://www.flyingrctech.com/zh/products/h7wlite-v2/)的双 BMI270。

## 先验证回读

下表假定串口空闲、两个舵机已分别设成 ID 1、2 和 1 Mbps。使用其他 ID 或速率时按实物调整。驱动不会更改舵机 ID、波特率、位置模式或 EEPROM。槽号、总线 ID 和输出通道是三个独立编号。

| 参数 | 示例 | 含义 |
| --- | --- | --- |
| `SERIAL2_PROTOCOL` | 52 | 本分支自定义协议。此板的 T1/R1 对应 USART1 与 SERIAL2，仅配置一条 STS 串口 |
| `SERIAL2_BAUD` | 1000 | 1 Mbps |
| `SERIAL2_OPTIONS` | 0 | FE-URT-2 负责换向，飞控使用普通全双工 UART |
| `FTS_MODE` | 1 | 0 默认关闭，1 只读，2 控制和回读。模式、串口参数改后重启 |
| `FTS_1_ID` / `FTS_1_CH` | 1 / 7 | 槽 1 对应总线 ID 1 和 SERVO7 |
| `FTS_2_ID` / `FTS_2_CH` | 2 / 8 | 槽 2 对应总线 ID 2 和 SERVO8 |
| `FTS_GCS_HZ` | 5 | 各槽实测角度的 MAVLink 最大发送频率，默认 0 关闭，最高 10 Hz |

`FTS_n_CH=0` 禁用该槽。启用槽的 ID 和通道均须唯一。SERVO 通道的实际可用数量取决于飞控配置。示例不改变原有 PWM 通道功能。

- MAVLink 的 `NAMED_VALUE_FLOAT` 名称按槽编号，如 `FTS1_DEG` 和 `FTS2_DEG`。有效回包才会产生新数据。失联后地面站可能仍显示上次的值，检查消息时间戳。
- 启用日志后，`CSRV.Id` 是从 0 开始的输出通道索引。SERVO7 对应 6。实测角度为 `Pos`，写入的目标角度为 `PosCmd`，单位均为度。两列按当前轮询通道配对，目标取自本次读取前成功发往串口的同步写。控制模式已发指令但回读超时时仍记录 `PosCmd`，`Pos` 记为 `NaN`。只读模式下无目标角度，丢失反馈时留下采样空隙。未解锁台架记录取决于原有的 `LOG_DISARMED` 设置。普通 `SERVO_OUTPUT_RAW` 仍表示控制输出。
- 角度 = (编码器计数 − `FTS_n_TRIM`) × 360 / 4096。只读模式下，可用当前 TRIM 加上实测角度 × 4096 / 360 并四舍五入，反算中立和两端的计数。同轴直驱还需核对实际舵面的零位与正方向。

## 启用控制前

按实际机械行程分别设置各槽的 `FTS_n_MIN < FTS_n_TRIM < FTS_n_MAX`，范围为 0～4095，不支持跨零行程。三者初值均为 2048，未标定时控制模式拒绝发送。按实际舵面分配 `SERVOn_FUNCTION`，禁用通道及电机、油门功能不能用作 STS 输出。驱动从最终 PWM 的 MIN、TRIM、MAX 分段映射，反向只在 `SERVOn_REVERSED` 配置一次。

**控制模式在飞机未解锁时也可能动作。** 硬件安全开关及安全掩码允许时，模式 2 会镜像舵面输出。任一有效槽被安全开关抑制或输出为零时，整组暂停写入，继续查询位置。停止写入不会主动卸扭矩或保证舵机回中。配置错误会停止整条总线的收发。FTS 不参与解锁判定，ArduPlane 的原生检查保持不变。运行中个别舵机掉线会轮询重试，仍向已配置组发送位置，反馈不参与飞控混控或闭环修正。

调度频率上限 100 Hz，受主循环和串口速率限制。正常每轮最多一次同步写和一次单机读。两台舵机在 50 Hz 主循环下各自回读频率约为 25 Hz，实际频率以日志为准。

## Mission Planner 消息

驱动启动后留 1 秒等待首次反馈。配置异常或任一启用舵机连续 1 秒没有有效位置回包时，驱动发送 `FTS unhealthy` 和具体原因。异常持续时每 5 秒提醒一次，全部恢复时报告一次 `FTS healthy`。告警只发送给活动的地面站，不写入机载 DataFlash 的 `MSG` 或新增错误字段。地面站保存的遥测记录仍可能包含这些消息。`FTS_GCS_HZ` 只控制实测角度的发送频率。健康提示用于识别配置和通信状态，无法单靠回包判断舵面是否卡滞。
