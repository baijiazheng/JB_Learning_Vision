# RMUL2027 — Jetson 姿态遥测联调版

## 范围和限制

基于用户上传的 `RMUL2027_UART1_CLI_USB_AI_offline170(1).zip` 修改。本次只提供 Micro USB CDC 到 Jetson 的独立、只读 IMU 姿态遥测。没有接入视觉目标指令或发射控制，也没有增加射击相关遥测字段。本版不是同济 `sp_vision_25` 原生串口协议适配版：其原仓库的串口结构定义及接收实现未成功取得，不能声称兼容。请先用附带接收程序进行独立姿态通信验证。

默认使用新 RMIM v1 帧，旧 0xC4/0xA8 发送方式完整保留，可在 `User/device/ai_pose_telemetry.h` 中把 `AI_USB_POSE_TELEMETRY` 的默认值改为 0（或在 Keil 两个 Target 的宏定义中设置 `AI_USB_POSE_TELEMETRY=0`）恢复原格式。两个格式不混发。UART1（外壳标识）仍为 USART6 CLI；UART2 仍为裁判系统；DR16 和 CAN 均不变。170 W 离线功率逻辑及原有台架保护均不变；不需初始化 Flash 或修改 PID。

## 数据来源和频率

姿态解算任务从同一 IMU 更新周期复制四元数、原 AHRS 欧拉角和 BMI088 陀螺仪数据，送入原 AI 专用消息队列（不读取/抢占云台控制队列）。保留原 250 Hz AI 任务和 1 kHz RTOS tick；正常最多每 4 ms 提交一次 USB TX，14,000 B/s。只有新样本才发送；无效值、四元数范数平方不在 0.8～1.2、样本年龄大于 50 ms 或 USB 忙时不发送旧数据，不阻塞等待，不向执行机构发布任何控制请求。USB 发送成功指提交成功而非已被 Jetson 接收。

注意：四元数顺序 w,x,y,z。欧拉角单位 rad，直接保留工程 `AHRS_GetEulr()` 中的命名：yaw 为 Z 旋转，pit 为 X 旋转，rol 为 Y 旋转（不是常见的 pitch=Y、roll=X 命名）。gyro x/y/z 是校正后的 IMU 本体轴角速度，单位 rad/s，不等同于任意姿态下的欧拉角导数。此处未修改现有坐标系、安装方向和 AHRS 解算。C 板姿态不一定等于相机姿态，需要单独检查安装关系。采样时间为 AHRS 更新后 MCU 启动后的毫秒数（uint32，约 49.7 天回绕），不是相机硬件同步时间，也不是 UNIX 时间。采样序号为 IMU 更新序号，正常情况下由于 IMU 与发送任务频率不同可跳号。

## RMIM v1 数据帧（本次独立联调格式，56 字节）

所有多字节数值为小端，float 为 IEEE754 binary32。CRC 使用原项目 CRC16（初值 0xffff，反射多项式 0x8408，无最终异或），覆盖字节 0～53，尾部低字节在前。

| 偏移 | 字节数 | 字段 |
|---:|---:|---|
| 0 | 4 | ASCII RMIM |
| 4 | 1 | version=1 |
| 5 | 1 | payload_len=48 |
| 6 | 4 | sample_seq, uint32 |
| 10 | 4 | sample_ms, uint32 |
| 14 | 16 | q0,q1,q2,q3, float×4 |
| 30 | 12 | yaw,pit,rol, float×3 |
| 42 | 12 | gyro.x,gyro.y,gyro.z, float×3 |
| 54 | 2 | CRC16 |

## Jetson 接收

在无执行机构动力的台架条件下，用 USB 数据线连接 C 板 Micro USB 与 Jetson。先在 Keil 中打开 `MDK-ARM/DevC.uvprojx`，Rebuild 后下载（本包无新 HEX）。Linux 侧找到真实串口设备名：

```bash
ls /dev/ttyACM* /dev/serial/by-id/ 2>/dev/null
python3 -m pip install pyserial
python3 tools/jetson_pose_receive.py /dev/ttyACM0
```

把 `/dev/ttyACM0` 改为实际设备。若权限不足，应给用户 dialout 串口访问权限后重新登录；不要同时让其他程序打开同一串口。脚本每秒显示接收速率、CRC 错误、采样序号、MCU 时间、四元数、欧拉角和角速度，不发送控制数据。`Ctrl+C` 停止。若断开连接，重新运行脚本。`115200` 为 USB CDC line coding 元数据，不是 USB 实际速率限制。

Debug Watch 可看 `ai_pose_latest`、`ai_pose_sent`、`ai_pose_skipped`；原 `quat` Watch 变量保留。原 CLI `ai status` 仍可查看 USB TX/RX 统计（旧 RX 协议诊断的在线状态不代表此单向遥测是否被 Jetson 接收）。

## 变更和验证

应用源码仅涉及 `User/device/ai_pose_telemetry.h`（新增）、`User/device/ai.c`、`User/task/ai.c`、`User/task/atti_esti.c`、`User/task/init.c`、`User/task/user_task.h`。新增接收脚本与测试，原测试文件 `tests/ports_2027/test_ports.c` 增加 P16～P19。没有修改底盘、电容、裁判系统、UI、PID、CAN、CLI、USB BSP 或工程配置。

主机测试：19 组接口测试（含 4 组新增）、6 组 Python 解码、1 组真实 AI 任务模拟、35 组裁判/UI 回归、11 组功率回归，全部通过。DevC / Debug 相关 C 文件 54 项主机语法检查通过，包含旧格式开关。测试源码及日志在 `tests/jetson_pose_2027/`，其余回归测试仍在原目录。Keil ARM 完整编译、硬件 USB 吞吐和时序尚未验证；实际速率取决于 IMU、USB 与任务调度。新快照每项 48 B，比原四元数队列每项多 32 B，两项队列的数据空间净增加 64 B，未创建新任务。实际栈和堆余量应在真机确认。
