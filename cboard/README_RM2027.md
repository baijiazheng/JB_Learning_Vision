# RMUL 2027 V1.0.0 — 裁判系统与自定义界面联调工程

> 后续修复：在线／离线功率选择已恢复，详见 `README_POWER_FALLBACK.md`。本文为历史版本说明，其中裁判系统离线停输出的描述不再适用。

版本：V1.0.0 UI/通信复查版，依据用户上传 `rmul2026(1).zip` 和《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》（2026-10-29）。在上一份 `RMUL2027_referee_V1.0.0_bench_project.zip` 基础上继续修改。

**本工程是只读状态显示和协议联调版本，不是可直接参赛的固件。** 发射机构输出锁定为零（包括舵机），裁判系统关键包超时或底盘电源关闭时底盘输出清零；超级电容不启用原增功率逻辑。保留原电机控制源码，不新增发射控制功能。未进行 Keil ARM 完整编译、链接或实车测试。没有提供新 HEX。

## 1. 使用与核对

1. 另存备份，解压完整工程。打开 `rmul2026/MDK-ARM/DevC.uvprojx`，选择 Debug Target，执行 Rebuild all target files。
2. 第一次只做断开执行机构动力的通信台架测试。使用电源管理模块 User 串口，USART1 115200/8N1，检查 RX/TX、共地与电平。不要误接独立图传链路。
3. 保留原 Flash 配置和标定数据，本次不需要 `config init`。不要全片擦除。旧的 HEX/AXF 编译产物未打包。
4. 观察下面的 Watch 变量。收到 CRC 和长度均正确且车号有效的 `0x0201` 后才启动 UI 发送；数据来自裁判系统或模拟器，不会凭空生成有效数据。
5. 实物联调须验证 UART DMA、RTOS 栈空间和时序、选手端 UI 实际显示；底盘及电容功率控制还须独立校准并核对 RMUL 1V1 专项规则，不可直接带载运行或参赛。

## 2. 新版自定义界面

使用官方常规链路 `0x0301`，不需要额外串口或独立 MQTT 应用。自动使用有效机器人 ID 确定对应选手端 ID。按 1920×1080 的官方画布重排旧模式指示和新增遥测文字，中央区域保留给图传画面；左、右各10行，底部保留方向及电容指示图形。英文简写避免自定义图形字符编码不兼容。

| 位置 | 标签 | 数据来源 |
|---|---|---|
| 左1 | RM27 ID / LV | 0x0201 机器人编号、等级 |
| 左2 | HP | 0x0201 当前/最大血量 |
| 左3 | 1V1 / GAME | 0x0001 比赛类型、阶段和剩余秒数 |
| 左4 | PWR LIMIT | 0x0201 底盘功率上限，W |
| 左5 | BUFFER | 0x0202 缓冲能量，J |
| 左6 | REF / CH PWR | 0x0201、0x0202 有效性及底盘电源位 |
| 左7 | CAP | 本地电容状态与百分比（原有估算值） |
| 左8 | WARN | 0x0104 等级、编号、次数 |
| 左9 | CONTROL | 0x0003 己方/对方累计控制度 |
| 左10 | RFID | 0x0209 两个原始位图，以十六进制显示 |
| 右1–3 | CHAS / GMBL / CTRL | 本地控制模式（不等于电机反馈正常） |
| 右4 | SHOOT: BENCH LOCK | 台架发射机构输出锁定的明确提示 |
| 右5 | LAST SPD | 0x0207 最近一次有效17mm测速数据，m/s |
| 右6 | LAST FREQ | 0x0207 最近一次17mm发射频率，Hz，及接收年龄s |
| 右7 | ALLOW | 0x0208 自身17mm允许发弹量 |
| 右8 | SPD LIMIT | 0x0201 下发的初速度上限，仅显示 |
| 右9 | HEAT | 0x0202 17mm热量 / 0x0201 热量上限，仅显示 |
| 右10 | COOL | 0x0201 每秒冷却值，仅显示 |

以上数据只作状态显示及诊断，不生成发射、瞄准或其他新控制命令。`0x0207` 是事件包，LAST 是历史测量而非当前连续测量；未收到、身份失效、无效数值时用 `--` 表示。频率和速度独立检查；接受 17mm 类型且机构编号为1的测速事件。不会用零值代替缺失数据。速度值的格式化范围只是显示边界，不是赛事限速。各标签不保证均在 RMUL 1V1 环境发送；实际以裁判系统及规则为准。

### 发送与刷新策略

- 唯一三字节图形名 `R2A`–`R2T`（文本）、`R2X`/`R2Y`（图形）。全部使用第7层。
- 新连接/换车号/通信会话失效后，依次清理本项目的旧图层0–7并重新添加；可能清除这些层中其他团队自定义内容。旧 Demo/AI UI 事件只出队不绘制，新界面不新增或改变AI控制行为。旧 UI 封包函数保留在源码中，但主任务走新的单一刷新路径。
- 最短成功发送间隔40ms（不超过25Hz，官方上限30Hz）。每次发送最新一行或两图形，DMA忙则不改发送缓存，HAL拒绝请求不推进刷新状态。定时进行修改帧，并约每10秒删除第7层重新添加以恢复漏绘。实际完整刷新大约1.1秒或更慢，重建时会短暂闪烁。
- 关键周期包本地时效500ms、一般低频状态2500ms、本地队列样本1000ms。这些是工程的保守诊断策略，不是官方固定阈值。实际链路完全断开、车号无效时无法再发送提示给选手端，旧画面可能停留，必须结合官方连接状态判断；恢复后重新建图。未提供接收方确认机制，`tx_ok` 只表示HAL接受发送。

## 3. 2027 常规串口协议

| 命令 | 数据长度 | 支持范围 |
|---|---:|---|
| 0x0001 | 11 | 比赛状态 |
| 0x0002 | 1 | 比赛结果 |
| 0x0003 | 24 | 血量、控制度等 |
| 0x0101 | 8 | 场地事件，两个32位字 |
| 0x0104 | 3 | 判罚 |
| 0x0105 | 3 | 飞镖状态（保存） |
| 0x0201 | 17 | 性能、血量、功率上限、电源位、初速度上限 |
| 0x0202 | 14 | 缓冲能量和热量；前8字节保留，不作电压/电流/功率 |
| 0x0203 | 12 | 本机器人位置 x/y 和朝向 |
| 0x0204 | 7 | 增益 |
| 0x0206 | 7 | 伤害状态（只读） |
| 0x0207 | 7 | 测速事件（只读） |
| 0x0208 | 8 | 允许发弹量、金币（只读） |
| 0x0209 | 6 | RFID |
| 0x020A | 6 | 飞镖选手端状态（保存） |
| 0x020B | 40 | 其他兵种位置（原始字节） |
| 0x020C | 2 | 雷达状态（原始字节） |
| 0x020D | 14 | 哨兵状态（原始字节） |
| 0x020E | 8 | 雷达决策信息（原始字节） |
| 0x0303 | 12 | 小地图交互（只保存，不控制） |
| 0x0301 | 6–118 | 交互接收保存；已实现官方六类 UI 子命令封包 |

参照官方文档印刷第3–6页、第8–19页、第23–29页、第34页、第38页、第75–80页。`0x0201` 功率位于偏移10，初速度上限位于偏移12，电源位于偏移16；`0x0202` 缓冲能量位于偏移8，17mm热量偏移10；`0x0207` 机构ID偏移1、频率偏移2、实际初速度偏移3。所有固定长度均有编译期检查，CRC 与原工程校验表对照。

独立图传串口（921600）及自定义终端 MQTT/Protobuf、0x0310/0x0311，不属于本次常规链路 UI 适配；未接入。旧0x0304 不在上传的2027串口命令表中，不假设0x0311为键鼠格式。未修改DR16或其键位映射。

## 4. 重要代码文件

- `User/device/referee_protocol_2027.h`：数据结构、字段长度、有效性和会话失效。
- `User/device/referee_stream.h`：按 data_length、CRC 解析字节流。
- `User/device/referee_ui_2027.h`：显式字节序和位域封包。
- `User/device/referee_dashboard_2027.h`：新增20行状态格式化、图形名、刷新调度。
- `User/device/referee.c`、`referee.h`：循环DMA、UI发送任务入口、每包独立遥测分发。
- `User/task/referee.c`：200Hz接收轮询、消息队列、本地样本时间戳。
- 上一联调版已修改 `User/module/chassis.c`、`User/module/cap.c`、`User/task/ctrl_shoot.c`、`User/task/user_task.h`、`Core/Src/usart.c`、`DevC.ioc`；本轮不改变这些文件的控制策略。

已逐字节对照用户最新原始ZIP：`User/module/shoot.c`、`gimbal.c`、`config.c`、`User/device/can.c`、`dr16.c`、`User/component/cmd.c`、`mixer.c`、`pid.c` 和 `MDK-ARM/DevC.uvprojx` 均未改变。包括已有摩擦轮方向、CAN分配、遥控键位、PID、Flash配置结构。本轮仅新增头文件和测试，不需要在Keil项目中手工增加编译单元。

## 5. Keil Debug Watch

```
ref.ref_status
ref.data.good_packets
ref.data.bad_length
ref.data.invalid_id
ref.data.unknown_cmd
ref.data.session_epoch
ref.stream.bad_header
ref.stream.bad_crc16
ref.rx_errors
ref.rx_overruns
ref.rx_restarts
ref.tx_ok
ref.tx_fail
ref.data.meta[REF27_STATUS]
ref.data.meta[REF27_POWER]
ref.data.meta[REF27_SHOOT]
ref.data.meta[REF27_ALLOWANCE]
ref.data.robot_status.robot_id
ref.data.robot_status.chassis_power_limit
ref.data.power_heat.chassis_pwr_buff
ref.data.robot_status.bullet_speed_limit
ref.data.shoot_data.bullet_speed
ref.data.shoot_data.bullet_freq
ref.data.power_heat.shoot_id1_17_heat
ref.data.bullet_remain.bullet_17_remain
referee_shoot.shoot_seen
referee_shoot.shoot_ms
referee_shoot.status_valid
referee_shoot.power_valid
referee_shoot.allowance_valid
ui.dashboard
referee_chassis
referee_cap
task_runtime.stack_water_mark.referee
```

`shoot_seen`表示接收过事件包（不保证其中浮点值有物理意义），`shoot_ms`为该事件本地接收时间；单独看数值非零不能判断有效。只有 `status_valid` 等标志成立时才将对应的周期数据视为新鲜，历史值保留在`ref.data`供排查。

## 6. 三轮复查与测试

1. 协议对照：核对上传 PDF 的数据长度、关键字段偏移、红蓝车号映射、UI内容长度、图形位字段、CRC8/16；没有用保留字节冒充测量值。
2. 代码与调度：修复身份失效后旧遥测残留、缺失值误报、UI图形名、刷新饥饿与发送失败重试；检查单任务独占TX缓存及控制队列只读分发。对两Target共17个相关C文件进行34项主机Clang语法检查。
3. 主机测试与集成：19组通用协议、9组UI调度/格式化、7组调用真实referee.c的模拟UART/DMA收发测试，共35组通过。AddressSanitizer/UndefinedBehaviorSanitizer打开。测试不是HAL真实硬件、RTOS调度、ARM链接或实车功率验证。

复现（Linux/macOS，Clang；Python3）：

```
sh tests/referee_2027/run_tests.sh
python3 tests/referee_2027/check_transport.py
python3 tests/referee_2027/check_syntax.py
```

实测日志在 `tests/referee_2027/test_results.txt` 和 `syntax_check.txt`。未取得2027 RMUL专项规则完整文件，也未取得实际裁判系统/超级电容固件协议或实车记录；无法作比赛合规性或最终可用性保证。
