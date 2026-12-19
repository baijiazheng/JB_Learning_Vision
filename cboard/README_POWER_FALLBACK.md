# RMUL2027 在线／离线功率数据选择修复

基线：`RMUL2027_UART1_CLI_USB_AI_bench.zip`。按用户要求仅修复底盘和电容的裁判系统在线／离线数据选择，不进行其他功能扩展。

## 本次行为

| 条件 | 底盘功率限制 / 电容输入功率请求 |
|---|---|
| 未接裁判系统、裁判任务判定离线 | 原工程离线参数 `CHASSIS_POWER_MAX_WITHOUT_REF = 170.0f` W；不依赖旧的裁判缓存 |
| 裁判系统在线且 `0x0201`、`0x0202` 有效、底盘电源允许 | 沿用基线版本的在线缓冲能量算法及功率上限 |
| 链路在线但关键包缺失或超时、底盘电源禁止 | 保持基线的零输出保护，不能被当作离线 |
| 恢复连接 | 两个关键包均有效后使用实际下发数据 |

离线 170W 为原工程软件参数，不是 RMUL2027 比赛规定值或实测功率。电容离线默认输入功率也使用原工程的这一参数（原 `CAN_CAP_HandleOffline` 已使用此宏）；避免电容 CAN 反馈丢失时在裁判仍在线的情况下错误地改用离线功率。没有伪造缓冲能量或比赛状态，没有改变协议、CRC、接收频率、500ms 关键包时效、1500ms 链路离线阈值。通信明确错误时仍由原解析器判定离线。若裁判任务卡死导致旧的在线快照超时，保持原在线超时保护。

## 修改源码（6个）

- `User/device/referee.h`：离线功率宏恢复为原始 170.0f。
- `User/device/referee.c`：`Referee_PackChassis`、`Referee_PackCap` 使用真实链路状态；明确离线时分发默认功率，在线但数据不完整或禁止输出时不冒充离线。
- `User/module/chassis.c`：`Chassis_PowerLimit` 增加明确的原离线分支。原在线公式、有效性保护及 PID 后限幅保留。
- `User/module/cap.c`、`User/module/cap.h`：提取 `Cap_GetPowerLimit`，在线算法不变，离线使用默认功率。
- `User/task/cap.c`：电容反馈离线时也通过相同功率选择函数，不再无条件请求离线宏值。

其余已有源码、Keil 工程、CubeMX、UART1 CLI、USB AI、裁判 UI、DR16、CAN、PID、配置及标定均不变。未加入裁判 CLI。未改变上一版的其他台架限制（发射输出锁定、视觉接收不接入执行机构控制、在线电容不增功率）。2027 `0x0202` 的前8字节是保留位，原来依赖裁判实时功率的电容算法没有恢复；不能当作功率测量使用。如需另外改变该算法，应单独确定需求和测量来源。

## 测试与使用

打开 `MDK-ARM/DevC.uvprojx`，选择 Debug，Rebuild all target files。保留现有 Flash 参数，不必执行 `config init`。首先架空车轮并断开发射机构动力，确认 `ref.ref_status`、`referee_chassis.ref_status`、`referee_chassis.chassis_power_limit` 和 `chassis_out`；明确离线时软件功率上限应为170，不能据此认定电机输出或实际功率一定正确。

- `tests/power_fallback/test_results.txt`：新增11组模拟 UART/DMA 与真实功率函数测试，ASan/UBSan 通过（上电无裁判、在线只有单包、在线正常、底盘电源关闭、零功率/低缓冲、在线上限、链路在线而关键包超时、实际接收超时、重连、队列旧数据、非有限数保护）。
- `tests/power_fallback/regression.txt`：原裁判系统、UI 与接口回归50组通过。
- `tests/power_fallback/syntax_check.txt`：两个 Keil Target 各25个相关源文件的 Clang 主机语法检查通过。
- `tests/power_fallback/audit.txt`：相对于基线的逐文件字节对比。
- `tests/power_fallback/run_tests.py`：新增测试复现脚本（Clang 主机环境）。

尚未进行 Keil ARM 完整编译链接或实物测试，未生成新 HEX。保持原工程限功率算法，不保证其电气功率估计精度或比赛合规性。历史 README 中的“离线停输出”以本文件为准；其他限制仍保留。
