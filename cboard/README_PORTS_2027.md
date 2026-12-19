# RMUL 2027 C 型板接口互换（通信台架联调版）

> 后续修复：在线／离线功率选择已恢复，详见 `README_POWER_FALLBACK.md`。本文为历史版本说明，其中裁判系统离线停输出的描述不再适用。

基线：`RMUL2027_referee_UI_reviewed_bench.zip`。本轮按审核后的方案只迁移通信接口；不加入裁判系统 CLI 命令。原 2027 裁判系统及 UI 代码、功率控制、CAN、遥控、PID、Flash 配置及原摩擦轮源码均保持不变。请优先阅读本文，旧 README 中提到 USB CLI 的地方已不适用于本版。

## 接口分配

| C 型板接口 | STM32 外设 | 用途 | 参数 |
|---|---|---|---|
| UART1（3Pin） | USART6 | CLI | 115200、8N1、无流控 |
| Micro USB | USB FS CDC | 原视觉二进制协议的通信诊断/只读遥测 | USB CDC，主机可按 115200 8N1 打开（仅元数据） |
| UART2（4Pin） | USART1 | 裁判系统及 UI | 原配置 |
| DBUS | USART3 | DR16 | 原配置 |
| CAN1/CAN2 | CAN1/CAN2 | 原设备 | 原配置 |

UART1 仍为 TTL 串口，不是 USB 物理口。用兼容 3.3V 逻辑的 USB-TTL：转换器 TX→板 RX、RX→板 TX、GND→GND；不接转换器 VCC，主控独立供电。Micro USB 用支持数据的 USB 线直接连接上位机。USB 产品字符串改为 `QUT RM AI Bench`，保持原 VID/PID 和 CDC 类；操作系统可能仍缓存旧名称，设备号也可能变化。

## CLI

打开 USART6 对应的 USB-TTL COM 口，115200、8N1、无流控。上电即发送 `rm>`，若连接较晚，按一次回车即可看到新提示。支持整行粘贴、CR/LF/CRLF、退格及多条短命令。每条命令最多 63 个 ASCII 字符；遇到非法字节、超长或检测到接收断流时，丢弃整行至下一换行，不执行截断命令。

保留 `help`、`endian`、`stats`、`config init/list/set`、`cali-gyro`、`set-mech-zero`、`set-gimbal-limit` 的原有命令逻辑。新增两个接口诊断命令（没有任何 `ref` 命令）：

- `uart stats`：USART6 接收字节、丢弃、溢出、错误、重启及发送完成统计。
- `ai status`：USB 配置状态、收发统计、CRC 候选帧数量、最近是否收到有效帧。仅用于通信台架诊断。

执行 Flash 写入、标定等耗时命令时，请等提示符重新出现后再输入下一条命令。缓冲区有限，不承诺无限长粘贴或任意长中断阻塞期间的无损接收。本轮扩大 CLI 输出缓存到 1024 字节，并把输出作为字符串而不是格式字符串打印。

## USB 通信和安全范围

保留 `Middlewares/Third_Party/Protocol/protocol.h` 原样以及原有上行包的字节布局和 CRC。USB CDC 收到的实际 Len 字节写入独立缓冲区；收发与 CLI 完全分离。断开、复位、挂起、缓存溢出会使旧接收会话失效。发送使用独立静态缓冲区，忙时跳过本次提交，不覆盖在途数据。接收重装返回失败时由任务重试；第三方 USB 库中部分底层错误可能未向上传递，仍需实机验证。

原 Task_Ai 保留 250Hz 调度、原格式的只读遥测发送和 CRC 诊断。**本版刻意不把 USB 接收的数据发布到控制指令队列，自动控制相关通知保持中性，原协议和原控制函数的源码保留。** 因此只验证接口、数据帧和上位机通讯，不是可直接投入比赛的完整视觉自动控制固件。原协议下行没有独立帧头；CRC 搜索得到的是诊断候选帧，不具有认证作用，也不保证噪声环境下绝无误判。视觉端源码未提供，无法验证实际软件兼容性。

## 缓冲区和资源

- USART6：DMA2 Stream1 循环 RX 512 B；1024 B 软件 RX 队列；DMA2 Stream6 普通 TX 1024 B。
- USB：64 B FS OUT 包缓存；1024 B 软件 RX 队列；128 B 独立发送缓存，另有初始化 TX 缓存；AI 任务单次最多读取 256 B。
- CLI 和 AI 任务原频率/栈配置保留（CLI 空闲时 1 tick 轮询，AI 250Hz）。无新增 RTOS 任务，无新增动态收发队列。新增静态缓存需要通过 Keil map 文件及实际堆栈水位验证。CubeMX 配置同步了 USART6 RX 的循环 DMA；若重新生成 CubeMX 代码，应复查本轮手工修改的 CDC 回调和工程文件。

## 编译和验收

1. 解压，打开 `MDK-ARM/DevC.uvprojx`，选择 Debug，Rebuild all target files。两个 Target 均已加入 `User/bsp/c/console.c`。本包未提供新的 AXF/HEX。
2. 断开执行机构动力，在 UART1 连接调试电脑，依次测试 `help`、`stats`、`uart stats`、`ai status`。不要为迁移接口执行 `config init`；保留已存标定参数。
3. 使用 Micro USB 验证 CDC 设备可枚举、拔插时无死机、USB 通信时 UART1 仍可执行命令。`ai status` 区分 USB 配置成功、数据包到达与候选帧有效，发送接受计数不等于对端确认。
4. 同时观察原裁判系统 Watch 变量与 UI，确认无回归。保持原台架限制：发射输出锁定，底盘裁判数据不新鲜时停输出，电容保守功率策略。未经硬件验证不要带动力测试。

## 审查记录

- `tests/ports_2027/test_results.txt`：15 组新接口主机测试，通过。测试链接真实 console/USB CDC/AI 诊断源文件，并用模拟 HAL 与 USB 栈；ASan/UBSan 严格模式通过。
- `tests/ports_2027/referee_regression.txt`：原裁判系统 35 组主机回归测试通过。
- `tests/ports_2027/syntax_check.txt`：DevC、Debug 各 25 个 C 源文件主机 Clang 语法检查通过。
- `tests/ports_2027/run_tests.py`：新接口测试复现脚本（Linux/Clang）。
- 工程核查：两个 Target 均仅加入一次 console.c；引用文件存在；关键原源码与基线逐字节一致；没有新增裁判系统 CLI 命令。

限制：未执行真实 Keil ARM 完整编译、链接、MCU 下载、USB 枚举、实时中断时序或实物串口压力测试；软件模拟不代表硬件验收。原视觉协议的实物兼容性、RAM/栈水位及长时间高负载接收仍需验证。此为通信台架联调工程，不是比赛固件。
