本版本基于用户上传的 rmul2026_autofire_fixed(3).zip 修改。

保留：
- V 键开启视觉 / 自瞄映射
- B 键打符映射
- 原有拨弹位置外环 + 速度内环
- 其余未涉及功能

本次主要修改：
1. 修复 Pitch ABS 控制、软件限位和 IMU Pitch 符号不一致。
2. 切换云台模式时用当前位置初始化 Yaw/Pitch 目标。
3. 云台闭环启动前等待 CAN + IMU 欧拉角 + Gyro 首帧有效数据。
4. 增加云台 CAN 反馈 last_update_ms，用于校准时判断数据新鲜度。
5. 增加 gimbal-calib 命令：help/status/set-yaw-zero/set-pitch-max/measure-pitch-travel。
6. 校准保存前检查 CAN 新鲜度、轴是否停稳；Flash 写入后回读校验。
7. 底盘使用 mech_zero 运行时副本，避免 reverse 处理修改 Flash 加载到 RAM 的原始校准值。
8. Config_Get 增加 Flash 擦除态/NaN 校准值保护；Config_Set 不再保存运行期指针。
9. config init 帮助明确提示会清空校准数据。

注意：
- pitch_travel_rad 数值仍保持原值，必须根据实车测量结果自行设置。
- MDK-ARM/DevC 旧编译产物已清理。请打开 MDK-ARM/DevC.uvprojx 重新完整编译后烧录。
