RMUL 云台校准命令说明（校准链路复核版）
==========================================

推荐命令：

1) 查看当前校准状态
   gimbal-calib status

   显示：
   - 当前 robot 参数名
   - Yaw/Pitch reverse 状态
   - Flash中保存的 Yaw 零点
   - Flash中保存的 Pitch 上限
   - 经过 reverse 后的有效上限/下限
   - pitch_travel_rad（rad/deg）
   - 当前 Yaw/Pitch 编码器、转速、CAN反馈年龄

2) 标定底盘跟随用 Yaw 机械零位
   将云台朝向底盘正前方并完全停稳：
   gimbal-calib set-yaw-zero

   注意：
   - 这个命令只标定“底盘跟随云台”的 Yaw 零位。
   - 它不是 Pitch 零点，也不是 Pitch 限位。
   - 保存成功后必须重启 C 板。

3) 标定 Pitch 软件上限
   将 Pitch 抬到最高“安全位置”（不要顶机械硬限位，建议留 1~2°）：
   gimbal-calib set-pitch-max

   - 命令会检查 CAN 反馈是否新鲜。
   - Pitch 仍在转动时拒绝写入 Flash。
   - 保存后会显示由 pitch_travel_rad 推算出的软件下限。
   - 保存成功后必须重启 C 板。

4) 测量实际 Pitch 总行程
   先完成 set-pitch-max 并重启；再把 Pitch 移到最低安全位置并停稳：
   gimbal-calib measure-pitch-travel

   输出：
   - 从已保存 Pitch MAX 到当前位置的实际编码器行程（rad / deg）
   - 当前 config.c 中 pitch_travel_rad（rad / deg）

   此命令只测量，不写 Flash。
   若两者差异明显，应把 User/module/config.c 中对应机器人参数的
   .pitch_travel_rad 修改为实测总行程，重新编译烧录。

5) 帮助
   gimbal-calib help

兼容旧命令：
   set-mech-zero
     兼容别名，实际仅保存 Yaw 零点；推荐改用 gimbal-calib set-yaw-zero。

   set-gimbal-limit
     兼容别名，保存 Pitch 上限；推荐改用 gimbal-calib set-pitch-max。

重要提示：
- config init 会清空机器人/操作手选择以及所有存储校准数据。
  执行后必须重新进行陀螺仪和云台校准。
- 校准命令会拒绝使用超过 20 ms 的旧云台 CAN 数据。
- 相关轴转速超过 30 rpm 时拒绝保存，避免移动中误标定。
- 新版底盘模块使用 mech_zero 的运行时副本，不再原地修改 task_runtime.cfg 中
  从 Flash 读取的原始 Yaw 校准值。
