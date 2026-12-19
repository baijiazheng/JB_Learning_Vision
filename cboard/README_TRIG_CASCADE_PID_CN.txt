拨弹电机“位置外环 + 速度内环”修改说明
========================================

本版本针对 M2006 拨弹电机在原“位置PID直接输出电流”结构下，轻碰后容易左右高频震荡的问题进行修改。

一、控制结构
------------
原结构：
  拨弹盘目标角度 -> 位置PID -> M2006电流

现结构：
  拨弹盘目标角度
        ↓
  位置外环（输出目标M2006转子RPM）
        ↓
  速度内环（反馈直接使用CAN返回的rotor_speed）
        ↓
  M2006归一化电流输出

同时增加：
1. 不再对0~2PI循环角度计算D项，避免角度跨0时微分尖峰。
2. M2006转速反馈增加60Hz二阶低通。
3. 目标位置附近增加输出轴角度死区。
4. 进入死区后先由速度环刹车，速度足够低后电流直接置0，避免齿隙附近持续正反打。

二、步兵/default当前参数
----------------------
位置外环：
  trig_pid_param.k          = 5000.0
  trig_pid_param.out_limit  = 4500.0 RPM
  I = 0, D = 0

速度内环：
  trig_speed_pid_param.k         = 0.00030
  trig_speed_pid_param.out_limit = 0.70
  I = 0, D = 0

速度反馈低通：
  low_pass_cutoff_freq.in.trig = 60 Hz

到位参数：
  trig_angle_deadband = 0.015 rad，约0.86°输出轴
  trig_stop_rpm       = 50 RPM（M2006转子速度）

三、调参顺序
------------
1. 如果仍然是“高频左右震荡”，先降低速度内环：
   trig_speed_pid_param.k：0.00030 -> 0.00025 -> 0.00020

2. 如果运动过程中稳定，但目标点附近来回摆：
   trig_pid_param.k：5000 -> 4000 -> 3500
   或将 trig_angle_deadband：0.015 -> 0.020 rad

3. 如果完全不抖但拨弹太软/太慢：
   优先把 trig_speed_pid_param.k 从0.00030逐步加到0.00035、0.00040；
   仍然偏慢时再提高 trig_pid_param.out_limit，例如4500 -> 5000 RPM。

4. 在位置和速度P环没有稳定之前，不建议增加I项。

四、主要修改文件
----------------
User/module/shoot.h
User/module/shoot.c
User/module/config.c

五、注意
--------
- trig_pid_param.out_limit 在本版本中单位已经变为 RPM，不再是归一化电流。
- trig_speed_pid_param.out_limit 才是拨弹M2006的归一化电流限幅；0.70约对应CAN指令7000/10000。
- CAN层没有改M2006电流缩放，仍使用原工程 CAN_M2006_MAX_ABS_LSB = 10000。
- default/步兵与hero两套射击参数都已经同步加入速度内环，避免切换机器人参数后字段缺失。
