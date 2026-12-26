# 01 地图
```现在整车实现视觉用的路线:不用传统CV2(armor.*),用YOLO来直接识别装甲板(yolo.*)```

## 模块表
| 模块 | 职责 |
|---|---|
|detector|是全传统的CV2对armors进行判断|
|tracker|内部框架齐全,有solver来进行2D->3D的解算,对armors进行配对,进行EKF滤波,最后输出稳定targets列表|
|planner|MPC(model Predictive Control)规划,就是根据targets直接获取规划PLAN|
|gimbal|云台的通讯,直接通过串口给C板|
|yolo|从YOLO后端直接拿出来armors列表|

## 数据流
YOLO → armors → tracker.track() → targets → planner.plan() → gimbal.send()

## 三个线程的总结
```
① 主线程：确定当前模式->获取一帧和时间戳->
    获取当前时间戳t的IMU的姿态(四元数q)和云台状态gs(yaw,pitch,速度,弹速,底盘速度)->
    更新新的旋转矩阵(能把云台状态转换为世界坐标系下的新矩阵)->
    完成init部分--开始自瞄分区AUTO_AIM:
        yolo.detect()得出装甲板armors列表->
        自车速度补偿(具体见下)得出ego_vel放在tracker里面EKF滤波->
        tracker.track() 获取到该帧的targets列表->
        target_queue.push() 将该帧的列表放到队列之中->
        每秒打印[runtime]fps/detect/track/frame_age
    若空闲IDLE分区:
        直接发送gimbal.send(false,false,0,0,0,0,0,0)
    
② 规划线程：是从主线程中取数据计算,再发信息给C板,稳定100Hz发数据
    固定每10ms:从targets队列里面取目标,MPC(plan预测)算出来,发串口信息给C板
    该规划线程存在的必要意义:避免所有主线程卡住进度,让C板收不到信息.固定100Hz控制云台

③ 自车速度补偿(后加的)：chassis_velocity_从云台坐标系中获取速度再转到世界坐标系,取xy两维的数据形成ego_vel
```