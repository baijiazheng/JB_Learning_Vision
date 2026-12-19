# 01 地图
现在整车实现视觉用的路线:不用传统CV2(armor.\*),用YOLO来直接识别装甲板(detector.\*)

## 模块表
| 模块 | 职责 |
|detector|是全传统的CV2对armors进行判断|
|tracker|内部框架齐全,有solver来进行2D->3D的解算,对armors进行配对,进行EKF滤波,最后输出稳定targets列表|
|planner|MPC(model Predictive Control)规划,就是根据targets直接获取规划PLAN|
|gimbal|云台的通讯,直接通过串口给C板|
|yolo|从YOLO后端直接拿出来armors列表|

## 数据流
YOLO → armors → tracker.track() → targets → planner.plan() → gimbal.send()

## 三个问题的答案
① 主线程：...
② 规划线程：...
③ 135-141 行：...