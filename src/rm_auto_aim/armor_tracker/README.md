# armor_tracker_node
- [armor\_tracker\_node](#armor_tracker_node)
  - [armor\_tracker](#armor_tracker)
    - [enemy model](#enemy-model)

## armor_tracker
选择跟踪目标，使用 11D 整车运动模型（EnemyModel）进行预测

### enemy model
整车运动模型  
通过 11D EKF 模型进行预测，状态量为：  
车中心坐标及速度 `xc, v_xc, yc, v_yc`  
装甲板高度及速度 `za, v_za`  
装甲板朝向角及速度 `yaw, v_yaw`  
半径与高度差 `r1, r2, dz`




















  