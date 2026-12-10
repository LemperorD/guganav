# guga_decision_common

决策方案共用的 ROS 输入层，包含：

- `DecisionInputHub`：只订阅一次机器人、比赛、RFID 和视觉汇总消息，提供线程安全
  快照与 TF 位姿查询。
- `Ros2InputNode`：BehaviorTree.CPP 输入节点，从 `DecisionInputHub` 读取数据，
  写入由行为树显式映射的输出端口。
- `WaypointNavigator`：不依赖 ROS 和 BehaviorTree.CPP 的顺序航点状态机。
  给定航点数组后，每次确认当前点到达，就自动切换到下一个点；数组清空后返回
  `SUCCEEDED`。

节点不绑定固定黑板键。树上按需映射端口，例如：

```xml
<Ros2Input HP="{HP}"
           ammo="{ammo}"
           enemy_count="{enemy_count}"
           game_progress="{game_progress}"
           rfid_supply="{rfid_supply}"
           rfid_center="{rfid_center}"
           robot_x="{robot_x}"
           robot_y="{robot_y}"
           pose_valid="{pose_valid}"/>
```

机器人状态是必需输入；未收到时节点返回 `RUNNING`。比赛、RFID 和视觉数据可以
稍后到达，对应的 `*_received` 端口用于区分“未收到”和“真实值为 false/0”。

## 顺序航点

`WaypointNavigator` 通过两个回调与具体导航实现解耦：

```cpp
guga_decision_common::WaypointNavigator navigator(
  [&](const guga_decision_common::Waypoint2D& waypoint) {
    return goal_controller.sendGoal(waypoint);
  },
  [&]() {
    goal_controller.cancelGoal();
  });

navigator.start({{1.0, 2.0, 0.0},
                 {3.0, 4.0, 1.57}});

// 每个控制周期由调用方判断当前点是否到达。
auto status = navigator.update(arrived);
```

`update(true)` 会弹出当前点并发送下一个点。最后一个点到达后，
`WaypointNavigator` 自动清空内部数组并返回 `SUCCEEDED`。

## 语义地图与底盘控制权

`semantic_map_node` 同时发布：

- `/semantic_map/tunnelmode`：路径前方 5 m 内是否经过隧道。
- `/semantic_map/near_tunnel`：当前位姿是否已进入隧道边界外 `near_distance` 范围。
- `/semantic_map/chassis_controllable`：最终底盘控制权，`1=交给电控`、
  `2=交回上位机`。

底盘控制权只在语义节点判定：接近隧道且 roll 尚未达到
`tunnel_roll_threshold_deg`（默认 `-80°`）时输出 `1`；变形完成后、roll
反馈无效或超时、TF 不可用时均输出 `2`。`sentry_comm` 只负责发布原始
`/serial/roll_position`，`nav_command_node` 只把最终结果写入共享内存。
`near_distance`、`tunnel_roll_threshold_deg`、`roll_timeout_sec` 均在语义地图
yaml 中按场地调整。
