# 导航架构与数据流

**导航决定下一步做什么，运行循环负责把它做完，再把结果交回导航。**
Hermes 真机和 Habitat 仿真共用这套搜索逻辑。真机上，项目选定目的地和朝向，Hermes 负责规划路径、避障和运动控制。

## 算法如何分层

地图决定探索顺序。视频、停稳扫描和到场环视共用一个 Hot62 R3 视觉进程。每帧只提取一次特征，同时输出物体框和场景标签，再按视角融合。只有停靠后的环视结果参与最终场景投票。

```mermaid
flowchart TD
    frame["环境观测 · 位姿、地图、RGB-D"]
    frame --> space["空间判断 · 可达区域与前沿"]
    frame --> features["Hot62 R3 · 共享图像特征"]
    features --> vision["物体检测头"]
    space --> decide{"按任务选择行为"}
    vision --> objects["同一物体至少 2 帧"]
    objects -.->|与任务相关的物体线索| decide
    history["搜索历史"] --> decide
    decide -->|探索| explore["规划扫描朝向、探索点或回退点"]
    decide -->|处理线索| approach["定位物体、选择停靠点"]
    explore --> motion["执行转向或移动"]
    approach --> motion
    motion -->|下一帧| frame
    motion -->|执行反馈| history
    features --> scene["场景分类头"]
    scene --> stable["同方向至少 3 帧一致"]
    stable -->|仅停靠环视| confirm["每个方向一票"]
    confirm -->|确认后结束，否则继续搜索| decide
```

图中展开了需要运动的分支。导航还可以原地等待、结束搜索，或先请求补充感知。

| 层次 | 要回答的问题 | 主要实现 |
| --- | --- | --- |
| 环境观测 | 机器人在哪，周围有什么？ | [Hermes 适配器](../src/robot_nav/platforms/hermes/adapter.py) 或 [Habitat 适配器](../src/robot_nav/platforms/habitat/adapter.py) 提供统一导航帧 |
| 环境理解 | 哪些地方可达，画面中有目标吗？ | [前沿提取](../src/robot_nav/navigation/frontiers.py) 计算可达自由区与未知区的交界，[视觉模型](../src/robot_nav/perception/models/vision/model.py)检测物体并判断场景，[多帧融合](../src/robot_nav/perception/temporal.py)核对连续观测 |
| 行为决策 | 继续探索，还是先处理目标？ | [导航入口](../src/robot_nav/navigation/navigator.py) 先处理当前线索和剩余历史线索，再考虑探索 |
| 动作规划 | 朝哪看，往哪走，停在哪里？ | [扫描](../src/robot_nav/navigation/scan.py) 选朝向，[探索](../src/robot_nav/navigation/exploration.py) 选前沿或回退点，[目标搜索](../src/robot_nav/navigation/target_search.py) 选停靠位姿 |
| 执行与反馈 | 动作完成了吗，失败后怎么办？ | [真机执行器](../src/robot_nav/platforms/hermes/motion_executor.py) 监控运动并报告结果，导航根据动作用途决定如何恢复 |

**两类任务共用检测、定位与停靠。** 场景任务多了本地物体清单和[环视确认](../src/robot_nav/perception/scene_confirmation.py)。
完整分支见[算法说明](algorithm.md)。

## 代码如何协作

上面的五层描述算法要解决的问题。[源码](../src/robot_nav/) 按职责分成六个目录。
例如，`navigation/` 同时负责空间计算、行为选择和动作规划，`pipeline/` 负责协调这些计算与实际设备。

```mermaid
flowchart TD
    entry["__main__.py"] --> launch["pipeline/launch.py · 装配组件"]
    launch --> runtime["pipeline/navigation_loop.py · 运行循环"]
    runtime <-->|取帧与执行动作| device["platforms/ · 真机或仿真"]
    runtime <-->|感知请求与结果| perception["perception/ · 视觉感知"]
    runtime <-->|决策输入与下一步| nav["navigation/ · 搜索决策"]
    device -.->|视频回调| perception
```

图中箭头表示运行时的数据往来。另有两个目录供各模块共用。
[interfaces/](../src/robot_nav/interfaces/) 定义帧、动作和底盘接口，提供坐标变换与净空计算。
[recording/](../src/robot_nav/recording/) 记录日志、计时和 Rerun 画面，不参与决策。

读代码先看 [navigation_loop.py](../src/robot_nav/pipeline/navigation_loop.py) 的 `run_navigation_cycle()`，
再看 [navigator.py](../src/robot_nav/navigation/navigator.py) 的 `navigate()`。一个运行周期通常经过以下步骤。

1. **取帧并接收结果。** 运行循环读取 `NavigationFrame`，取回已完成的感知结果，交给搜索核心更新状态。
2. **选择行为。** 搜索核心根据任务、当前帧和搜索历史返回 `NavigationResult`，给出更新后的状态，以及需要的感知或动作。
3. **按需补充感知。** 运行循环按决策采集扫描图或定位物体。拿到物体位置后，可用同一帧再次决策。场景环视则在一个周期内多次转向、取帧。
4. **执行并交回反馈。** 有动作时，运行循环等待适配器反馈。搜索核心处理可恢复失败，下一周期从实测位姿继续。设备故障或无法确认停止时中止运行。

**视频可以并行分析，运动要等反馈。** [启动代码](../src/robot_nav/pipeline/launch.py) 把感知回调交给适配器，
所以机器人移动时仍能分析画面。新线索不会抢占已经下发的动作。Hermes 稳定到位后允许交接，
此时固件任务可能仍在运行，详见[动作执行契约](chassis-interface.md#执行契约)。

## 跟着机器人找厨房

1. **在岔口选路。** [厨房预设](../src/robot_nav/perception/models/targets.json)列出冰箱、灶台、油烟机等线索。机器人扫描左右两边，按前沿跨度和路径长度选路。若先选左边，就记下右边供回退时使用。
2. **移动中看到冰箱。** R3 在最近 5 帧中至少两次看到同一台冰箱，感知模块保留命中框、同帧深度和拍摄位姿。当前动作返回后，运行循环在下一周期领取线索。途中拍到的厨房画面不计入到场投票。
3. **从新位置接近冰箱。** 运行循环先让底盘停稳。感知用[拍摄时的观测定位](../src/robot_nav/perception/object_localizer.py)，导航用**当前地图**选择停靠点。如果有人挡路导致 Hermes 停滞，底盘先取消动作。停稳后人已走开，就重发一次原停靠点。若同一处持续受阻，按首次出发时的通道范围建墙，再交回导航换点。
4. **环视确认厨房。** 找冰箱到此就完成了。找厨房时，[运行循环](../src/robot_nav/pipeline/navigation_loop.py)让底盘每个方向连拍 5 帧。至少 3 帧认出厨房，该方向才给厨房投一票。每个方向的场景判断用于整圈投票，物体框用于在明确否决时排除已定位的错误线索。转回原朝向并停稳后，按[本轮投票](algorithm.md#发现线索后怎样接近)决定结束或继续搜索。

## 谁维护哪些数据

| 需要记住的事实 | 由谁维护 | 什么时候使用 |
| --- | --- | --- |
| 哪些格子自由、占用或未知 | 平台适配器维护地图，每帧提供只读的 `ObstacleMap` | 判断视线、选点、检查路径和可视化 |
| 平移是否停滞、停稳后前方是否持续受阻 | Hermes [运动监控](../src/robot_nav/platforms/hermes/motion_blockage.py) 保存本次位姿窗口和首条有效路径，[运动执行器](../src/robot_nav/platforms/hermes/motion_executor.py) 在停车复核期间保留首帧候选位置 | 停滞即取消。确认持续受阻才建墙，否则由[适配器](../src/robot_nav/platforms/hermes/adapter.py) 最多重发一次原目标 |
| 当前帧有哪些前沿和移动候选 | [前沿计算](../src/robot_nav/navigation/frontiers.py) 在同一帧、同一组排除点下复用结果，换帧后失效 | 扫描看完整边界，[探索决策](../src/robot_nav/navigation/exploration.py) 根据历史选择前进或回退 |
| 哪些方向检查过、哪些分支待回退、当前在处理哪条线索 | 搜索核心更新 `SearchState`，运行循环传给下一周期 | 选择下一步，避免重复探索，处理动作失败 |
| 哪张图产生了线索、哪些任务还在分析 | [SemanticPerception](../src/robot_nav/perception/session.py) 管理视频窗口、连拍队列、定位快照、待领取线索和已否决实例 | 后台检测、登记扫描覆盖、用历史画面定位 |

例如，激光已扫过门口，扫描照片也已提交，但模型还没返回结果。地图可以显示通道可走，搜索状态仍把这个视角记为待分析。

## 真机只维护一份占用历史

**地图固定在 Hermes 世界坐标系中。相机移动时，变化的是本次允许更新的区域。**
Hermes 自身负责全方向 SLAM。上层借用底盘地图的原点、分辨率和尺寸，
由 [laser_map.py](../src/robot_nav/platforms/hermes/laser_map.py) 用实时激光测距更新栅格。

```text
激光射线与扫描时位姿 ─┐
                     ├→ 逐格筛选 → 累积占用 → 叠加人工墙 → 只读快照
相机内参、图宽与外参 ─┘
```

每次只更新相机水平视场内、距光心不超过 5 m 且有激光证据的格子。其余格子保留原值，初始为未知。
激光与 RGB-D 独立采集。D435i 深度用于目标定位和判断哪些边界点实际可见。
每份激光快照同时携带本帧实际命中的格心。停稳后，运动执行器用新帧判断同一小范围是否持续受阻，再决定是否写入[人工墙](algorithm.md#hermes-人工墙)。

| 用途 | 使用的数据 |
| --- | --- |
| 视线和目标射线定位 | 读取原始占用边界 |
| 探索选点和目标停靠 | 从已知自由格中排除车身净空不足的位置 |
| 路径检查 | 按选点时的快照累计剩余路径中的未知长度 |
| 停车复核 | 从停稳后的首帧开始，逐帧检查前方固定范围内的激光命中，历史占用不参与计时 |
| 人工墙延伸 | [适配器](../src/robot_nav/platforms/hermes/adapter.py) 在首次下发平移前保留只读快照，重发时复用。[人工墙模块](../src/robot_nav/platforms/hermes/virtual_walls.py) 按快照判断两侧边界，在当前地图上写墙 |
| Rerun | 画出占用、人工墙和净空带，再叠加路径与前沿 |

例如，机器人背对门口时，有人移走了椅子。上层地图暂时保留椅子的位置。
等门口重新进入视场、激光穿过原来的障碍格，地图才会更新。坐标与运动约定见[底盘接口](chassis-interface.md)。

## 启动与退出

- 只读预检直接读取设备状态和一帧数据，跳过模型、导航循环与清图。
- 正式运行先解析任务类别，准备日志和可视化。推理进程加载 R3 检测权重和配套场景头。校验并预热成功后再[创建设备或仿真环境](../src/robot_nav/platforms/setup.py)。
- Hermes 会先取消已有任务、清空底盘地图并启用建图，然后连接相机。默认在取得首张激光快照后前移 1 m，再进入搜索循环。
- 退出时先处理残留动作并关闭设备采集，再释放感知资源、结束日志。随车的外部相机发布器独立运行，详见 [Hermes 使用说明](hermes.md)。
