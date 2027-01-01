# 导航架构与数据流

**导航决定下一步做什么，运行循环负责把它做完，再把结果交回导航。**
Hermes 真机和 Habitat 仿真共用这套搜索逻辑。真机上，项目选定目的地和朝向，Hermes 负责规划路径、避障和运动控制。

## 算法如何分层

地图决定探索顺序。移动和扫描共用一路视频和一个 Hot62 R6 进程。同一帧的原视图和翻转视图共用权重，合并后只输出一组物体框和一个场景标签，同一视角只保留最近 5 个已推理帧。

```mermaid
flowchart TD
    frame["环境观测 · 位姿、地图、RGB-D"]
    frame --> space["空间判断 · 可达区域与前沿"]
    frame -->|连续视频 · 取最新帧| features["Hot62 R6 · 同帧双视图，共享权重"]
    features --> vision["候选框 · 区域修正 · 逐类筛选"]
    space --> decide{"按任务选择行为"}
    vision --> objects["同一物体至少 2 帧"]
    objects -.->|场景任务的引导线索| decide
    history["搜索历史"] --> decide
    decide -->|探索| explore["规划扫描朝向、探索点或回退点"]
    decide -->|处理线索| approach["定位物体、选择停靠点"]
    explore --> motion["执行转向或移动"]
    approach --> motion
    motion -->|下一帧| frame
    motion -->|执行反馈| history
    features --> scene["场景布局判断与拒识"]
    scene -->|通过拒识检查和单帧阈值| stable["同方向至少 3 帧一致"]
    stable -->|场景任务命中| found["立即请求停车"]
    found -->|确认停止| finish["记录观察位置和方向，完成"]
    objects -->|物体任务新线索| brake["取消探索或回退，确认停稳"]
    brake --> approach
```

图中展开了需要运动的分支。导航还可以原地等待、结束搜索，或先请求补充感知。

| 层次 | 要回答的问题 | 主要实现 |
| --- | --- | --- |
| 环境观测 | 机器人在哪，周围有什么？ | [Hermes 适配器](../src/robot_nav/platforms/hermes/adapter.py) 或 [Habitat 适配器](../src/robot_nav/platforms/habitat/adapter.py) 提供统一导航帧 |
| 环境理解 | 哪些地方可达，画面中有目标吗？ | [前沿提取](../src/robot_nav/navigation/frontiers.py) 计算可达自由区与未知区的交界，[视觉模型](../src/robot_nav/perception/models/vision/model.py)检测物体并判断场景，[多帧融合](../src/robot_nav/perception/temporal.py)核对连续观测 |
| 行为决策 | 继续探索，还是先处理目标？ | [导航入口](../src/robot_nav/navigation/navigator.py) 先处理当前线索和剩余历史线索，再考虑探索 |
| 动作规划 | 朝哪看，往哪走，停在哪里？ | [扫描](../src/robot_nav/navigation/scan.py) 选朝向，[探索](../src/robot_nav/navigation/exploration.py) 选前沿或回退点，[目标搜索](../src/robot_nav/navigation/target_search.py) 选停靠位姿 |
| 执行与反馈 | 动作完成了吗，失败后怎么办？ | [真机执行器](../src/robot_nav/platforms/hermes/motion_executor.py) 监控运动并报告结果，导航根据动作用途决定如何恢复 |

**物体任务需要定位并停靠，场景任务看到目标即可。** [感知模块](../src/robot_nav/perception/session.py)固定命中画面并通知执行器，执行器负责取消动作和确认停止。
完整分支见[算法说明](algorithm.md)。

## 代码如何协作

上面的五层描述算法要解决的问题。[源码](../src/robot_nav/) 按职责分成六个目录。
例如，`navigation/` 同时负责空间计算、行为选择和动作规划，`pipeline/` 负责协调这些计算与实际设备。

```mermaid
flowchart TD
    entry["__main__.py"] --> launch["pipeline/launch.py · 装配组件"]
    launch --> runtime["pipeline/navigation_loop.py · 运行循环"]
    runtime <-->|取帧与执行动作| device["platforms/ · 真机或仿真"]
    runtime <-->|视频窗口、线索与定位| perception["perception/ · 视觉感知"]
    runtime <-->|决策输入与下一步| nav["navigation/ · 搜索决策"]
    device -.->|视频回调| perception
    perception -.->|目标命中信号| device
```

图中箭头表示运行时的数据往来。另有两个目录供各模块共用。
[interfaces/](../src/robot_nav/interfaces/) 定义帧、动作和底盘接口，提供坐标变换与净空计算。
[recording/](../src/robot_nav/recording/) 记录日志、计时和 Rerun 画面，不参与决策。

读代码先看 [navigation_loop.py](../src/robot_nav/pipeline/navigation_loop.py) 的 `run_navigation_cycle()`，
再看 [navigator.py](../src/robot_nav/navigation/navigator.py) 的 `navigate()`。一个运行周期通常经过以下步骤。

1. **取帧并接收结果。** 运行循环读取 `NavigationFrame`，取回已完成的感知结果，交给搜索核心更新状态。
2. **选择行为。** 搜索核心根据任务、当前帧和搜索历史返回 `NavigationResult`，给出更新后的状态，以及需要的感知或动作。
3. **按需补充感知。** 扫描读取当前视角的视频窗口，等候时有新线索就优先处理。定位用命中时的画面和当前地图。场景命中在后台直接通知执行器。
4. **执行并交回反馈。** 有动作时，运行循环等待适配器反馈。搜索核心处理可恢复失败，下一周期从实测位姿继续。设备故障或无法确认停止时中止运行。

**运动中也能响应命中。** [启动代码](../src/robot_nav/pipeline/launch.py)把相机回调和目标命中信号接到适配器。
执行器在动作期间监听信号。确认命中后会取消正在执行的动作，确认停止后再由运行循环接手。
普通关联物体只提供引导，接近和停靠时重复检出物体也不会打断动作。详见[动作执行契约](chassis-interface.md#执行契约)。

## 跟着机器人找厨房

1. **在岔口选路。** 机器人优先扫描左右两边的门口，零星前沿尽量顺路看。按前沿跨度和路径长度选路，若先走左边，就记下右边供回退时使用。
2. **从走廊看到厨房。** 同一帧即使两个视图都识别出厨房，也只记一票。默认只给模型接受且置信度至少 0.60 的场景投票。最近 5 帧中厨房得 3 票，立即保留命中图、拍摄位置和相机朝向。执行器取消移动并确认停稳，任务完成。
3. **如果只看到冰箱。** [厨房预设](../src/robot_nav/perception/models/targets.json)把冰箱列为线索。即使场景头因视野不足而拒识，物体分支仍可给出超过冰箱阈值的框。两帧确认同一台冰箱后，运行循环可在当前动作结束时接收线索，用[历史 RGB-D 定位](../src/robot_nav/perception/object_localizer.py)，在当前地图上选择接近点。
4. **接近时继续看。** 转向冰箱时，路线外的家具不会触发建墙。有人横穿接近路线时，执行器请求停车，确认通道清空后可重发一次。途中一旦确认厨房就停车完成。到了冰箱旁仍未看到厨房，则从当前位置继续搜索。

## 谁维护哪些数据

| 需要记住的事实 | 由谁维护 | 什么时候使用 |
| --- | --- | --- |
| 哪些格子自由、占用或未知 | 平台适配器维护地图，每帧提供只读的 `ObstacleMap` | 判断视线、选点、检查路径和可视化 |
| 原规划是否受阻，移动是否停滞 | Hermes [运动监控](../src/robot_nav/platforms/hermes/motion_blockage.py) 记录首条有效路径、起步对准进度和位姿窗口。[运动执行器](../src/robot_nav/platforms/hermes/motion_executor.py) 保留命中位置和路段方向 | 路径上出现新障碍时停车复核。确认消失或单纯停滞时由[适配器](../src/robot_nav/platforms/hermes/adapter.py) 最多重发一次 |
| 当前帧有哪些前沿和移动候选 | [前沿计算](../src/robot_nav/navigation/frontiers.py) 在完整边界上标出小片，同一帧和同一组排除点下复用结果 | [扫描](../src/robot_nav/navigation/scan.py) 限制小片带来的额外转角，[探索决策](../src/robot_nav/navigation/exploration.py) 根据历史选择前进或回退 |
| 哪些方向检查过、哪些分支待回退、当前在处理哪条线索 | 搜索核心更新 `SearchState`，运行循环传给下一周期 | 选择下一步，避免重复探索，处理动作失败 |
| 哪些帧支持当前结论、哪张图产生了线索 | [SemanticPerception](../src/robot_nav/perception/session.py) 管理视频窗口、首次场景命中和待领取的定位快照 | 通知执行器、登记扫描覆盖、用历史画面定位 |

例如，激光已扫过门口，地图可以显示通道可走。只有扫描读到该方向的完整窗口后，搜索状态才会登记实际检查过的范围。

## 真机只维护一份占用历史

**地图固定在 Hermes 世界坐标系中。相机移动时，变化的是本次允许更新的区域。**
Hermes 自身负责全方向 SLAM。上层借用底盘地图的原点、分辨率和尺寸，
由 [laser_map.py](../src/robot_nav/platforms/hermes/laser_map.py) 用实时激光测距更新栅格。

```text
激光射线与扫描时位姿 ─┐
                     ├→ 逐格筛选 → 累积实测占用 → 可选补缝 → 叠加人工墙 → 只读快照
相机内参、图宽与外参 ─┘

首条有效路径 + 扫描位姿 → 沿路线取前方 0.8 m → 原始激光对照出发图 → 新增障碍停车复核
实时剩余路径 + 选点快照 → 检查人工墙和未知路段
```

每次只更新相机水平视场内、距光心不超过 5 m 且有激光证据的格子。其余格子保留原值，初始为未知。
Hermes 默认开启[相邻激光补全](algorithm.md#hermes-激光补全)。建图模块在当前快照上标出推断的空闲格，供规划与显示使用。下一帧从实测历史重新生成快照。
激光与 RGB-D 独立采集。D435i 深度用于目标定位和判断哪些边界点实际可见。
移动时，执行器直接读取原始激光。检测区域沿原规划路径移动，不随车头转动，也不受当前相机视场限制。停稳后同一位置持续受阻 3 秒才按命中路段写入[人工墙](algorithm.md#hermes-人工墙)。

| 用途 | 使用的数据 |
| --- | --- |
| 视线和目标射线定位 | 读取原始占用边界 |
| 探索选点和目标停靠 | 从已知自由格中排除车身净空不足的位置 |
| 实时路径检查 | 按当前墙的位置检查净空，用选点时的快照累计剩余路径中的未知长度 |
| 新增障碍与停车复核 | 用原始激光检查出发图中的自由格。补全格也可触发停车，只有实测空闲的参考点才可因持续受阻建墙 |
| 人工墙延伸 | [适配器](../src/robot_nav/platforms/hermes/adapter.py) 在首次下发平移前保留只读快照，重发时复用。[人工墙模块](../src/robot_nav/platforms/hermes/virtual_walls.py) 沿快照中的实测自由格向两侧延伸，在当前地图上写墙 |
| Rerun | 画出占用、人工墙和净空带，再叠加路径与前沿 |

例如，机器人背对门口时，有人移走了椅子。上层地图暂时保留椅子的位置。
等门口重新进入视场、激光穿过原来的障碍格，地图才会更新。坐标与运动约定见[底盘接口](chassis-interface.md)。

## 启动与退出

- 启动层合并共享配置、本机设备参数和命令行选项。远程相机需要完整的安装外参，缺项时在加载模型和连接底盘前退出。仅底盘预检跳过相机检查。
- 只读预检直接读取设备状态和一帧数据，跳过模型、导航循环与清图。
- 正式运行先解析任务类别，准备 JSONL 日志，开启 Rerun 时再创建可视化。推理进程加载一份 R6 权重（含物体、场景和校准参数）。校验并预热成功后再[创建设备或仿真环境](../src/robot_nav/platforms/setup.py)。
- Hermes 会先取消已有任务、清空底盘地图并启用建图，然后连接相机。默认在取得首张激光快照后前移 1 m，再进入搜索循环。
- 退出时先处理残留动作并关闭设备采集，再释放感知资源、结束日志。随车的外部相机发布器独立运行，详见 [Hermes 使用说明](hermes.md)。
