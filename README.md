# robot-nav

机器人沿地图前沿探索。移动和扫描共用一路视频。Hot62 R5 用一份权重同时识别物体和场景。最近 5 个已推理帧中，同一物体至少命中 2 帧，场景至少 3 帧一致。支持 [62 类物体和 14 类场景](src/robot_nav/perception/models/targets.json)。

- **找沙发**时，确认目标就先停车，用命中帧定位，靠近并朝向沙发后完成。
- **找厨房**时，看到厨房就停车，记录当时的观察位置和相机朝向。冰箱、灶台等物体可以引路。

[思岚 Hermes + D435i](docs/hermes.md) 和 [Habitat 仿真](docs/habitat.md) 共用搜索算法。
真机使用 Hermes 提供的位姿和激光测距，上层自行维护一张占用地图。
默认用[相邻激光补全](docs/algorithm.md#hermes-激光补全)当前地图中的窄缝，可用 `--no-fill-laser-gaps` 关闭。
移动时沿首条有效规划检查前方 0.8 m，新增障碍触发停车。停稳后持续受阻 3 秒，且该处出发时实测空闲，才按这条路线[建人工墙](docs/algorithm.md#hermes-人工墙)。

## 从这里开始

| 目的 | 入口 |
| --- | --- |
| 从开发机更新随车版本 | [核对并同步 main 和视觉权重](docs/hermes.md#同步随车版本) |
| 在随车笔记本检查连接 | [启动相机发布器和只读预检](docs/hermes.md#在随车笔记本运行导航) |
| 在开发机连接真机 | [转发设备](docs/hermes.md#在开发机运行并转发设备) 或 [USB 直连](docs/hermes.md#开发机-usb-直连) |
| 运行仿真 | [Habitat 环境与运行](docs/habitat.md) |
| 理解架构 | [算法分层](docs/architecture.md) · [代码如何协作](docs/architecture.md#代码如何协作) · [跟着机器人找厨房](docs/architecture.md#跟着机器人找厨房) |
| 深入了解导航 | [搜索与恢复](docs/algorithm.md) · [底盘接口](docs/chassis-interface.md) |

**只检查设备时用 `--preflight-only`。** 正式导航需显式传入 `--enable-motion`，
会取消已有底盘任务、清空底盘地图，默认先前移 1 m。

## 安装入口

已部署的随车笔记本直接使用项目中的 `.venv`。新建 Hermes 开发环境时，在仓库根目录执行

```bash
micromamba env create -f deployment/environment.yml
micromamba activate robot-nav
# 使用相机发布器时安装这一组，USB 直连时改为 '.[hermes,visualization]'
python -m pip install -e '.[remote-camera,visualization]'
```

正式搜索还需[准备推理环境、统一视觉权重和相机参数](docs/hermes.md#准备环境和模型)。权重文件为 `data/models/hot62_r5.pth`，Git 不跟踪。
Habitat 使用独立环境，见[仿真指南](docs/habitat.md)。

## 统一运行配置

从项目根目录运行。配置按下表顺序加载，后面的同名字段优先。

| 顺序 | 文件或参数 | 用途 |
| --- | --- | --- |
| 1 | [configs/navigation.json](configs/navigation.json) | 任务、模型、日志 |
| 2 | [hermes.json](configs/hermes.json) 或 [habitat.json](configs/habitat.json) | 当前平台的参数 |
| 3 | 同目录可选的 `hermes.local.json` 或 `habitat.local.json` | 设备连接、标定、解释器、计算设备和文件路径，Git 忽略 |
| 4 | 命令行完整选项 | 仅本次运行生效 |

`--config` 指定公共文件，平台与本机文件从同一目录读取。配置里的相对路径以配置目录为基准，
命令行里的相对路径以当前目录为基准。导航策略、动作容差、检测阈值和 Rerun 模式统一在共享配置中维护，临时调整用命令行。
默认只记录 JSONL，需要画面或录制时加 `--rerun`。随车配置见[示例](configs/hermes.onboard.example.json)，首次使用还需[设置相机外参](docs/hermes.md#相机安装外参)。

算法与运行代码在 `src/robot_nav/`，环境和启动脚本在 `deployment/`。
本机的模型、场景和记录放在 `data/`，默认日志目录为 `data/run_logs/`。
