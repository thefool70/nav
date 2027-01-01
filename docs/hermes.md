# Hermes + D435i 使用说明

日常使用在随车笔记本上开两个终端。一个运行相机发布器，另一个运行导航程序。
只想检查连接时，做完[只读预检](#只读预检)即可。

> **正式导航会取消已有底盘任务，清空底盘全部地图，默认先前移 1 m。**
> 清图发生在接入相机之前。启动前移会等待相机提供视场并取得首张激光快照。
> `--startup-forward-m 0` 只跳过启动前移，仍会清图和执行后续搜索动作。
> 现场应有人能立即急停。停止导航按 Ctrl+C 并等待收尾，关闭 Rerun 窗口不会停止底盘。

## 同步随车版本

在开发机仓库根目录，使用 Python 3.9 及以上版本、Git 和 OpenSSH。先让本地提交与 `origin/main` 一致，确保工作区干净。
此命令用于已有部署清单和 `.venv` 的随车目录 `/home/hri/nav`。开发机需能用 SSH 别名 `slamtec-base` 免交互登录。
需要换地址时可设置 `ROBOT_NAV_ONBOARD_HOST` 和 `ROBOT_NAV_ONBOARD_REPO`。

```bash
# 只读比较，版本或文件有差异时返回非零
python deployment/hermes/sync_onboard.py --check

# 停止导航后同步，成功时输出提交号、文件数和权重校验值
python deployment/hermes/sync_onboard.py
```

同步命令读取已提交的文件，只上传有变化的内容。开发机需有与源码匹配的 `data/models/hot62_r6.pth`。
上次部署后从 Git 删除的源码会一并清理。随车源码若有独立修改，先核对提示的文件再处理。
同步保留设备配置、虚拟环境和运行日志，不传输开发机的说明、评测资料或旧模型。同步不会启动导航。

## 在随车笔记本运行导航

### 启动相机发布器

终端一先确认发布器是否已在运行。相机由一个进程独占，已有发布器时直接复用。

```bash
pgrep -af '[r]gbd_pose_publisher.py'
```

没有发布器时，使用随车端的 `map1` 环境启动，保持这个终端开启。

```bash
cd /home/hri/data_publisher
/home/hri/miniconda3/envs/map1/bin/python -u rgbd_pose_publisher.py
```

看到 `[pub]` 持续输出且 `pose_ok=True` 后再预检。导航结束后，在终端一按 Ctrl+C 退出自己启动的发布器。

### 只读预检

终端二使用导航项目的 `.venv`。以下命令不清图、不下发底盘动作。

```bash
cd /home/hri/nav
source .venv/bin/activate

# 只读底盘状态、位姿、格网与激光接口，可单独执行
python -m robot_nav hermes --preflight-only --base-only

# 再接入 D435i，读取同步位姿、RGB-D 和上层地图快照
python -m robot_nav hermes --preflight-only
```

- 完整预检应显示 `相机=已启用`，并打印位姿、健康状态和地图尺寸。两次地图尺寸可以不同，上层格网会随有效激光覆盖扩展。
- 预检只显示状态。正式运动前会检查底盘健康和定位模式。`mode=mapping` 时允许 `quality=0`，纯定位模式默认要求质量至少为 1。
- 预检成功表示数据读取完成。模型推理、地图空间精度、运动和避障仍需分别验证。若相机超时，先看终端一是否持续发布有效帧。

### 正式导航

确认现场允许清图和运动，且[视觉权重与环境](#视觉推理环境)已准备好后，在终端二选择**一条**命令。
示例关闭启动前移，搜索期间仍会转向和移动。

**找物体**时，最近 5 个已推理帧里同一实例命中 2 帧即可中断探索或回退。停稳后定位并接近，重复命中不会打断停靠。

```bash
python -m robot_nav hermes --search-mode object --target "沙发" \
  --startup-forward-m 0 --max-cycles 100 --enable-motion
```

**找场景**时，最近 5 个已推理帧中同一目标场景命中 3 帧就请求停车，停稳后记录观察位置和朝向。关联物体只用于引导。
下面的“洗手间”接受家用或公共两类。只找公共洗手间可指定 `--target R06`。

```bash
python -m robot_nav hermes --search-mode scene --target "洗手间" \
  --startup-forward-m 0 --max-cycles 100 --enable-motion
```

`--target` 可填[类别表](../src/robot_nav/perception/models/targets.json)中的中英文名称或编号。物体任务可用 `--object-class` 单独指定实际检测类别。
模型只区分类别表里的 62 类物体和 14 类场景，包括猫（H61）和狗（H62）。例如餐桌、书桌和茶几都按 `H04` 桌子查找。类别无法匹配时在清图前退出。
两种任务的成功条件见[算法说明](algorithm.md)，全部选项见 `python -m robot_nav hermes --help`。

## 查看结果

正式导航默认在 `data/run_logs/` 保存 JSONL 决策、动作与计时日志。普通启动时 Rerun 默认关闭。
要查看可视化，在导航命令末尾追加以下选项之一。

| 选项 | 结果 |
| --- | --- |
| `--rerun --rerun-viewer native` | 在本机桌面实时查看并录制 |
| `--rerun --rerun-viewer web` | 网页实时查看并录制 |
| `--rerun --rerun-viewer record` | 只录制，结束后用 `rerun 文件名.rrd` 回放 |
| `--no-rerun` | 只保留 JSONL 等运行日志，不录制 RRD |

在 **World** 看地图与路径，在 **Map details** 看前沿和选点，在 **Motion details** 看动作反馈。
在 **Debug → Perception** 对比实时视频的单帧和融合结果，在 **Hot62 detections** 查看检测框，在 **Localization box** 核对定位区域。场景任务在 **Perception** 顶部查看命中画面、位置和方向。
底图中灰色为未知，白色为实测自由，浅青色为补全的自由格，黑色为障碍，浅棕为车身净空带，洋红为人工墙。
正式搜索退出码 0 表示找到目标，3 表示保底停止且未完成，1 表示失败或达到决策周期上限。

## 从开发机操作随车笔记本

在开发机项目目录运行。先按上面的步骤启动随车相机发布器。以下方式使用笔记本已有的代码和环境，不会上传本地修改。

```bash
bash deployment/hermes/tunnel.sh --run --preflight-only
```

正式导航时，使用 `bash deployment/hermes/tunnel.sh 模式 导航参数`。
将上面某一条正式命令中 `python -m robot_nav hermes` 之后的参数接到模式后，仍需显式传入 `--enable-motion`。

| 模式 | 在哪里查看 |
| --- | --- |
| `--run` | 开发机[浏览器](http://127.0.0.1:9090/?url=ws://127.0.0.1:9877)，保持 SSH 终端开启 |
| `--desktop` | 随车屏幕，需先以 `hri` 登录桌面 |
| `--record` | 随车录制，结束后下载到开发机 `data/run_logs/onboard/run-*/`，用本机 Rerun 回放 |

SSH 断线时先确认底盘状态和远端进程，不能凭终端断开判断动作已经停止。

## 准备环境和模型

新环境从 [README](../README.md#安装入口) 开始。沿用已有部署时仍需确认推理环境和本次任务需要的权重。按运行位置选择设备配置。

| 导航运行位置 | `camera_source` | 相机输入 | `base_url` |
| --- | --- | --- | --- |
| 随车笔记本 | `remote` | `ipc:///tmp/rgbd_pose.ipc` | `http://192.168.11.1:1448` |
| 开发机，SSH 转发 | `remote` | `ipc:///tmp/robot-nav-camera.sock` | `http://127.0.0.1:11448` |
| 开发机，USB 直连 | `local` | 本机 D435i | 本机可访问的底盘地址 |

`remote` 表示订阅发布器，同一台笔记本上的 IPC 也选它。仓库默认 `local`。
首次部署到随车端可从[随车示例](../configs/hermes.onboard.example.json)创建 `configs/hermes.local.json`，再按下文写入这台机器的六项安装外参。
已有本机文件时保留标定，只合并设备差异。用旧配置升级时，移除本机的 `hermes.action_arrival_position_m`、`logging.no_rerun` 和 `logging.rerun_viewer`。
这些值由共享配置和启动命令控制。本机文件中出现共享策略参数时，启动会提示具体字段。

### 视觉推理环境

视觉模型运行在启动导航的机器上。`--object-python` 指定推理解释器，随车配置使用 `/home/hri/nav/.venv/bin/python`。
新建推理环境时可使用原工程的 Python 3.11 和下列依赖组合。已有环境先核对版本和设备支持，避免直接覆盖。

```bash
python -m pip install torch==2.5.1 torchvision==0.20.1 'numpy>=1.24,<2' Pillow
```

两种任务共用 `data/models/hot62_r6.pth`。这份文件包含物体检测、场景识别和校准参数，Git 不跟踪。开发机从模型服务器项目的 `current/models/` 取得权重，随车端按[同步随车版本](#同步随车版本)一起更新源码和权重。

若权重放在其他位置，用 `--vision-model-dir` 指定所在目录。正式启动先检查 SHA-256 和类别顺序，再预热模型。失败时会在创建设备前退出。只读预检跳过模型加载。
`--object-device` 默认 `cuda`。视频取最新帧，`--detection-frequency-hz` 默认上限 10 Hz。
两种搜索模式都先按单帧分数筛选，再做多帧确认。配置中的 `detection_confidence` 默认为 `null`，采用权重中的逐类阈值。显式传入 `--detection-confidence` 会把所有任务物体改为同一阈值。场景最低置信度由 `--scene-confidence` 指定，默认 0.60，视野不足时模型仍会拒识。

### 相机安装外参

固定安装的六项外参由运行导航的机器保存在 `configs/hermes.local.json` 的 `camera` 分组中。
共享配置中这六项均为 `null`。同一台机器人从多台机器运行时，各端使用同一套实测值。安装位置变化后须重新测量或标定。

- `remote` 必须配齐六项。发布器已有正确标定时，先连通相机，在导航端项目根目录执行 `python deployment/hermes/fetch_camera_extrinsics.py`。它读取一包同步数据，更新 `configs/hermes.local.json` 的六项外参。它不会自行标定相机。
- `local` 优先用配置中已填写的值。六项齐全时不会再读外参文件。若要使用 `--camera-calibration` 指定的文件，把本机配置中希望从文件读取的对应项设为 `null`。

## 在开发机运行并转发设备

随车端只需启动相机发布器。开发机安装 `remote-camera` 依赖，再单独打开终端保持设备隧道。

```bash
bash deployment/hermes/tunnel.sh
```

在开发机运行以下预检。正式导航时保留连接参数，把 `--preflight-only` 替换成上文的任务参数。
两种任务均使用开发机的 [视觉推理环境](#视觉推理环境)。

```bash
python -m robot_nav hermes --camera-source remote \
  --camera-endpoint ipc:///tmp/robot-nav-camera.sock \
  --base-url http://127.0.0.1:11448 --preflight-only
```

## 开发机 USB 直连

在 WSL 中安装 `hermes` 依赖，确保相机已连接开发机，底盘地址可访问。首次准备和预检命令如下。

```bash
micromamba activate robot-nav
python -m pip install -e '.[hermes,visualization]'
deployment/realsense/build_rsusb.sh
deployment/realsense/setup_usb_permissions.sh
deployment/hermes/run.sh python -m robot_nav hermes --camera-source local --preflight-only
```

脚本使用 `usbipd` 将 D435i 转发给 WSL，首次绑定可能需要 Windows 管理员确认。
USB 直连运行时保留 `deployment/hermes/run.sh` 前缀。恢复 Windows 使用时，在管理员 PowerShell 执行 `usbipd unbind --busid <BUSID>`。

## 地图与动作行为

- 上层在 Hermes 世界坐标系累积[一张占用图](architecture.md#真机只维护一份占用历史)，只写入相机水平视场内、距光心不超过 5 m 的激光证据。视场外保留历史。
- 默认开启[相邻激光补全](algorithm.md#hermes-激光补全)。补出的空闲格参与本次选点与路径检查，可能漏掉缝内障碍。在命令末尾加 `--no-fill-laser-gaps` 可关闭。
- 前沿与停靠都留出 0.36 m 车身净空。前置相机可能让起步位置仍为未知。
- 取得本次移动的首条有效路径后，沿这条路线向前检查 0.8 m、左右各 0.36 m。起步掉头时也以路径为准。原始激光在出发时的自由区发现成组新障碍就请求停车。同一位置从停稳后连续受阻 3 秒，且出发时实测空闲，才据此建墙。
- 受约束动作始终按实时剩余路径检查未知长度，累计超过 2.0 m 就取消并在未知区入口建墙。可用 `--max-unknown-path-m` 调整上限。两种墙都沿首次出发快照中的实测自由格延伸。详见[人工墙与恢复规则](algorithm.md#hermes-人工墙)。
- 单纯停滞不建墙。停滞和确认障碍消失共用一次重发机会。复核超时或无法确认停止时中止导航。
- 平移已产生有效位移、距目标不超过 0.50 m 且位姿稳定时，可提前交接下一动作。是否下发平移仍按 0.03 m 判断。交接后固件可能仍显示运行中，无下一动作或退出时需取消残留任务并确认结束。

## 底盘操作面板

开发机保持设备隧道，运行 `python -m robot_nav.platforms.hermes.chassis_gui`，打开 [本机面板](http://127.0.0.1:8088)。
直接连接底盘时追加 `--base-url http://192.168.11.1:1448`。

面板启动时只查询状态。手动控制前停止其他控制程序。面板不执行导航的未知路径检查，
前后按钮由底盘自主规划路线。停止按钮或 Esc 会请求取消当前任务，包括其他程序提交的任务。
关闭页面不会自动取消，网络异常时使用现场急停。
