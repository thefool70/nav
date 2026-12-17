# Hermes + D435i 使用说明

日常使用在随车笔记本上开两个终端。一个运行相机发布器，另一个运行导航程序。
只想检查连接时，做完[只读预检](#只读预检)即可。

> **正式导航会取消已有底盘任务，清空底盘全部地图，默认先前移 1 m。**
> 清图发生在接入相机之前。启动前移会等待相机提供视场并取得首张激光快照。
> `--startup-forward-m 0` 只跳过启动前移，仍会清图和执行后续搜索动作。
> 现场应有人能立即急停。停止导航按 Ctrl+C 并等待收尾，关闭 Rerun 窗口不会停止底盘。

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

确认现场允许清图和运动，且模型已就绪后，在终端二选择**一条**命令。
示例关闭启动前移，搜索期间仍会转向和移动。

**找物体**只需 YOLOE，无需启动 Ollama 或提供大模型密钥。

```bash
python -m robot_nav hermes --target "沙发" --object-class sofa \
  --startup-forward-m 0 --max-cycles 100 --enable-motion
```

**找场景**还要准备[场景确认服务](#随车本地-qwen35-4b)。首次环视后可能需要等待模型加载。

```bash
python -m robot_nav hermes --search-mode scene --target "洗手间" \
  --startup-forward-m 0 --max-cycles 100 --enable-motion
```

常用物体可直接写中文。`--object-class` 指定 YOLOE 实际检测的类别，例如填 `sofa` 就按沙发检测，不会额外核对颜色等限定词。
场景名需匹配[本地预设](../src/robot_nav/perception/models/yoloe_targets.json)中的别名。暂无预设时会在清图前退出。
两种任务的成功条件见[算法说明](algorithm.md)，全部选项见 `python -m robot_nav hermes --help`。

## 查看结果

正式导航默认在 `data/run_logs/` 保存 JSONL 决策、动作与计时日志。随车配置默认关闭 Rerun。
要查看可视化，在导航命令末尾追加以下选项之一。

| 选项 | 结果 |
| --- | --- |
| `--rerun --rerun-viewer native` | 在本机桌面实时查看并录制 |
| `--rerun --rerun-viewer web` | 网页实时查看并录制 |
| `--rerun --rerun-viewer record` | 只录制，结束后用 `rerun 文件名.rrd` 回放 |
| `--no-rerun` | 只保留 JSONL 等运行日志，不录制 RRD |

在 **World** 看地图与路径，在 **Map details** 看前沿和选点，在 **Motion details** 看动作反馈。
在 **YOLOE detections** 查看目标检测，场景任务还可在 **Scene confirmation** 查看环视合图和模型回答。
底图中灰色为未知，白色为自由，黑色为障碍，浅棕为车身净空带，洋红为人工墙。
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

已有随车部署可跳过安装。新环境从 [README](../README.md#安装入口) 开始。选择对应的设备配置。

| 导航运行位置 | `camera_source` | 相机输入 | `base_url` |
| --- | --- | --- | --- |
| 随车笔记本 | `remote` | `ipc:///tmp/rgbd_pose.ipc` | `http://192.168.11.1:1448` |
| 开发机，SSH 转发 | `remote` | `ipc:///tmp/robot-nav-camera.sock` | `http://127.0.0.1:11448` |
| 开发机，USB 直连 | `local` | 本机 D435i | 本机可访问的底盘地址 |

`remote` 表示订阅发布器，同一台笔记本上的 IPC 也选它。仓库默认 `local`。
首次部署到随车端可从[随车示例](../configs/hermes.onboard.example.json)创建 `configs/hermes.local.json`。
已有本机文件时只合并差异。升级要保留 `.venv/`、`data/` 和 `configs/*.local.json`。

YOLOE 在 `--object-python` 指定的环境中运行，随车端使用 `/home/hri/nav/.venv/bin/python`。
该环境需安装 `ultralytics>=8.4.0` 和 CLIP 分词器。将 [Ultralytics v8.4.0](https://github.com/ultralytics/assets/releases/tag/v8.4.0) 的文本提示模型和编码器放在同一目录，避免选用 `-pf.pt` 权重。

```text
data/models/yoloe/yoloe-26s-seg.pt
data/models/yoloe/mobileclip2_b.ts
```

### 随车本地 Qwen3.5-4B

仅场景搜索需要大模型。随车默认通过 Ollama 使用 `qwen3.5:4b`。
在启动场景任务前，用 `systemctl --user is-active nav-vlm.service` 查看服务状态。
若显示 `inactive`，执行 `systemctl --user start nav-vlm.service` 后再次确认。
每轮环视停稳后才发出一次合图请求。请求失败会中止任务，首次加载时间计入默认 90 秒超时。

若**导航在开发机运行**且要使用随车 Qwen，另开终端转发模型端口并保持连接。

```bash
ssh -N -L 127.0.0.1:11434:127.0.0.1:11434 hri@10.113.45.27
```

### 相机安装外参

先核对相机的前、左、高偏移和三个安装角。仓库有这套安装的默认值，更换安装位置后须重新测量或标定。

- `remote` 必须配齐六项。发布器已有正确标定时，先连通相机，在导航端项目根目录执行 `python deployment/hermes/fetch_camera_extrinsics.py`。它读取一包同步数据，更新 `configs/hermes.local.json` 的六项外参。它不会自行标定相机。
- `local` 优先用配置中已填写的值。六项齐全时不会再读外参文件。若要使用 `--camera-calibration` 指定的文件，把希望从文件读取的对应配置项设为 `null`。

## 在开发机运行并转发设备

随车端只需启动相机发布器。开发机安装 `remote-camera` 依赖，再单独打开终端保持设备隧道。

```bash
bash deployment/hermes/tunnel.sh
```

在开发机运行以下预检。正式导航时保留连接参数，把 `--preflight-only` 替换成上文的任务参数。
设备隧道不含模型端口，只有场景搜索使用随车 Qwen 时需要另行[转发模型](#随车本地-qwen35-4b)。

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
- 前沿与停靠都留出 0.36 m 车身净空。受约束动作按选点时的地图检查剩余路径，未知段累计超过 1.5 m 时取消。前置相机可能让起步位置仍为未知。检查发生在动作创建后，取消前可能已有位移。
- 平移执行中默认 3 秒内净位移不足 0.25 m 就立即取消。确认终态和停稳后，用新激光帧检查前方 0.5 m、左右各 0.36 m。首帧命中点周围半径 10 cm 内持续有命中至少 2 秒才[建人工墙](algorithm.md#hermes-人工墙)。
- 未确认持续受阻时，原目标最多重发一次。重发后仍停滞就再次停车复核，仍未确认则交回上层。无法确认终止或停稳时中止运行。
- 未知路径超限时确认终止后直接按路线入口建墙，不等这 2 秒。
- 两种人工墙都沿首次出发快照中的自由格向两侧延伸，重发不更新快照。遇占用、未知、已有墙或图外就停。墙中心若在当前地图外，则跳过建墙。
- 稳定到位后可交接下一动作，此时固件可能仍显示运行中。无下一动作或退出时需取消残留任务并确认结束。

## 底盘操作面板

开发机保持设备隧道，运行 `python -m robot_nav.platforms.hermes.chassis_gui`，打开 [本机面板](http://127.0.0.1:8088)。
直接连接底盘时追加 `--base-url http://192.168.11.1:1448`。

面板启动时只查询状态。手动控制前停止其他控制程序。面板不执行导航的未知路径检查，
前后按钮由底盘自主规划路线。停止按钮或 Esc 会请求取消当前任务，包括其他程序提交的任务。
关闭页面不会自动取消，网络异常时使用现场急停。
