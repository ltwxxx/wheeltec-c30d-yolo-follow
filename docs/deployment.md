# 部署、连接与排障

局域网控制入口当前为[待配置占位页](control-page.md)，以下回环地址用于控制电脑本机连接与诊断，不是手机访问地址。

## 连接现有小车

在项目根目录的 PowerShell 运行 `& .\ops\start-follow-console.ps1`。控制页为 `http://127.0.0.1:8769/`，SSH 转发目的地为小车回环地址 `127.0.0.1:18769`。

当前脚本使用 `Ubuntu-F`、已校验的主机记录和受限转发密钥。车端页面模式需要 WSL 中的 `~/.local/share/wheeltec-follow/use-robot-ui` 标记。`ops/watch-follow.sh` 没有该标记时走兼容的本地推理路径；源码入口已调整为 `src/camera_viewer.py`，权重位于 `models/`。

车端页面模式会尝试上次连接成功的地址以及 Windows 解析到的 `wheeltec.local` 地址，最后尝试原有的固定地址。每次连接都核对原有 SSH 主机密钥。

网线直连时，小车有时只返回带接口编号的 IPv6 链路本地地址。此时 `watch-robot-ui.sh` 使用 `ops/relay-robot-ssh.ps1` 在 Windows 对应网卡上连接 SSH。WSL 仍负责校验主机密钥、认证和回环端口转发。中继只转发标准输入输出，无需开放新的监听端口。更换网卡后可用 `[System.Net.Dns]::GetHostAddresses('wheeltec.local')` 查看当前接口编号。

小车开机会自行启动相机、雷达、底盘桥和推理服务，跟随处于待机。控制电脑登录 Windows 后，计划任务 `Wheeltec Follow Console` 持续等待小车上线。相机、对齐深度、雷达和底盘就绪后，任务打开本机控制页。小车重启或连接中断后会自动重连。计划任务每五分钟补一次启动，已经运行时忽略重复触发。

连接脚本保留现有安装的主机、用户和路径设置，移到其他电脑前需要相应调整。密码和私钥不入库。

## 电脑端纸团高速追踪

车端 2.2.6 提供只读相机流。打开控制台「地面物品识别 → 打开纸团高速追踪」，也可以在这台电脑直接进入[纸团追踪页](http://127.0.0.1:8770/)。在页顶切换「实时追踪」和「数据标注」。直播画面里，绿框表示 YOLO 识别的纸团，橙框表示运动候选，黄线表示轨迹。右侧分开统计两种框，显示最近 30 秒的识别帧率。

按空格或点「定格看框」查看过去 5 秒内最近的带框图像。如果没有带框图像，则显示当前帧。定格后点击保存图标可下载这张 JPEG。点「继续直播」恢复，按 F 切换全屏。定格、切到标注、切到其他浏览器标签页或关闭页面都会停止本页预览。未在采集时，最后一个预览停止约两秒后，电脑会释放相机订阅。

在 `Ubuntu-F` 的项目根目录运行 `bash ops/install-paper-tracker.sh`，安装独立的 Python 环境和用户服务。需要 RTX 3090 或兼容的 NVIDIA GPU、CUDA 12 和 cuDNN 9 动态库。使用 Python 环境里的 NVIDIA 库时，首次安装可以设置 `WHEELTEC_CUDA_LIB_DIR=/实际路径/site-packages/nvidia`。重装会沿用已保存的库路径。`systemctl --user status wheeltec-paper-tracker` 可检查服务，`journalctl --user -u wheeltec-paper-tracker -n 30` 可查看 CUDA 或连接错误。

电脑复用 8769 隧道的 `GET /camera/color.mjpg`，返回每个原生彩色帧的 `X-Sequence` 和 ROS `X-Stamp-Ns`。电脑端仅监听回环端口 8770，多个预览共享一次 GPU 推理。跟踪程序只订阅图像；底盘速度由现有车端控制器管理。

第二台电脑可以通过局域网和 3090 电脑已有的 SSH 服务观看。把下面的 `USER` 和 `GPU_PC_IP` 换成 3090 电脑的 Windows 登录名和局域网地址，在第二台电脑上执行并保持终端打开。

```console
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8770:127.0.0.1:8770 USER@GPU_PC_IP
```

两台电脑各自在浏览器打开本机的 8770 页面。第二台电脑只需 SSH 客户端与浏览器，每台都可以独立定格。

### 纸团专用模型与照片试识别

页面底部显示正在运行的模型、输入尺寸、识别阈值和 SHA-256 前八位。`GET /status` 中的 `model` 提供完整校验值、类别编号和执行后端。相机断线时模型可以继续试识别本机数据集里的原图。

在「数据标注」选择已有照片，点「试识别这张」。蓝框和置信度来自当前模型的整帧推理。用左右方向键翻页时会重新识别，点「查看标注」切回编辑器。可以用 [第 1 张已确认照片](http://127.0.0.1:8770/?trial=1#collection) 直接进入，`trial` 从 1 开始计数。`POST /dataset/<id>/predict` 接收空 JSON 对象，仅读取原图，预测不写入标签或直播轨迹。

默认服务使用原五类模型，纸团编号 2，保留局部放大查找。单类模型使用 `--paper-only`、`0 Paper`、整帧推理及 0.45 阈值。两者均保留运动候选和短时轨迹。单类权重在本地训练和部署，仓库不包含这份权重。车端五类模型保持原样。

在已经安装追踪服务的 Ubuntu-F 中确认采集已停止，把 `model` 改为实际的固定尺寸 FP32 ONNX 路径，确保模型导出时设置 `end2end=False`。切换前核实文件校验值和类别信息。

```bash
model=/path/to/paper-512x384.onnx
dest="$HOME/.local/share/wheeltec-paper-track"
unit=wheeltec-paper-tracker.service
dir="$HOME/.config/systemd/user/$unit.d"
mkdir -p "$dir"
install -m 644 "$model" "$dest/paper-only-512x384.onnx"
cat > "$dir/20-paper-only.conf" <<'UNIT'
[Service]
ExecStart=
ExecStart=%h/.local/share/wheeltec-paper-track/venv/bin/python -u %h/.local/share/wheeltec-paper-track/paper_stream.py --model %h/.local/share/wheeltec-paper-track/paper-only-512x384.onnx --paper-only
UNIT
systemctl --user daemon-reload
systemctl --user restart "$unit"
```

重装追踪服务会保留上述覆盖配置。恢复五类模型时将 `20-paper-only.conf` 改名为 `20-paper-only.conf.disabled`，再执行上面的两条 `systemctl` 命令。回滚至尚未支持 `--paper-only` 的旧程序前也需停用该覆盖配置。

### 自动采集与标注

1. 在[纸团追踪页](http://127.0.0.1:8770/)的「数据采集」中选择「训练集」或「验证集」，再点「开始采集」。同一次抛掷和相近摆位放进同一组，换视角或背景后再采另一组。所有连接共享同一轮采集、复核和下载权限。
2. 让纸团出现在不同位置、距离和光照下，也留几秒没有纸团的画面。电脑每秒最多采样 4 次，运动时最多 25 次，过滤相近画面。每轮 180 秒或 240 张即停，也可随时点「停止采集」。定格和关闭页面不会提前停止采集。服务重启后保留样本并停止采集。
3. 在[数据标注](http://127.0.0.1:8770/#collection)的「待复核」分组逐张检查。橙色预标注框来自 YOLO、运动检测或地面浅色候选。拖动补框，点选删除错框，按 Ctrl+Z 撤销。每个可见纸团各画一个框，点「确认标注」。空背景用「确认空背景」，遮挡严重或无法判断的照片点「排除样本」。在「已确认」或「已排除」里可重新编辑。切回直播会保留当前修改，刷新或关闭页面前请先确认标注。
4. 两组都有已确认图片后，点「下载 YOLO 数据集」。解压后将 `data.yaml` 交给 Ultralytics。图片和标签分别位于 `images/{train,val}` 与 `labels/{train,val}`。每个框一行，依次写类别编号和归一化的中心横坐标、中心纵坐标、宽、高。确认的空背景配空文件，待复核和排除项不导出。

本包只标纸团，类别为 `0 Paper`。原五类模型中 `Paper` 是 2。不要把单类标签直接复制到五类训练目录。原有 `ops/train_crumpled_paper.py` 校验原版五类数据集规模，单类训练直接使用 Ultralytics 的 `data.yaml` 入口。

原始 JPEG 和标注默认保存在 `Ubuntu-F` 的 `~/.local/share/wheeltec-paper-track/datasets/paper.sqlite3`，可通过 `--data-dir` 指定其他目录。采集页只向现有相机流取图，无需改动树莓派或 ROS。数据库包含未导出的原图，备份时先停电脑端追踪服务并保存整个数据目录。重装脚本保留数据目录。回滚时恢复上一版的电脑端 Python 模块和页面并重启用户服务。

## 页面打不开

依次检查电脑入口、隧道和车端服务：

```powershell
wsl.exe --list --verbose
Get-NetTCPConnection -State Listen -LocalPort 8769 -ErrorAction SilentlyContinue
Invoke-RestMethod http://127.0.0.1:8769/healthz
```

若 `Ubuntu-F` 已停止或 8769 没有监听，重新运行连接脚本。小车重启会断开 SSH，重连进程必须持续运行才能恢复页面；车端开机不等于电脑端转发程序也会启动。Windows 计划任务由电脑单独配置，脚本不会自动注册任务。

若隧道存在但健康检查仍失败，在小车 SSH 会话中只读查看：

```console
systemctl --user status wheeltec-follow-edge.service
systemctl status wheeltec-follow-boot.service
journalctl --user -u wheeltec-follow-edge.service -n 50 --no-pager
curl --noproxy '*' http://127.0.0.1:18769/healthz
```

## 构建与更新

1. 从仓库根目录运行 `python -B -m pytest -q`。
2. 核对 `config/follow_settings.json`、`config/calibration.json`，运行 `python ops/build_release.py`。
3. 发布包输出到 `releases/wheeltec-<版本>.tar.gz`；也可通过 `--output-dir` 指定其他输出目录。相同输入产生相同归档，内部 `SHA256SUMS` 覆盖发布文件。运动和识别参数见[调参方案](tuning-guide.md)。
4. 上传归档到车端，解包后运行其中的 `ops/deploy-on-robot.sh`，参数为归档绝对路径。该脚本要求已有运行目录、Docker 容器、ROS 环境和服务，不是首次安装器。
5. 部署器检查当前会话已停止，备份运行目录和服务，更新后回到待机；失败时尝试恢复备份。备份位置和历史版本见[实施记录](IMPLEMENTATION.md)。

车端 YOLO ONNX 文件仍由现有安装提供，本发布包不包含它。新版资源定位模块已加入 ROS 桥的部署清单；更新时使用完整归档，不要只复制个别 Python 文件。

2.0.2 的网页控制服务和底盘执行器使用同一套会话与指令时效校验，升级或回滚时应成套部署。当前安装版本、归档校验值和上版备份位置见 [P0 验收记录](../validation/P0-验收记录.md)。

## 关闭车载主机

部署时为本车创建独立的关机授权码，权限为 `0600`，后续部署沿用已有文件。操作员可在自己的车端 SSH 终端运行 `cat ~/.config/wheeltec-follow/shutdown.key` 查看。点击网页的「关闭车载主机」，在弹窗中输入授权码并确认。请勿将授权码写入报告或聊天。

车端先撤销跟随会话，再检查零速度指令以及跨度至少 0.3 秒的静止里程计样本。超时会返回失败。关机授权和执行结果可从 `journalctl --user -u wheeltec-follow-edge.service` 核对。关机作用于 Linux 主机，整车总电源由实物开关控制。

## 实车验收

`ops/record_validation.py` 用于记录运行数据；`ops/run_short_trial.py` 会驱动车辆，必须有人在车旁、通道空旷且可及时停止。`tools/legacy/` 只保留历史工具，不能替代当前执行器验收。

当前仍需完成实际制动距离、30 cm 无接触停车、连续跟随、遮挡和多人测试。不要把目录整理、单元测试通过或 CI 通过当作实车验收完成。
