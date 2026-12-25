# Agentic Robotic Assembly · 工业具身智能装配系统

**项目目标是构建一套基于通用大模型自主编程、真实多模态感知、离线物理仿真验证与在线技能执行的工业具身智能装配系统。** 首个应用是用 Epson C4-A601S 将四根弹簧探针对准 PCB 焊盘，完成接触检查、烧录和结果校验。后续再扩展到连接器插接与打胶。

**工程交付优先。** 首期聚焦一款 PCB 的 4Pin 烧录，按首轮成功率、误放行、生产节拍和故障恢复情况验收。科研副线复用工程日志和失败案例。论文对照实验、跨产品泛化研究和额外模型训练均不作为交付条件。

**当前进度**　FM811-IX-E2 已能采集 RGB-D、生成点云和结构化场景。Agent 已能给出文字建议并跨帧复核。MuJoCo 与 RC+ Virtual 1 已完成点到点联调。相机到机器人基座的标定、真实工具接触和实机烧录仍待验收。当前仓库没有启用实机运动。

[完整开发计划与验收标准](docs/development-plan.md) · [C4 仿真启动与联调](robots/epson_c4_description/M3.md) · [视觉数据流程](docs/scene_pipeline_overview.md) · [Agent 视觉接口](docs/deepseek-vision.md)

## 两条工作流程

| 何时使用 | 工作流程 | 输出 |
|---|---|---|
| 离线研发，遇到新板型、工具或程序变更 | Agent 根据工艺和 CAD 编写程序，在 MuJoCo 中测试可达性、干涉和接触，按需用 RC+ 虚拟控制器核对 Epson 指令，再做受控实机验收 | 有版本、适用条件、测试记录和回退方式的技能 |
| 在线执行，重复处理已验收的板型 | 顶装相机粗定位，程序核对场景和技能适用条件，腕部视觉精定位，本地控制器执行接触、导通、烧录、校验与撤离 | 每块板的结果、耗时和异常记录 |

项目借鉴 [OpenRUA](https://github.com/terminalworld/OpenRUA) 的自主编程思路。Agent 可编写、组合和修订技能。已验收的重复任务由本地程序执行，无需每块板都等待大模型推理、MuJoCo 预演或 RC+ 虚拟验证。遇到目标变化、观测失效或技能不适用时，停止沿用旧计划，重新观测或转入异常处理。新生成的代码先进入验证流程。

MuJoCo 用于离线试错和回归测试。RC+ Virtual 1 用于核对控制器行为。实机阶段由独立的本地执行逻辑和现场安全系统约束运动。强化学习按需用于传统控制难以稳定解决的局部纠偏与恢复。

## 代码与验证工具

从仓库根目录运行视觉命令。单次采集用 `run-capture.ps1` 或 VS Code 默认任务，持续观察用 `python live_observe.py`。C4 启动脚本仍在 [机器人目录](robots/epson_c4_description/M3.md)。

| 目录 | 职责 |
|---|---|
| `camera/` | FM811 原生采集程序，仍由根目录 CMake 构建 |
| `perception/` | 图像转换、深度配准、几何分析、分割与场景输出 |
| `agent/` | 模型接口、场景摘要、跨帧关联和建议时效复核 |
| `robots/epson_c4_description/` | C4 模型、控制后端、官方 Viewer 和虚拟通信 |
| `tools/`、机器人目录下的 `tools/` | PCB 评估、模型构建和运动学复核，按需运行 |
| `tests/`、机器人目录下的 `tests/` | 各自环境运行 `python -m unittest discover -s tests -v` |
| `archive/`、机器人目录下的 `archive/` | 历史手工框分析和旧网页预览生成器，主流程不导入 |

旧的单文件命令改为模块调用。例如 `python -m perception.workspace_scene <采集目录>` 和 `python -m tools.evaluate_pcb captures/pcb_eval.json`。后续一次性实验保存在本地 `build/`，有复用价值的检查转为测试或工具。归档前检查入口依赖并更新文档。

## FM811-IX-E2 采集环境

使用 Visual Studio 2019、CMake 和 Camport4 4.2.42。SDK 位于同级 `camport4` 目录，已验证提交为 `0e9b407ca68a29d39fb28fac49ccfb618a8d707b`。本仓库不包含厂商 SDK，克隆后需自行放置该目录，或通过 `-DTYcam_DIR=<路径>` 指定。

场景识别流程、相机坐标系/内参/深度/反投影、平面拟合与高度计算的完整说明见 [docs/scene_pipeline_overview.md](docs/scene_pipeline_overview.md)。

## 在 VS Code 中运行

用 VS Code 打开本目录 `outputs/fm811-dev`，按 **Ctrl+Shift+B**。默认任务会配置 CMake、编译 Release、采集一次并生成 PNG。结果按时间保存在 `captures` 下。如果更换相机，可以在 VS Code 终端运行 `powershell.exe -NoProfile -File .\run-capture.ps1 -Serial <相机序列号>`。

- `rgb.png` 是彩色图。
- `depth16.png` 保留原始 16 位深度值，单位换算见 `capture.json`。
- `depth-preview.png` 是对比度拉伸后的灰度预览。越亮表示越近，黑色表示无有效深度。
- `rgb_on_depth.ppm` 是 Camport4 SDK 映射至深度像素坐标的彩色图。
- `rgbd_points_mm.ply` 是相机坐标系下带 RGB 的点云。
- `scene.json` 是桌面平面、几何候选物、相机系位置/边界/桌面高度及图像框。
- `scene_overlay.png` 在对齐 RGB 图上叠加候选物框和估计高度。
- `rgb_undistorted.png` 是 SDK 去畸变后的 RGB 图，物体框应使用该图的像素坐标。
- `depth_on_rgb16.png` 是对齐到去畸变 RGB 网格的 16 位深度，数值乘以 `capture.json` 中的 `depth_scale_mm` 得毫米。
- `depth_on_rgb_mask.png` 白色表示有有效深度，`depth_on_rgb_overlay.png` 青色表示有有效深度，黑色掩码或未着色处不能当作已知距离。

可以用 `python -m perception.depth_to_rgb <采集目录>` 对旧样本重新运行对齐。实现参考 SDK 的点云示例，使用 `TYUndistortImage` 和 `TYMapDepthImageToColorCoordinate`。RGB 相机网格内的像素数量并非独立测量点数量，对齐质量与遮挡影响需要用现场靶标验证。

`python -m perception.workspace_scene <采集目录>` 生成 `workspace_scene.json` 和 `workspace_scene_overlay.png`，包含 4×4 视野深度覆盖情况。用 `--detections <JSON文件>` 可加入与当前采集绑定的去畸变 RGB 检测框，格式示例见 [docs/scene_pipeline_overview.md](docs/scene_pipeline_overview.md)。框可以由 Agent 或检测模型提供，自动语义检测的启用条件见下方 P2。框内深度可能混入背景、托盘和其他物体，输出仅作为区域统计，物体坐标和桌面高度标记为未知。采集脚本默认不复用旧框。`captures/`、`first-capture/`、`verified-capture/` 为本地采集数据，不纳入本仓库。

当前分析用 RANSAC 找主桌面平面，再用高出桌面的连通深度区域找物体候选。RGB 用于给候选区域附加颜色特征并生成可视化框。纯几何流程将候选物标为 `unknown_object`，不能据此声称识别出了“手机/瓶子/PCB”等类别。固定相机画面需让台面占据主要深度视场，避免墙面、桌底和大量杂物成为最大平面。

转换使用 Python 和 Pillow，本机可以使用已安装的环境。其他环境可以安装 Pillow，并通过 `-PreviewPython` 指定解释器，或将解释器放在工程的 `.venv` 中。也可以用 `python -m perception.convert_capture <采集目录>` 转换旧样本。

## 在 PowerShell 中单独运行

从工作区根目录运行以下 PowerShell 命令。若系统 PATH 指向较旧的 CMake，使用 Visual Studio 自带的版本。

```powershell
$cameraCmake = 'C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
& $cameraCmake -S outputs/fm811-dev -B outputs/fm811-dev/build -G 'Visual Studio 16 2019' -A x64
& $cameraCmake --build outputs/fm811-dev/build --config Release
& '.\outputs\camport4\lib\win\hostapp\x64\ListDevices.exe'
& '.\outputs\fm811-dev\build\Release\fm811_capture.exe' 207000139786 'outputs/fm811-dev/capture-next'
```

每次采集指定一个新的输出目录。示例按序列号发现相机，启用 RGB 和深度，从 SDK 读取所选模式的内参，保存同一采集帧内的原始彩色数据、解码后的 `rgb.ppm`、`depth16.raw`、以毫米为单位的深度相机系点云和 `capture.json`。原始深度是 Windows x64 下的 16 位小端数组，转为毫米时乘以 `depth_scale_mm`。`capture.json` 中的 `sdk_extrinsic` 保留 SDK 返回值，使用 SDK 坐标映射前应按其接口定义处理。

`verified-capture` 为实机验证样本，`rgb.png` 和 `depth16.png` 是从此次采集转换出的图像。短时验收验证了枚举、取帧、解码和点云输出，尚未验证正式工位的深度覆盖率或精度。

## Python 视觉环境

在本目录用 Python 3.12 执行 `python -m venv .venv`，再执行 `.\.venv\Scripts\python.exe -m pip install -r requirements.txt`。VS Code 采集任务优先使用该环境。几何候选提取使用 OpenCV 八连通区域分析，contrib 包提供 ArUco 和 ChArUco。

## P2 本地实例分割

安装 requirements.txt，将 https://github.com/ultralytics/assets/releases/download/v8.3.0/yoloe-11s-seg.pt 保存为 models/yoloe-11s-seg.pt。无权重时保留几何流程。默认文字模式首次加载需下载 MobileCLIP。实物模式在 models/reference.json 中填写示例，如 {"image":"rgb_undistorted.png","objects":[{"label":"PCB","bbox_xyxy":[499,548,594,630]}]}，图片路径相对该文件，每类一个示例。也可通过 workspace_scene.py 的 --reference 指定。外部 --detections 优先。

采集后查看 instances.png 和 workspace_scene.json。掩码内有效点的中位数表示可见区域。模型分数和有效深度率分别记录。权重与实拍参考图仅保存在本地。
