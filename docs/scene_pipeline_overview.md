# 场景识别流程总览

本文档说明本项目如何从 FM811-IX-E2 的 RGB-D 采集数据得到场景几何信息，包括：

- 相机坐标系、像素、深度、相机内参等基础概念；
- 如何把 RGB 图像和深度数据转换为相机坐标系下的三维点云；
- 如何拟合参考平面，并计算物体（或图像区域）到该平面的高度；
- 当前项目中两条实际处理管线及其输出。

> 重要边界：本项目当前**没有预训练语义检测模型**。"场景识别"指几何层面的场景分析（配准、反投影、平面拟合、前景提取、区域统计）。物体类别要么标为 `unknown_object`，要么由外部 Agent / 检测模型提供检测框，见 `workspace_scene.py` 和 `captures/20261222-105724-873/agent_detections.json`。

---

## 1. 流程总览（一张图）

```
FM811-IX-E2 采集 (camera/capture.cpp)
  ├── rgb.bin / rgb.png
  ├── depth16.raw                16 位深度，乘 depth_scale_mm 得毫米
  └── capture.json               内参、畸变、外参、时间戳

        │
        ├── 路径 A：RGB → 深度网格
        │     camera/capture.cpp: TYMapRGBImageToDepthCoordinate
        │     输入：rgb.ppm + depth16.raw + 深度内参
        │     输出：rgb_on_depth.ppm（与深度图同网格）
        │     → analyze_scene.py
        │         RANSAC 桌面平面 → 高出桌面的连通域 = 物体候选
        │         输出：scene.json、scene_overlay.png
        │
        └── 路径 B：深度 → 去畸变 RGB 网格
              depth_to_rgb.py: TYUndistortImage + TYMapDepthImageToColorCoordinate
              输入：rgb.ppm + depth16.raw + RGB 内参
              输出：rgb_undistorted.png、depth_on_rgb16.png
              → workspace_scene.py
                  4×4 深度覆盖率 + 外部检测框区域统计
                  输出：workspace_scene.json、workspace_scene_overlay.png
              → 自定义测量（人工或脚本）
                  选定参考面（如纸箱顶面）→ 拟合平面 n·p + d = 0
                  → 目标区域点云到平面的垂直距离 h = n·p + d
```

一句话总结：**像素位置 + 深度值 + 内参 ⇒ 三维点；三维点拟合平面；点到平面的垂直距离 ⇒ 高度。**

---

## 2. 基础概念

### 2.1 相机坐标系（Camera / Optical Frame）

相机坐标系原点在**光心**（镜头中心），三轴定义如下（相机光轴坐标系）：

| 轴 | 方向 |
|---|---|
| X | 图像向右 |
| Y | 图像**向下** |
| Z | 沿光轴**向前**，指向场景（深度方向） |

本项目默认单位为**毫米**。`scene.json` 中坐标系标记为
`camera_optical_frame_from_Camport4_depth_intrinsics`；`workspace_scene.json` 中标记为
`RGB camera optical frame, mm`。

> 这是**相机系**，不是机械臂基座系。要用于抓取还需手眼标定得到的外参把点变换到机器人坐标系。当前两项输出里的 `robot_transform` / `robot_frame_transform` 均为 `null`。

### 2.2 相机内参 K 与针孔模型

相机内参把「像素」和「物理尺寸」联系起来：

```
K = [ fx   0   cx ]        fx, fy : 焦距（单位：像素）
    [  0  fy   cy ]        cx, cy : 主点（光轴与图像平面交点，单位：像素）
    [  0   0    1 ]
```

投影关系（三维点 → 像素）：

```
u = fx * X / Z + cx
v = fy * Y / Z + cy
```

当前采集样本（`captures/20261222-134221-567/capture.json`）中的真实内参：

| 流 | 分辨率 | fx | fy | cx | cy |
|---|---|---|---|---|---|
| RGB | 1280 × 960 | 1086.776 | 1086.940 | 625.706 | 503.363 |
| Depth | 640 × 480 | 537.969 | 537.969 | 316.388 | 237.964 |

RGB 分辨率是 Depth 的 2 倍，焦距也约为 2 倍。**用哪张图的像素坐标，就必须使用哪张图的内参**，不能混用。

### 2.3 像素深度 Z

深度图每个像素存一个数值，表示该像素对应的三维点**沿光轴 Z 方向到相机的距离**（z-depth，不是到光心的欧氏距离）：

```
Z(mm) = depth_raw × depth_scale_mm
```

- 本项目 `depth_scale_mm = 1`，原始 `uint16` 数值即为毫米。
- `0` 表示无有效测量（遮挡、反光、超量程），必须剔除。`analyze_scene.py` 用 `raw != 0 & finite & z > 0`；`workspace_scene.py` 用 `raw > 0 & raw < 65535`。
- 像素 `(u, v)` 处的深度值直接就是反投影公式里的 `Z`。

### 2.4 去畸变（Undistortion）

真实镜头存在径向畸变和切向畸变，原始像素 `(u_d, v_d)` 与理想针孔像素 `(u, v)` 之间是非线性映射，由 `capture.json` 中的 `distortion` 系数描述。当前 RGB 带 12 个畸变系数（例如 `k1 ≈ -0.380`），深度流的畸变系数全为 0。

`depth_to_rgb.py` 调用 SDK 的 `TYUndistortImage` 生成 `rgb_undistorted.png`；去畸变后像素满足线性针孔模型，可直接使用原 `K`。需保证：

- 去畸变后图像尺寸仍为 1280×960；
- 去畸变没有改变尺度/裁剪，像素坐标仍以原 `K` 为基准；
- 之后读取的深度必须是同一网格上的 `depth_on_rgb16.png`。

### 2.5 外参与深度/RGB 配准

RGB 相机与深度相机是两个物理镜头，存在相对位姿（旋转 R + 平移 t，4×4 外参矩阵），SDK 返回在 `capture.json` 的 `sdk_extrinsic` 中。配准有两个方向：

- **RGB → 深度网格**：`TYMapRGBImageToDepthCoordinate`，得到 `rgb_on_depth.ppm`（640×480，与深度图同网格），供 `analyze_scene.py` 使用；
- **深度 → RGB 网格**：`TYMapDepthImageToColorCoordinate`，得到 `depth_on_rgb16.png`（1280×960，与去畸变 RGB 同网格），供 `workspace_scene.py` 和自定义测量使用。

> 配准得到的像素可能存在遮挡、缺失或位移，且映射后的像素并非独立测量点；`depth_on_rgb_info.json` 和 `workspace_scene.json` 都带有相应 caveat。正式使用前应做现场精度验证。

### 2.6 反投影：从 (u, v, Z) 到 (X, Y, Z)

将投影公式反解：

```
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = Z
```

几何上是相似三角形：像素相对主点的偏移 `u - cx` 与焦距 `fx` 之比，等于横向距离 `X` 与深度 `Z` 之比。

**数值示例**（RGB 内参，`Z = 500 mm`，像素 `(u, v) = (800, 600)`）：

```
X = (800 - 625.706) * 500 / 1086.776 ≈ 80.2 mm
Y = (600 - 503.363) * 500 / 1086.940 ≈ 44.5 mm
Z = 500 mm
```

逐像素计算即可得到与图像同尺寸的**有序点云**（每像素一个 3D 点）。注意：

- 像素坐标约定（整数 `u` 还是像素中心 `u + 0.5`）全程保持一致；0.5 像素在 500 mm 处约 0.23 mm；
- 若使用 `depth_on_rgb16.png`，其网格是**去畸变 RGB 网格**，必须使用 **RGB 内参**；若使用 `rgb_on_depth.ppm` 或原始 `depth16.raw`，必须使用**深度内参**。

---

## 3. 平面拟合：求参考平面

平面方程：

```
n · p + d = 0        n 为单位法向量，d 为偏移量
```

### 3.1 最小二乘 / SVD

给定参考平面上的三维点集：

1. 求质心 `c = mean(p_i)`；
2. 对去质心点集做 SVD，最小奇异值对应的右奇异向量即法向量 `n`；
3. `d = -n · c`。

### 3.2 RANSAC（`analyze_scene.py` 的桌面拟合）

`fit_table_plane`（`analyze_scene.py`）使用 RANSAC 以避免离群点影响：

1. 从有效深度点中随机取 3 点计算平面；
2. 要求法向约束：相机系中 Z 轴背离相机，桌面外法向应大致指向相机，故只接受 `normal[2] < -0.55` 的候选；
3. 在最多 18000 个随机子采样点上统计距离 `|n·p + d|` ≤ 阈值（默认 4 mm）的内点数；
4. 重复 `iterations` 次（默认 500），保留内点最多的平面；
5. 用全部内点重新做 SVD 精修法向与偏移。

### 3.3 法向量方向

`n, d` 同时取反仍表示同一平面，因此距离正负取决于法向选择。`analyze_scene.py` 把法向约束为指向相机（`n_z < 0`），使得桌面以上物体的 `signed_height = n·p + d > 0`。自定义测量时，只要保证所有点的符号约定一致，或最终取绝对值即可。

### 3.4 选点要求

拟合平面应只使用**确实位于参考平面**的点（例如纸箱裸露顶面），避免混入侧面、背景、目标物体或噪点。点集不干净时，RANSAC 比纯最小二乘更稳健，但仍需检查内点残差。

---

## 4. 高度计算：点到平面的垂直距离

```
h(p) = n · p + d              （n 为单位向量）
```

- `h(p)` 是点 `p` 到平面的**有符号垂直距离**，不是沿图像/世界竖直方向的投影距离。
- 若参考面与重力方向一致，`h` 即离台面的高度；若参考面本身倾斜（如倾斜的纸箱顶面），`h` 是**沿参考面法向**的高度。
- 区域高度统计常用 `p10 / median / p90`：中位数对边缘跳变、噪声和少量异常点更稳健。

典型用法：

1. 在参考区域（纸箱顶面）内取有效像素，用对应内参反投影为点云，拟合 `(n, d)`；
2. 在目标区域（如疑似 PCB）内取有效像素，反投影为点云，逐点计算 `h_i = n · p_i + d`；
3. 取 `median(h_i)` 作为该区域相对参考面的高度（可同时报告 `p10`、`p90`、有效像素数、区域覆盖率）。

> 示例（人工框选，非自动管线输出）：按上述流程对当前样本中两块疑似 PCB 区域测量，得到的距离中位数约为 **5.4 mm** 和 **2.7 mm**。这是相对所拟合纸箱顶面的垂直距离，不是绝对世界高度；结果受平面拟合质量、区域是否混入背景/边缘、深度噪声和配准误差影响。2.7 mm 已接近此类深度传感器在 ~0.5 m 处的噪声量级，建议重复测量或做精度验证后再下结论。

---

## 5. 两条实际处理管线

### 5.1 路径 A：深度网格上的几何分割（`analyze_scene.py`）

输入采集目录，执行：

1. 读取 `capture.json`、`depth16.raw`，按 `depth_scale_mm` 转毫米，用深度内参反投影为点云；
2. 构建有效掩码 `valid = (raw != 0) & finite & z > 0`；
3. 读取 `rgb_on_depth.ppm`；若旧采集缺失该文件，则调用 `sdk_register_legacy_capture`（`tyimgproc.dll`）现场配准；
4. `fit_table_plane` 拟合主桌面平面；
5. 计算 `signed_height = points @ normal + offset`；
6. 前景 = 有效点 ∧ 非平面内点 ∧ `signed_height > object_height`（默认 8 mm）；
7. 对前景做 8 邻域连通域分割，丢弃小于 `minimum_pixels`（默认 18）的孤立区域；
8. 对每个连通域统计：深度像素 bbox、相机系中心/边界、桌面高度 `p10/median/p90`、点数、中位 RGB、颜色提示（`color_name` 的启发式规则）；
9. 输出 `scene.json` 与 `scene_overlay.png`。

命令行参数：

```text
python -m perception.analyze_scene <采集目录>
    --plane-threshold-mm 4.0
    --object-height-mm 8.0
    --minimum-pixels 18
    --iterations 500
    --seed 2026
```

限制：

- 没有语义模型，候选物类别固定为 `unknown_object`；RGB 只产生颜色提示和可视化框；
- 台面需占据主要深度视场，否则最大平面可能是墙面/桌底/杂物；
- 连通域之间若粘连会合并，若被深度空洞断开会拆分。

### 5.2 路径 B：去畸变 RGB 网格上的工作区场景（`depth_to_rgb.py` + `workspace_scene.py`）

`python -m perception.depth_to_rgb <采集目录>`：

1. 读取 `capture.json`、`depth16.raw`、`rgb.ppm`；
2. 使用 `tyimgproc.dll` 的 `TYUndistortImage` 去畸变 RGB（若深度存在非零畸变也去畸变）；
3. 使用 `TYMapDepthImageToColorCoordinate` 把深度映射到去畸变 RGB 坐标；
4. 输出：
   - `rgb_undistorted.png`：去畸变 RGB；
   - `depth_on_rgb16.png`：对齐到 RGB 网格的 16 位深度；
   - `depth_on_rgb_mask.png`：有效深度掩码；
   - `depth_on_rgb_overlay.png`：青色叠加显示有效深度；
   - `depth_on_rgb_info.json`：有效像素数/覆盖率及 caveat。

`python -m perception.workspace_scene <采集目录> [--detections <JSON>]`：

1. 若 `depth_on_rgb16.png` 不存在，先调用 `depth_to_rgb.process`；
2. 读取 `rgb_undistorted.png` 与 `depth_on_rgb16.png`，校验尺寸一致；
3. `valid = (raw > 0) & (raw < 65535)`；使用 **RGB 内参** 反投影；
4. 计算 4×4 网格的每格有效深度覆盖率；
5. 若提供 `--detections`，校验 `image == "rgb_undistorted.png"`、`image_size == [w, h]`、`capture_folder == 当前目录名`，然后对每个检测框统计框内有效像素的深度分位数（`p10/p50/p90`）和区域中位坐标；
6. 明确把物体位置、桌面高度、支撑面标为未知（框内深度可能混入背景、托盘或其他物体）；
7. 输出 `workspace_scene.json`、`workspace_scene_overlay.png`。

检测框 JSON 示例（结构如下；本地样本位于 `captures/20261222-105724-873/agent_detections.json`，采集数据不入库）：

```json
{
  "capture_folder": "20261222-105724-873",
  "image": "rgb_undistorted.png",
  "image_size": [1280, 960],
  "objects": [
    {"id": "pcb-1", "label": "疑似电路板", "bbox_xyxy": [499, 548, 594, 630], "source": "..."}
  ]
}
```

### 5.3 自定义区域高度测量（RGB 内参 + 参考平面）

对应你描述的流程，步骤为：

1. 读取 `rgb_undistorted.png`、`depth_on_rgb16.png`、`capture.json`；
2. 在去畸变 RGB 像素坐标中选定参考区域（纸箱裸露顶面）与目标区域（疑似 PCB）；
3. 对像素 `(u, v)` 取 `Z = depth_on_rgb16[v, u] * depth_scale_mm`，剔除无效值，用 **RGB 内参** 反投影：
   `X = (u - cx)Z/fx`，`Y = (v - cy)Z/fy`，`Z = Z`；
4. 用参考区域的三维点拟合平面 `n·p + d = 0`（SVD 或 RANSAC）；
5. 对目标区域每个有效点计算 `h = n·p + d`，取中位数及分位数作为高度读数；
6. 结合有效像素数、区域覆盖率和可视化检查结果是否可靠。

注意：区域框不要混入边缘背景；参考面与目标区域应处于同一配准和去畸变网格；若需要稳定绝对高度，应确认平面法向方向并评估深度噪声。

---

## 6. 常见输出文件

每次采集（`captures/<时间戳>/`）可能包含：

| 文件 | 说明 |
|---|---|
| `capture.json` | 相机内参、畸变、`sdk_extrinsic`、时间戳、`depth_scale_mm`、有效点数、红外设置 |
| `rgb.bin` / `rgb.jpg`、`rgb.ppm`、`rgb.png` | 原始 RGB 数据与解码图 |
| `depth16.raw` | 16 位小端深度原始数组 |
| `depth16.png`、`depth-preview.png` | 16 位深度图与对比度拉伸预览 |
| `rgb_on_depth.ppm` | RGB 对齐到深度网格（路径 A 使用） |
| `depth_points_mm.ply`、`rgbd_points_mm.ply` | 相机系点云（无色/带配准 RGB） |
| `rgb_undistorted.png` | SDK 去畸变 RGB |
| `depth_on_rgb16.png`、`depth_on_rgb_mask.png`、`depth_on_rgb_overlay.png`、`depth_on_rgb_info.json` | 深度对齐到去畸变 RGB 网格及覆盖率信息 |
| `scene.json`、`scene_overlay.png` | 桌面平面、几何物体候选及叠加图（路径 A） |
| `workspace_scene.json`、`workspace_scene_overlay.png` | 4×4 覆盖率、外部检测框区域统计（路径 B） |
| `agent_detections.json`（可选） | 外部 Agent / 模型提供的人工或语义检测框 |
| `agent_scene.json`、`agent_regions.png`（`archive/agent_inspect.py`） | 在 SDK 配准深度网格上的人工区域统计示例 |

---

## 7. 已知限制与使用前检查

1. **无语义检测**：几何候选物一律为 `unknown_object`，不能声称识别出"手机/瓶子/PCB"等类别。
2. **仅相机坐标系**：`robot_transform` / `robot_frame_transform` 均为 `null`，未做手眼标定。
3. **配准需验证**：映射像素可能相关、缺失、遮挡或位移；`depth_on_rgb16.png` 的有效覆盖率不等于精度。
4. **平面选取**：参考面/桌面需在视场中占主导或由人工正确框选，且不能混入其他表面。
5. **噪声与读出**：毫米级高度接近深度传感器噪声量级，应报告分位数、有效像素数并做重复性验证。
6. **参数一致性**：像素网格与内参必须匹配（RGB 网格用 RGB 内参，深度网格用深度内参）；单位统一为毫米。
7. **法向符号**：比较高度前统一法向方向，或使用绝对值。
8. **未包含第三方 SDK**：本仓库不包含 Camport4 SDK，运行时需将对应版本放在工程同级 `camport4` 目录。
