# Epson C4-A601S 台装六轴运动学模型

[M3 位置驱动、实时窗口与 Agent 接口](M3.md) 在下述 URDF 基础上运行。双击本机 start-m3.cmd 启动。

模型用于离线几何预览和正运动学对照，无相机或控制器连接。它采用工位设计坐标系，原点位于 J1 轴与安装面交点，+Y 指向全零时的伸臂方向，+Z 向上。此前单独的 P1 包络以 +X 为前方，叠加工位时需绕 +Z 转 +90°。此处未应用手眼标定或实机基座偏移。

## 使用

- 历史网页预览生成器已归档。日常仿真使用 start-m3.cmd。本地完整包中可打开 `C4-preview.html`，可切换视角、调整六个关节，查看腕心和法兰中心。需要支持 WebGL 的浏览器。该页面内嵌 URDF 导出时的几何和关节定义，改模型后需重建页面。
- `epson_c4_a601s.urdf` 使用相对路径。移动文件时保留同级 `meshes/visual`、`meshes/collision`。支持相对路径的 URDF 导入器可加载完整模型。若接入 ROS 2，需在描述包中安装网格并改用可解析的 package URI。本轮未测试 ROS 2、RViz、MoveIt 或 Isaac。
- `epson_c4_a601s_lite.urdf` 无外部网格依赖，采用相同关节链和示意几何，可单文件加载。轻量版不用于判断间隙。
- 仓库保留轻量版、生成及校验代码。厂商 STEP、派生网格、完整网页和实际 RC+ 数据仅在本地保存。

## 建模依据

采用 [Epson 中国 C4-A601S 型号页](https://www.epson.com.cn/products/robots/c4-a601s/) 的台装标准行程与最大速度。零位和尺寸来自运动范围 DXF 与工位使用的 STEP。STEP 内部名称为 C4-A600S_ASM。按装配体中的 C4_BASE 和 C4_J1 至 C4_J6 分件，使用文件指纹和零位包围盒核对装配顺序。前臂在原始 STEP 排列中位于 J5、J6 后。

正方向参考 [C 系列手册 5.1.1–5.1.6](https://download.epson.biz/robots/data/ww/English/C_Robot.pdf#page=71)。下表是零位时各轴在基座系中的表达，离开零位后轴线随父连杆一起转动。J1 和 J4 的轴线上取点参考相邻壳体位置，沿各自轴线移动该参考点不改变关节转动。

| 关节 | 正轴 | 轴上一点 mm | 范围 ° | 规格最大速度 °/s |
|---|---|---|---:|---:|
| J1 | +Z | (0, 0, 197) | −170 至 170 | 450 |
| J2 | +X | (0, 100, 320) | −160 至 65 | 450 |
| J3 | +X | (0, 100, 570) | −51 至 225 | 514 |
| J4 | −Y | (0, 162.5, 570) | −200 至 200 | 555 |
| J5 | +X | (0, 350, 570) | −135 至 135 | 555 |
| J6 | −Y | (0, 415, 570) | −360 至 360 | 720 |

URDF 内部采用米和弧度。实际控制器软限位和工位允许角度另行核对。若项目把 J1 操作区限制在 ±135°，应作为工位约束单独设置。六轴均为有限转角，包括 J6。

- `wrist_center` 为 J4、J5、J6 轴线交点 P，固定在 link_4 上。法兰中心位于 P 沿末端方向 65 mm 处。
- `flange` 的局部 +Z 指向法兰外侧。`tool0` 与其重合，零位 U/V/W 为 0/−90/−90°。11 组 RC+ 对照支持这一约定。增加夹具时在法兰下另加工具坐标系。
- 未知的关节输出力矩上限使用 `effort="0"` 占位，未填入分连杆质量、质心、惯量、摩擦、电机或控制器参数。当前不适合接触动力学、力控、强化学习训练或下发运动。
- 完整版外壳由各原始三角网格的支撑平面围成，增加 0.05 mm 数值余量，构建时检查原网格顶点包含关系。单个凸包会填平凹槽，可能误报干涉。余量不代表实机安全间距。未验证相邻连杆、自碰撞、线缆、夹具及实际工位。

## RC+ 虚拟控制器对照

选 C4-A601S 台装，Tool 0，Local 0，基座世界系，无其他偏置。在独立的 RC+ 虚拟项目中加入 `tools/C4Check.prg`，调用 `C4Check`。根据 [SPEL+ JA 函数](https://download.epson.biz/robots/data/us/English/SPEL%2BRef75.pdf#page=424)，程序只计算并打印指定关节角对应的点，不发运动命令，也不覆盖点表。如不能直接导入，可按 `rcplus_template.csv` 导出同样的字段。

将输出的表头和数据行以 UTF-8 保存到 `rcplus.csv`，排除提示行。角度单位为度，位置单位为毫米，使用小数点。零位 J5 为 0 时 J4/J6 共轴，保留原始输入角。组合姿态包含非零 J5，可用于分辨腕部两轴。校验按 [RC+ 用户指南第 230 页](https://download.epson.biz/robots/data/ww/English/EPSONRC%2BUsersGuide75.pdf#page=248) 用 Rz(U) Ry(V) Rx(W) 组合，取相对旋转角比较以兼容多组等价欧拉角。

在本目录运行以下命令。默认误差阈值 0.1 mm 和 0.05° 仅用于仿真模型对照，可用 `--mm` 与 `--deg` 调整，不能据此推断实机装配精度。

```sh
python -m pip install -r requirements.txt
python -m tools.verify --lite
python -m tools.verify
python -m tools.verify --rcplus rcplus.csv
```

本轮 RC+ 虚拟控制器输出 11 组，yourdfpy 和 MuJoCo 4.2.0 均通过，最大位置差 0.0005132 mm，最大姿态差 0.00033664°。如需复测，在上述环境另装 `mujoco==4.2.0`，执行 `python -m tools.verify_mujoco rcplus.csv --report result.csv`。输出文件必须是新文件。无 CAD 网格时加 `--lite`。仅调用正运动学，未验证动力学或实机精度。

## 重建与验证

使用 Python 3.12。先从上面的 Epson 型号页取得 3D STEP 压缩包，选取 `c4-a600s_asm.stp`。脚本会校验已核实的 SHA256。若厂商更新了文件，需重新检查零位、轴向与分件。重建可选网页需要 Three.js 经典全局构建及同目录的 `LICENSE-three.txt`。

```sh
python -m tools.build_model --step /path/to/c4-a600s_asm.stp
python -m tools.verify
python archive/preview.py /path/to/three.min.js
```

不传 STEP 时只重建轻量版。校验程序用 yourdfpy 读取实际 URDF 并检查关节限位、几何加载、零位、水平伸展、J3 两端对应的 DXF 半径和 256 组随机姿态。随机对照采用解析几何公式，与 URDF 共用名义尺寸和轴向假设，外部对照结果见上节。
