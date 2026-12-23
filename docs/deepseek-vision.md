# DeepSeek 视觉接入

DeepSeek 后端将去畸变 RGB 图像发送至 DeepSeek API，获得模型估计的像素框，然后由本地代码进行深度区域统计。单次回放：

```powershell
.\.venv\Scripts\python.exe live_observe.py --backend deepseek --replay captures/采集目录
```

连续采集：

```powershell
.\.venv\Scripts\python.exe live_observe.py --backend deepseek --interval 30 --count 2
```

默认密钥在工作区根目录 ds_key.txt，也可使用环境变量 DEEPSEEK_API_KEY 或 --key-file 指定文件。不要提交密钥。图像会发送到 DeepSeek，调用可能收费。默认每帧调用一次，实际周期受网络和推理耗时影响。模型输出是待验证的框，可能漏检或坐标不准。外部框没有实例掩码，统计包括背景，不能用作抓取位姿。不会连接机械臂。

模拟 HTTP 测试通过。真实 API 调用和工位识别质量尚未验证。默认模型为 deepseek-flash，可用 --model 调整。

## 实图单次验证

20261223-140152-359 一帧已在用户同意下发送，deepseek-flash 返回 15 个候选，包含 3 个 PCB 标签。目视叠加图可见 PCB 框整体偏下，约 15–25 像素，部分框没有完整覆盖 PCB，且把高亮区域识别为白色物体。框内深度存在背景污染，不能当作准确的物体位姿。统计 usage 为输入 852、输出 302 tokens。仅验证一帧，不能推断召回率或生产精度。需要人工独立标注及更多不同位置、方向和光照的评估。后续连续发送需确认涉及的画面内容，避免将人物等无关信息发送。

## 场景摘要与文字化分析

`live_observe.py` 在每帧生成 agent_brief.json，包含检测框、区域深度统计、图像相对方位和未知项。摘要由本地规则生成，框内点可能属于背景；图像方位不是三维支撑关系。使用 `--agent-review` 时把该摘要发送给 DeepSeek，得到 agent_review.json，生成非执行性文字意见。该选项会额外产生网络请求和费用。连续模式下每帧分别上传图片（如选择 deepseek 后端）及结构化摘要，须确认信息允许外传。

本地回放与模拟接口测试通过，真实 DeepSeek 文字分析调用尚未验证。当前没有对象跟踪、持续 Agent 会话、夹爪参数、碰撞检测或真实抓取姿态。
