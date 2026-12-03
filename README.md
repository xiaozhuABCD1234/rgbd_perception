# rgbd_perception

面向 Orbbec Gemini 305、Intel RealSense D435i、合成数据与离线回放的 **ROS-free C++17 RGB-D 推理感知框架**。

项目将厂商相机 SDK、OpenVINO 推理运行时、YOLO26 检测/实例分割、时序滤波、3D 鲁棒深度融合、点云体素聚类（PCA OBB）及 Lichtblick 实时可视化解耦为独立分层，公共头文件不暴露任何第三方 SDK 类型。

## 架构与数据流

```text
FrameSet (Color + Aligned Depth + Intrinsics)
  -> IVisionRecognizer (OpenVINO + YOLO26 Det/Seg | CenterBox)
  -> FilteringRecognizer (IoU 关联 + EMA 平滑 + 连续 2 帧确认/3 帧老化)
  -> RobustDepthFusionEstimator (ROI/Mask 深度采样 + MAD 剔除离群点 -> 相机系 xyz)
  -> DepthPointCloudGeometryEstimator (体素下采样 + 连通域最大簇 -> PCA OBB)
  -> CLI 终端输出 / .rgbd 录制回放 / Lichtblick Web 3D 推流 + MCAP 录制
```

目录结构与单向依赖：

```text
apps/                   命令行入口 (rgbd_viewer, rgbd_lichtblick, rgbd_replay)
config/                 相机默认配置 (rgbd.yaml) 与 COCO 类别 (coco.txt)
include/rgbd/core/      帧类型、抽象接口、鲁棒深度融合、点云聚类与 OBB、感知管线
include/rgbd/inference/ 推理引擎抽象 (IInferenceEngine, OpenVinoEngine) 与 Tensor
include/rgbd/recognition/ YOLO26 解码、时序滤波 (DetectionFilter)、中心框识别器
include/rgbd/io/        .rgbd 录制回放、MCAP 写入器、Lichtblick WebSocket 与本地 HTTP 服务
include/rgbd/cameras/   相机工厂、URI 解析、Synthetic / Gemini 305 / D435i 后端
```

```text
apps -> cameras -> io -> core
apps -> recognition -> inference -> core
cameras/orbbec -> core
cameras/realsense -> core
```

## 环境与权限配置

### 依赖项

- **必选**：CMake >= 3.20、Ninja、C++17 编译器（GCC/Clang）、`spdlog`、`yaml-cpp`
- **可选后端**：
  - `RGBD_WITH_OPENVINO=ON`（非 macOS 默认开启）：OpenVINO Runtime 2026.x（CPU/GPU 推理）
  - `RGBD_WITH_ONNXRUNTIME=OFF`（可选）：ONNX Runtime；macOS 可使用 Core ML EP 或 CPU
  - `RGBD_WITH_MCAP=ON`（默认开启）：`third_party/mcap`、`Protobuf`，用于离线 MCAP 录制
  - `RGBD_WITH_LICHTBLICK=OFF`（默认关闭）：仅开发/调试目标会获取并链接 Foxglove C++ SDK；采集预览默认不推理，`rgbd_viewer` 实际推理不依赖 SDK 或 Web 前端
  - `RGBD_WITH_ORBBEC=OFF`：`third_party/OrbbecSDK`
  - `RGBD_WITH_REALSENSE=OFF`：`librealsense2`

Ubuntu 安装基础依赖：

```bash
sudo apt-get update && sudo apt-get install -y \
  cmake ninja-build g++ clang-format clang-tidy cpplint \
  libspdlog-dev libyaml-cpp-dev protobuf-compiler libprotobuf-dev
```

### USB 相机 udev 规则（Linux）

首次连接物理相机需配置 udev 规则以支持免 `sudo` 访问，执行后重新插拔相机生效：

```bash
# Orbbec Gemini 305
git submodule update --init -- third_party/OrbbecSDK
sudo sh third_party/OrbbecSDK/scripts/env_setup/install_udev_rules.sh

# Intel RealSense D435i（使用子模块脚本）
sudo sh third_party/librealsense/scripts/setup_udev_rules.sh
```

## 快速开始

### 1. 编译与验证（无需硬件）

```bash
just hooks
just check   # 编译 dev + 单元测试 + cpplint + clang-format 检查

# 使用合成相机验证管线
./build/dev/rgbd_viewer "synthetic://?width=640&height=480&depth_m=2.0&fps=30" --frames 30
```

CMake 预设包括 `dev`、`release`、`asan`、`gemini305`、`gemini305-mcap`、`gemini305-lichtblick`、`gemini305-onnxruntime`、`gemini305-lichtblick-onnxruntime`、`d435i`，也可直接调用 `cmake --preset <name> && cmake --build --preset <name>`。

### 2. 下载官方 YOLO26 模型

自动拉取 Ultralytics `v8.4.0` 的 `yolo26n-seg.onnx`（实例分割，默认）与 `yolo26n.onnx`（目标检测）至 `models/`：

```bash
just download-models
```

### 3. Gemini 305 + Lichtblick Web 实时可视化

一条命令自动完成 SDK 编译、模型下载、前端资源准备并启动实时服务：

```bash
just gemini305-lichtblick
# 覆盖默认参数示例：
just gemini305-lichtblick device=CPU model=models/yolo26n.onnx
```

这条采集预览命令会打开 `RGBD_WITH_LICHTBLICK`，并使用 Foxglove C++ SDK 推流。它默认不加载模型、不创建识别器，也不跑推理；只有明确传入 `--model` 且没有启用 `--capture-dir` 时，才会运行推理。采集预设关闭 OpenVINO 和 ONNX Runtime，因此不会因没有推理运行时而失败。

需要人工采集腕部相机数据时，指定目录启动同一个预览程序。浏览器继续显示实时画面；终端按空格只保存当前帧，不按就不保存：

```bash
just gemini305-lichtblick -- --capture-dir datasets/wrist_rgbd
```

每次按空格生成一个样本目录：

```text
sample_000001/
  rgb.ppm          # 原始 RGB 像素
  depth_m.f32      # 对齐深度，float32 little-endian，单位米
  metadata.json    # 相机 ID、序号/时间戳、尺寸和 RGB 相机内参
```

这个采集目录不写检测结果、伪标签、机器人位姿或手眼外参，也不会自动保存。即使命令行传入模型，`--capture-dir` 也会关闭推理。按 `Ctrl+C` 结束采集。

macOS 上需要运行模型推理时，使用 ONNX Runtime 的 Core ML 后端（兼容 Apple GPU/Neural Engine；也可将设备设为 `CPU`）。Core ML EP 由 ONNX Runtime 提供，需先安装 Homebrew 包：

```bash
brew install onnxruntime
just gemini305-onnxruntime
# CPU 推理
just gemini305-onnxruntime -- --device CPU
# Lichtblick 中显示实时推理结果
just gemini305-lichtblick-onnxruntime
# 带 Web 预览但只采集，不推理；空格保存
just gemini305-lichtblick-onnxruntime -- --capture-dir datasets/wrist_rgbd
```

`gemini305-onnxruntime` 会编译终端推理预设；`gemini305-lichtblick-onnxruntime` 会编译带实时 Web 预览的推理预设。两者均使用 Core ML。纯采集预设 `gemini305-lichtblick` 关闭所有推理后端；在启用推理的 Web 预设下，`--capture-dir` 仍会跳过推理并只保存原始 RGB-D 帧。

无前端推理但需要完整 MCAP 记录时，使用独立预设和 recipe：

```bash
just gemini305-mcap -- --record-mcap session.mcap
```

传感器和推理结果可以分别写入两个 MCAP，也可以只选一组：

```bash
# 分开录制两组数据
just gemini305-mcap -- --record-sensors sensor.mcap --record-perception perception.mcap

# 只录传感器原始数据，或只录推理结果
just gemini305-mcap -- --record-sensors sensor.mcap
just gemini305-mcap -- --record-perception perception.mcap
```

传感器文件包含彩色图、深度图和相机内参；推理文件包含 2D 检测标注和 3D 目标。`--record-mcap` 仍表示把两组数据写入同一个文件。

启动后打开终端输出的浏览器地址：

```text
WebSocket: ws://localhost:8765
Browser:   http://127.0.0.1:8080/?ds=foxglove-websocket&ds.url=ws%3A%2F%2Flocalhost%3A8765&layoutUrl=http%3A%2F%2F127.0.0.1%3A8080%2Frgbd-layout.json
```

发布话题：
- `/camera/color/image_raw`：彩色图（`rgb8`）
- `/camera/depth/image_raw`：深度图（`mono16`，`mm`，预设 Turbo 伪彩）
- `/camera/color/camera_info`：相机内参
- `/perception/detections`：`foxglove.ImageAnnotations`，2D 滤波检测框与类别/置信度标注
- `/perception/objects`：`foxglove.SceneUpdate`，3D 目标 PCA 有向包围盒（`CubePrimitive`，Foxglove 前 X 左 Y 上 Z 坐标系）

仅终端运行相机：

```bash
just gemini305
just d435i
```

## 配置与相机 URI

默认加载 `config/rgbd.yaml`（可用 `--config <path>` 覆盖）：

```yaml
camera:
  backend: gemini305
  id: gemini305
  serial: ""
  depth:
    width: 848
    height: 530
    fps: 30
    format: y16
    auto_exposure: true
    exposure_us: 15600
    gain: 16
    disparity_search_range: 128 # 848x530 下 64/128/256 约对应 125/65/35mm 最近测距
    ae_max_exposure_us: 30158
    min_depth_m: 0.04           # 有效深度下限（用于深度融合、点云聚类、推流与录制过滤）
    max_depth_m: 10.0           # 有效深度上限
  color:
    width: 848
    height: 530
    fps: 30
    format: rgb8
  align_depth_to_color: true
  timeout_ms: 1000
```

也可在命令行使用 URI 临时覆盖相机配置（`rgbd_viewer <uri>` 或 `rgbd_lichtblick --camera <uri>`）：

```text
synthetic://?width=640&height=480&depth_m=2.0&fps=30
replay:///path/to/session.rgbd?loop=true
gemini305://?serial=...&width=848&height=530&fps=30
d435i://?serial=...&width=640&height=480&fps=30
```

## 命令行参考

```bash
# 无 Web 前端的终端推理与 .rgbd 录制
./build/gemini305/rgbd_viewer --model models/yolo26n-seg.onnx --labels config/coco.txt --device GPU --record build/session.rgbd

# 无 Web 前端的推理与完整 MCAP 录制（需初始化 third_party/mcap）
./build/gemini305-mcap/rgbd_viewer --model models/yolo26n-seg.onnx --labels config/coco.txt --device GPU --record-mcap session.mcap

# 离线回放 .rgbd
./build/dev/rgbd_replay build/session.rgbd --loop

# Lichtblick 预览；默认不加载模型和推理
./build/gemini305-lichtblick/rgbd_lichtblick

# Lichtblick 实时预览 + 空格人工采一帧；只保存 RGB、对齐深度与必要元数据
./build/gemini305-lichtblick/rgbd_lichtblick --model models/yolo26n-seg.onnx --labels config/coco.txt --device GPU --capture-dir datasets/wrist_rgbd
```

常用参数（适用于 `rgbd_viewer` 与 `rgbd_lichtblick`）：

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `--config <path>` | `config/rgbd.yaml` | YAML 配置文件路径 |
| `--model <path>` | 空（使用中心框识别） | YOLO26 ONNX 模型路径 |
| `--labels <path>` | 空 | 类别文件路径（`config/coco.txt`） |
| `--device <name>` | `CPU`（对应 recipe 可覆盖） | 推理设备；OpenVINO 支持 `CPU` / `GPU` / `AUTO`，macOS ONNX Runtime 支持 `COREML` / `CPU` |
| `--imgsz <int>` | `640` | 模型输入分辨率 |
| `--confidence <float>` | `0.25` | 检测置信度阈值 |
| `--iou <float>` | `0.45` | NMS IoU 阈值 |
| `--no-filter` | 默认开启滤波 | 关闭多帧 IoU 跟踪与 EMA 平滑 |
| `--cluster-stride <int>` | `2` | 点云采样像素步长 |
| `--cluster-voxel <float>` | `0.025` | 体素下采样与连通聚类尺寸（米） |
| `--min-cluster-points <int>` | `20` | 最小有效聚类点数 |
| `--frames <int>` | `60` (`viewer`) / `0` (无限) | 运行帧数上限 |
| `--record <path>` | 空 | 录制 `.rgbd` 文件（仅 `rgbd_viewer`） |
| `--record-mcap <path>` | 空 | 无前端将传感器与推理数据录入同一 MCAP（`rgbd_viewer`） |
| `--record-sensors <path>` | 空 | 单独录彩色图、深度图与相机内参；可用于两个程序 |
| `--record-perception <path>` | 空 | 单独录 2D 检测标注与 3D 目标；可用于两个程序 |
| `--output <path>` | 空 | 将传感器与推理数据录入同一 MCAP（仅 `rgbd_lichtblick`） |
| `--capture-dir <path>` | 空 | Lichtblick 预览期间启用空格人工采集 RGB-D 原始帧与 JSON 元数据（仅 `rgbd_lichtblick`） |
| `--port` / `--http-port` | `8765` / `8080` | WebSocket 与本地 Web 端口（仅 `rgbd_lichtblick`） |

## 许可证

[GPL-3.0](LICENSE)（YOLO26 模型权重遵循 Ultralytics AGPL-3.0）。
