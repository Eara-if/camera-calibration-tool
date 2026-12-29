# Camera Calibration Tool · 普通镜头与鱼眼标定

使用 C++17、OpenCV 4 和 Qt 6。桌面端和命令行共用角点检测入口、输入检查、误差统计、覆盖分析、离群复核与导出。普通镜头和鱼眼分别使用独立的相机模型求解、投影和去畸变。

![鱼眼原图与去畸变预览](examples/fisheye/extended_56/comparison.png)

## 基准数据

| 镜头 | 输入 / 参与 | 内角点 | 方格边长 | 训练 RMS | 结果 |
| --- | ---: | --- | --- | ---: | --- |
| 普通镜头 | 45 / 43 | 9 × 6 | 23 mm | 1.019 px | [参数](examples/pinhole/baseline/result.json) · [校正图](examples/pinhole/baseline/rectified.png) |
| 鱼眼 | 56 / 51 | 9 × 6 | 1 格 | 1.154 px | [参数](examples/fisheye/extended_56/result.json) · [覆盖](examples/fisheye/extended_56/coverage.png) · [分布](examples/fisheye/extended_56/distribution.png) |

以上是历史实拍结果，原图由组内共享。鱼眼基准中 22 张直接检出、13 张重映射后检出、16 张由传统检测检出。旧版鱼眼导出未执行离群判断，保留原始文件供核对。新版按同一组逐图误差计算，阈值约 2.239 px，1 张达到 2.377 px，提示复核但仍参与拟合。两组镜头使用不同数据，训练 RMS 不能直接说明哪种模型更好。

## 编译与测试

从项目根目录运行。Ubuntu 24.04 需要 CMake、C++17 编译器、OpenCV 4 开发库（`libopencv-dev`），桌面版另需 `qt6-base-dev` 和 Qt 平台插件。建议使用 OpenCV 4.6。无原图也能运行以下测试。

**命令行版**

```bash
cmake -S . -B build -DBUILD_GUI=OFF -DBUILD_TESTING=ON
cmake --build build -j
(cd build && ctest --output-on-failure)
```

**桌面版**

```bash
cmake -S . -B build-gui -DBUILD_GUI=ON -DBUILD_TESTING=ON
cmake --build build-gui -j
(cd build-gui && ctest --output-on-failure)
./build-gui/calibrator
```

普通镜头测试使用合成角点。鱼眼测试从历史 JSON 读取原图角点，重新拟合并校验覆盖、离群判断和两种导出格式。桌面测试用合成棋盘图检查导入、排除、重算、切换模型、重检和导出。Qt 测试使用 offscreen 平台插件。

**Windows 桌面版**

Qt、OpenCV 和编译器须使用相同架构及兼容工具链。使用 x64 Visual Studio 开发终端时，设置 `Qt6_DIR` 和 `OpenCV_DIR` 指向对应 CMake 配置目录。

Choose **Correct a new photo** in the desktop app to import an exported YAML
or JSON calibration. Open a photo taken with the same camera, lens settings,
and resolution to compare the original and corrected views side by side.

```powershell
cmake -S . -B build-gui -DBUILD_GUI=ON -DQt6_DIR="$env:Qt6_DIR" -DOpenCV_DIR="$env:OpenCV_DIR"
cmake --build build-gui --config Release --target calibrator
windeployqt build-gui/Release/calibrator.exe
```

将匹配的 OpenCV DLL 放到可执行文件旁。Windows 原生命令行建议使用英文相对路径。

## 使用方法

**桌面版**　选择 Pinhole 或 Fisheye，设置内角点列数、行数和方格边长，导入同分辨率照片。至少勾选 3 张检测成功的图片，点击 Calibrate selected。更改镜头或内角点数后，点击 Re-detect 重新检测。取消勾选可疑图片后重新标定。可预览角点、去畸变图和覆盖热力图，导出 JSON 或 YAML。

普通镜头默认 23 mm。鱼眼默认 `1 grid`，表示长度按格计。若已知实际边长，输入毫米数，平移向量随之使用毫米。鱼眼 Balance 默认为 1.0，0 到 1 对应 95° 到 141° 水平预览视场，仅影响显示。

**命令行版**　将原图分别放入 `data/pinhole/`、`data/fisheye/`，支持 JPG、JPEG、PNG，忽略扩展名大小写。每次使用新的输出目录，以免覆盖旧结果。采样实验使用原项目的普通镜头数据，要求恰好 43 张有效视图。

```bash
./build/pinhole_detect data/pinhole runs/pinhole_01 9 6 23
./build/fish data/fisheye runs/fisheye_01 9 6 1 1.0
./build/pinhole_experiment data/pinhole runs/sampling_01
```

- 普通镜头省略边长时仅检测。提供边长后可以追加 `--review` 逐张确认剔除，或用 `--synthetic-demo` 做[合成异常演示](docs/SYNTHETIC_DEMO.md)。
- 鱼眼参数依次为输入、输出、内角点列数、行数、方格边长、Balance。省略边长或传 1 表示按格计，其余正数按毫米计。鱼眼命令行仅提示复核，手动剔除可用桌面版完成。
- 两个入口的标定参数均由同一导出器写出。详见[接口与字段](docs/INTERFACES.md)。

## 复算与对比

安装 Python 的 NumPy 和 opencv-python。下面的命令只需已提交的历史数据，分布图写到 `runs/comparison/`。

```bash
python scripts/verify.py examples/fisheye/initial_40/result.json
python scripts/verify.py examples/fisheye/extended_56/result.json
python scripts/verify_preview.py examples/fisheye/extended_56
python scripts/compare.py
```

`verify.py` 也支持两个模型新版导出的 JSON。历史普通镜头 JSON 缺少角点，无法直接复算投影。`compare.py` 可用 `--initial` 和 `--extended` 指定两份鱼眼 JSON，用 `--output` 指定分布图路径。

有原图时，可以用桌面测试程序重读同一批照片，核对检测方法、角点、误差和离群标记。使用上面生成的常规标定结果，保持运行目录不变，输出文件须为新文件。

```bash
QT_QPA_PLATFORM=offscreen ./build-gui/smoke compare runs/pinhole_01/result.json runs/gui_pinhole.json
QT_QPA_PLATFORM=offscreen ./build-gui/smoke compare runs/fisheye_01/result.json runs/gui_fisheye.json
```

## 项目结构

| 目录 | 内容 |
| --- | --- |
| `src/calibration/` | 公共数据类型、检测、两套标定器、质量分析、图像读写与导出 |
| `src/cli/`、`src/gui/` | 命令行入口和 Qt 桌面程序 |
| `tests/`、`scripts/` | C++ 回归测试和 Python 独立复算 |
| `experiments/` | 普通镜头采样实验 |
| `examples/` | 已归档的参数、预览、实验数据和报告 |
| `data/`、`runs/` | 本地原图和运行输出，原图及输出不提交 |

[普通镜头采样实验](examples/pinhole/sampling/REPORT.md) · [鱼眼两批数据分析](docs/FISHEYE.md) · [代码与结果迁移表](docs/MIGRATION.md)
