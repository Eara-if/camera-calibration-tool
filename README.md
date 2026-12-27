# Camera Calibration Tool · 普通镜头与鱼眼标定

本项目使用 C++ 和 OpenCV 实现普通镜头与鱼眼标定。两种模型均已有可独立运行的命令行程序，Qt 界面待联调。[A/B/C 接口约定](INTERFACES.md)

## 成员 B · 普通镜头标定与离群提示

普通镜头流程支持棋盘格角点检测、标定、逐图重投影误差计算、去畸变预览和离群提示。基准数据共 45 张照片，使用 9 × 6 个内角点，方格边长 23 mm。43 张参与标定，总体重投影 RMS 为 1.019 px，0 张触发离群提示。[标定结果](results_pinhole_review/result.json) · [去畸变预览](results_pinhole_review/rectified.png)

在 Ubuntu 安装 CMake、C++17 编译器和 OpenCV 开发库后，从项目根目录执行以下命令。先把组内共享的 45 张 JPG 放到 `data/pinhole/`；最后一条命令的第二个参数须为新的输出目录。

```bash
cmake -S . -B build
cmake --build build --target pinhole_detect
./build/pinhole_detect data/pinhole pinhole_run_1 9 6 23
```

要复核可疑照片，可在命令末尾追加 `--review`。答辩时可用 `--synthetic-demo` 在角点副本中注入偏移，演示确认排除后的重标定。[合成异常演示](SYNTHETIC_DEMO.md) · [图片数量与采样姿态对比实验](results_pinhole_experiment/REPORT.md)

### 复现实验与运行回归测试

在项目根目录运行以下命令。回归测试使用合成角点，可以独立运行。最后一行使用上述 45 张照片重跑五组实验，输出目录须为新目录。

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --target pinhole_experiment pinhole_test
(cd build && ctest --output-on-failure -R '^pinhole_calibration$')
./build/pinhole_experiment data/pinhole experiment_run_1
```

## 成员 C · 鱼眼标定与覆盖分析

鱼眼模块支持标定、去畸变、覆盖分析和 JSON 导出。

![原图与校正预览](results56/comparison.png)

56 张输入中有 51 张检出完整棋盘，训练 RMS 为 1.154 px。当前预览使用 141° 水平视场，保留了首张标定板的完整外框。

[标定参数](results56/result.json) · [覆盖热力图](results56/coverage.png) · [角点分布](results56/distribution.png) · [逐图检测记录](results56/report.txt)

原始照片未纳入版本控制。复现整批标定需自行放入本地照片，验证已提交的结果只需运行下方三个 Python 命令。

### 鱼眼模块编译与复现

使用 C++17、CMake 3.16+ 和 OpenCV 4.6 开发库。Ubuntu 安装完整 libopencv-dev 后在项目根目录运行

```bash
cmake -S . -B build
cmake --build build -j
./build/fish 鱼眼相机 results56 9 6 1 1.0
python3 verify.py results56/result.json
python3 compare.py
python3 verify_preview.py results56
```

最后三步为可选的独立复算，依赖 NumPy 和 opencv-python。参数依次为输入目录、独立输出目录、内角点列数与行数、方格边长、Balance。重复使用输出目录会覆盖同名结果。边长 1 表示以格为单位。实测边长以毫米传入时，tvec 单位为毫米。Windows 原生构建时建议使用英文相对目录名，命令行参数的中文编码未验证。

### 鱼眼模块 Qt 接入

通过 add_subdirectory 引入本目录，链接 member_c，包含 member_c.hpp。所有接口位于 fish 命名空间。main.cpp 仅用于独立演示。A、B 可将原图像素坐标按棋盘行序写入 ImageRecord.corners，设置 size、detected、enabled 和 path。

1. FisheyeCalibrator::fit(records, {9,6}, square) 返回 K、D、外参和逐图 RMS，同时回填 error。indices 对应 records 的下标。未使用的记录 error 为 -1。仅处理启用且检测成功的图，不依据 outlier 自动剔除。捕获 std::exception 展示错误。
2. CoverageAnalyzer::analyze(records, result.size) 返回 BGR 热力图、网格计数、覆盖比例与提示。16×9 全幅网格内至少有一个角点即计为覆盖。四角各取 4×3、中心取 4×3、边缘各取一行或一列。区域内覆盖不足一半时提示。黑边计入分母，覆盖率不能直接解释为有效视场的覆盖率。
3. FisheyeCalibrator::rectify(image, result, balance) 输出同尺寸透视图。Balance 在 0 到 1 之间线性映射至 95° 到 141° 水平视场。命令行默认使用 1.0，让本批首张预览保留标定板四角。这个范围针对圆形鱼眼自定义，其他姿态的照片仍需检查边框。黑边使本批数据的 OpenCV 自动视场估算出现严重拉伸。
4. ResultExporter::save(path, result, coverage, records) 使用与标定时顺序一致的记录导出 JSON。矩阵按 OpenCV 行优先 data 存储。变更启用状态后重新标定并计算覆盖。

### 首批测试（保留在 results，旧版检测器）

WSL2 内实际系统为 Ubuntu 24.04.4，使用 g++ 直接链接临时目录展开的 OpenCV 4.6.0 库完成编译运行。Windows 使用 Python OpenCV 4.12 复算投影与网格。CMake 路径、Windows 原生 C++、Qt 和普通镜头联调未验证。

40 张 1920×1080 JPG 中 22 张直接检出，8 张经粗校正恢复并回到原图进行亚像素定位，其余 10 张保留在 JSON 中。首次成功检出的图用于预览。固定偏斜，重算外参，开启条件数检查，最多迭代 100 次，精度 1e-8。初始焦距从图宽的 25% 开始，失败时重试其他初值。

四个自由畸变系数的训练 RMS 为 0.8697 px。由于角点集中在中心，最终固定 k3、k4 为零，减少外围外推的自由度，训练 RMS 为 0.8721 px。该指标只反映参与拟合的棋盘点。缺少边缘独立验证图，不能据此声称全视场达到亚像素精度。补拍时将棋盘移向有效成像圆的上下左右及斜向边缘，保留完整白边，避免反光和模糊。另留几张直线场景作独立检查。


### 56 张复测（results56）

本次在 main.cpp 增加多尺度传统棋盘检测作为后备，并在原分辨率细化角点。Ubuntu C++ 检出 51 张，Windows verify.py 复核 2754 点通过。compare.py 按首批文件名分组，用相同新版算法重算。首批 40 张全部检出，训练 RMS 0.949 px，合并新增的 11 张后 RMS 1.154 px。两者均覆盖 45/144 格。距画面中心超过 400 px 的角点由 43 增至 102。400 px 是本次对比参考值。新增照片主要加密左右及下方，顶部仍稀疏。未主动剔除高误差样本。详细结果见 results56/report.txt。复算 JSON 无需原图。

### 预览边界检查

verify_preview.py 读取首张成功照片的外参，将棋盘网格四个外角投影到新视场，计算距离图像边缘的最小余量，并在实际预览中重检内角点。白色底板超出网格的部分需要另行目视检查。旧版预览使用 119°，新版默认 141°。视场越宽，棋盘在图中占比越小，画面最外侧也会出现透视拉伸。该参数只影响显示，不改变标定值。
## Desktop application

Use Qt 6 Widgets, OpenCV 4.5+ and CMake with matching compiler architectures.
In an x64 Visual Studio developer shell, set Qt6_DIR and OpenCV_DIR to the
directories containing their respective package config files.

~~~powershell
cmake -S . -B build-gui -DQt6_DIR="$env:Qt6_DIR" -DOpenCV_DIR="$env:OpenCV_DIR"
cmake --build build-gui --config Release --target calibrator
windeployqt build-gui/Release/calibrator.exe
~~~

Place the matching OpenCV runtime DLLs beside the executable. For CLI-only
builds configure with -DBUILD_GUI=OFF.

Set inner corner counts before import. If you change them after import, click
Re-detect to update the corners while keeping the same images.
Select at least three detected images of one resolution. With five or more views,
the desktop app marks images for review when their RMS exceeds the median
plus the larger of 0.001 px and 4.4478 times the median absolute deviation.
Uncheck suspect views and calibrate again. Fisheye exports JSON and pinhole
exports YAML. Detection runs synchronously with cancellation between images.
