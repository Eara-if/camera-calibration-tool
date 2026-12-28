# 标定模块接口

应用链接 `calibration_core`。下面的类型和函数位于 `calibration` 命名空间，[共享类型](../src/calibration/types.hpp)与相机模型解耦。

## 调用顺序

1. 导入时保存 UTF-8 路径。使用 `readImage(path, cv::IMREAD_GRAYSCALE)` 读取灰度图。`CornerDetector::detect(gray, board, lens, record)` 先尝试直接检测。普通镜头使用原尺度传统检测作为后备，鱼眼先做粗校正并映射回原图，再尝试多尺度传统检测。导入完成后设置 `enabled = detected`。
2. 按镜头调用 `PinholeCalibrator::fit` 或 `FisheyeCalibrator::fit`。两个函数均接收图像记录、内角点规格、方格边长。保留失败和未选中的记录，便于追踪原始下标。
3. `OutlierDetector::evaluate(records, result)` 生成复核提示并回填标记。`CoverageAnalyzer::analyze(records, result.size)` 生成覆盖结果。更改选中项需重算，切换模型或内角点规格还需重检。
4. `PinholeCalibrator::rectify` 使用普通透视模型。`FisheyeCalibrator::rectify` 接收额外的 Balance 参数，仅改变校正预览。
5. `ResultExporter::serialize` 接收模型、单位、标定结果、覆盖结果、原始记录、离群报告、格式和可选演示信息。桌面端用 QSaveFile 保存，命令行通过 `ResultExporter::save` 写入新目录。

## 输入与单位

两维内角点数各至少 3。方格边长为有限正数。棋盘三维坐标按行排列，每点为（列序号 × 边长，行序号 × 边长，0）。原图角点使用左上角为原点的像素坐标。参与条件为 `enabled && detected`，要求至少 3 张同分辨率的完整棋盘，角点坐标有限。

## 结果字段

| 字段 | 含义 |
| --- | --- |
| `model` | `opencv_pinhole` 或 `opencv_fisheye` |
| `image_size`、`board` | 原图宽高、内角点列数和行数 |
| `square_size`、`length_unit` | 方格边长、单位 `mm` 或 `square`，平移向量沿用该单位 |
| `K`、`D` | 3 × 3 内参矩阵和模型专属畸变系数。普通镜头默认 k1、k2、p1、p2、k3。鱼眼为 k1 至 k4，当前固定 k3、k4 为零 |
| `rms_px`、`mean_view_rms_px` | 所有参与角点的总体 RMS、各参与图 RMS 的算术平均 |
| `coverage`、`grid`、`warnings` | 16 × 9 网格中非空格的占比、计数矩阵、区域覆盖不足提示。黑边也计入分母 |
| `outlier_checked`、`outlier_threshold_px` | 有效图片至少 5 张才计算阈值。样本不足时前者为 0，后者省略 |
| `images` | 每项含原始零基下标 `index`、`path`、`method`、`detected`、`enabled`、`outlier`，参与图另存 `rms_px`、`corners`、`rvec`、`tvec` |

毫米输出额外保留 `square_size_mm` 和 `tvec_mm`。内存中 `indices[j]` 指向原始图像记录，`errors[j]`、`rotations[j]` 和 `translations[j]` 同步排列。未参与图的内存误差为 -1，导出时省略误差与外参。

## 复核规则

单图 RMS 为各角点像素距离平方均值的平方根。参与图角点数相同，总体 RMS 可由逐图 RMS 的平方均值开方求得。两种模型均复算后与求解器误差比较。

令 m 为逐图 RMS 的中位数，MAD 为逐图 RMS 与 m 的绝对差的中位数。阈值为 `m + max(0.001, 4.4478 × MAD)` px。仅标记严格超过阈值的图片。用户确认排除后才禁用并重算。
