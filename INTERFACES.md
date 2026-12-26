# 相机标定工具 · A/B/C 数据接口约定

普通镜头标定、逐图误差计算、离群提示和去畸变预览已在命令行验证。Qt 界面接入与端到端联调待完成。三方共用 `member_c.hpp` 中的 `fish::ImageRecord`、`fish::CalibrationResult` 和 `fish::CoverageResult`。

## A 提供的输入

一次标定使用一个镜头模型、一份按导入顺序保存的图片列表，以及同一套棋盘参数。A 保存本轮模型和长度单位，并与本轮结果一起传递。

| 输入 | 约定 |
|---|---|
| 模型 | 普通镜头走 B 的 pinhole 流程，鱼眼走 C 的 fisheye 流程。Balance 仅用于鱼眼预览。 |
| board | `cv::Size(内角点列数, 内角点行数)`。例如 10 × 7 个方格对应 9 × 6 个内角点。沿用 C 的输入检查，两维各至少 3。 |
| square | 有限正数。GUI 建议用毫米并标注单位。已有数据若以 1 格为单位，平移也按格解释。 |
| records | `std::vector<fish::ImageRecord>`，每张导入图占一项，包括禁用和检测失败的图片。界面排序通过原始下标映射。 |

## 每张图片的读写责任

| ImageRecord 字段 | 写入方 | 含义 |
|---|---|---|
| path | A 导入 | UTF-8 文件路径，用于定位原图。 |
| size | 检测模块 | 原图宽、高，单位 px。 |
| corners | 检测模块 | 原图像素坐标，左上角为原点；按棋盘行序，与三维点 `(列号 × square, 行号 × square, 0)` 一一对应。 |
| detected、method | 检测模块 | 完整检出时为 true，并记录检测方法。检测失败清空角点，设 false 和 `failed`。A 单独管理“尚未检测”的界面状态。 |
| enabled | A | 默认 true。用户禁用后仍保留原图及记录。 |
| error | 标定模块 | 本轮该图的重投影 RMS，单位 px。未参与用 -1，界面显示“未参与”。 |
| outlier | B 的离群判断 | 默认 false。true 表示建议复核；只有用户确认后，A 才将对应 enabled 改为 false。 |

## 标定结果和误差口径

参与条件为 `enabled && detected`。两种模型约定至少三张有效完整棋盘，参与图必须同分辨率，每张角点数等于 board.width × board.height。无效输入或求解失败由算法抛出异常，A 捕获并显示原因。

| CalibrationResult 字段 | A 的读取方式 |
|---|---|
| size、board、square | 本轮输入尺寸和棋盘参数。 |
| K、D | K 为 3 × 3 相机内参矩阵，焦距和主点以 px 表示。D 按本轮模型解释。普通镜头默认五参数时为 k1、k2、p1、p2、k3；当前鱼眼为 k1～k4。 |
| indices | 成功参与的图片在原始 records 中的零基下标，按导入顺序排列。 |
| rotations、translations | 与 indices 等长。第 j 项表示棋盘坐标到第 indices[j] 张图的相机坐标的旋转向量和平移向量。平移单位同 square。 |
| errors | 第 j 项等于 records[indices[j]].error。设单点像素距离为 d，单图 RMS 为 sqrt(sum(d²) / 本图角点数)。 |
| average | 各参与图 RMS 的算术平均，导出键为 mean_view_rms_px。 |
| rms | 全部参与角点的总体 RMS，即 sqrt(sum(d²) / 全部参与角点数)，导出键为 rms_px。 |

索引验收例：导入四张图，第 2 张检测失败，其余三张有效。此时 indices 为 [0, 2, 3]，errors[1] 属于第 3 张图，第 2 张图的 error 为 -1。

## 调用流程和结果有效期

1. A 建立 records，传递棋盘设置；B 或 C 按模型完成检测并回填结果。
2. A 链接 `member_b`，调用 `pinhole::PinholeCalibrator::fit(records, board, square)` 并保存返回的 `CalibrationResult` 及本轮模型。选中图片后，将同尺寸原图和对应结果传入 `pinhole::PinholeCalibrator::rectify(src, result)` 获取预览。[普通镜头接口](pinhole_calibrator.hpp)
3. B 的离群判断读取本轮 errors，通过 indices 回填 outlier，每次重新判断先清除旧标记。向 A 返回本轮阈值（px）；样本不足以判定时返回无阈值。A 可同时显示文件名、单图 RMS 和阈值。
4. 用户确认排除后，A 更新 enabled，再运行标定、误差、离群判断和覆盖分析。改变模型、棋盘设置或图片列表时使旧结果失效；改变内角点规格时重新检测。重算失败时禁用本轮预览和导出，不展示旧误差为当前值。
5. C 的 CoverageAnalyzer 返回 counts（网格计数）、heatmap（BGR 图）、coverage（0～1 比例）和 warnings（提示文本）。导出使用与标定相同顺序和状态的 records。普通镜头命令行写入 `opencv_pinhole`，C 的 ResultExporter 写入 `opencv_fisheye`。Qt 接入统一导出时应按本轮模型选择标识。

## 组员确认点

普通镜头已提供 `pinhole::OutlierDetector::evaluate(records, result)`（见 `outlier_detector.hpp`）。返回值的 `indices` 是待复核图片的原始下标，`thresholdPx` 使用 `std::optional<double>`，有效视图少于 5 张时为空。阈值为 median(RMS) + max(0.001 px, 3 × 1.4826 × MAD)，仅标记严格超过阈值的图片。该调用刷新所有记录的 outlier 标记，保留启用状态。命令行默认只报告；在方格边长后追加 `--review` 可逐张确认，输入 y 后于本轮复核结束时统一重算。JSON 记录最终一轮的 enabled、outlier 和可用的 outlier_threshold_px。

- A 核对图片列表保留原始下标、会话保存模型及单位、失败或禁用图的展示、离群排除需要用户确认。
- B 按上述字段回填检测和逐图 RMS，使用与 C 相同的 average 定义，输出离群标记及阈值。
- C 核对共享结构、覆盖统计及导出字段，确认普通镜头模型标识的接入方式。
