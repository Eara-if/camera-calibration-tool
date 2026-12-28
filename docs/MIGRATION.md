# 目录和接口迁移

对应原提交 `0b86ad4`。原有 `fish`、`pinhole_detect`、`pinhole_experiment`、`calibrator`、`smoke` 和 `pinhole_test` 可执行目标均保留。依赖旧接口的外部程序需要按下表更新引用。

| 原位置 | 新位置 |
| --- | --- |
| `member_b`、`member_c` 库 | `calibration_core`，共享类型和算法位于 `calibration` 命名空间 |
| `member_c.hpp/.cpp` | `src/calibration/` 内的 types、fisheye_calibrator、coverage_analyzer、result_exporter |
| `main.cpp`、`pinhole_detect.cpp` | `src/cli/` 下的 fisheye_main、pinhole_main |
| `gui.cpp`、`smoke.cpp` | `src/gui/` 和 `tests/gui_smoke.cpp`，共用 `calibration_window` |
| `results/`、`results56/` | `examples/fisheye/initial_40/`、`examples/fisheye/extended_56/` |
| `results_pinhole/`、`results_pinhole_calibration/`、`results_pinhole_review/` | `examples/pinhole/baseline/` |
| `results_demo_confirmed/`、`results_demo_retained/` | `examples/pinhole/demo/confirmed/`、`examples/pinhole/demo/retained/` |
| `results_pinhole_experiment/` | `examples/pinhole/sampling/` |
| 根目录 Python 脚本与说明文档 | `scripts/` 和 `docs/` |

基准文件按原始内容归档，两个演示共享基准中的角点图和检测表。早期普通镜头 JSON 的已有字段均包含在复核版中，保留复核版。若需要对照历史格式，可从原提交读取。新运行输出到 `runs/`，命令行拒绝复用已存在的输出目录。原有本地相机照片不必移动，可直接传入其所在路径。

普通镜头新导出统一使用 `opencv_pinhole`、`image_size`、`rms_px` 和 `images`。读取旧桌面 YAML 的程序需调整 `pinhole`、`size`、`rms` 和 `errors` 的解析逻辑。新导出按原始下标保存每张图，未参与的图省略外参和误差。

[构建与验收命令](../README.md) · [接口说明](INTERFACES.md)
