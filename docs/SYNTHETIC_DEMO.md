# 普通镜头离群提示演示

在 Ubuntu 项目根目录运行。使用 45 张实拍图、9 × 6 个内角点、23 mm 方格。每次运行使用一个新的输出目录。

```bash
cmake -S . -B build -DBUILD_GUI=OFF
cmake --build build --target pinhole_detect
./build/pinhole_detect data/pinhole runs/demo_run_1 9 6 23 --synthetic-demo
```

1. 查看 Original fit，读出真实数据的参与张数和总体 RMS。
2. 程序选取按文件名排序的第一张有效图，在内存中将第一个角点向右偏移 40 px，重新标定并显示 Before review。向观众说明这是人为注入的定位误差。
3. 查看 Review 行显示的文件名、单图 RMS 和本轮阈值。输入 y 并回车，确认排除并重算；直接回车或输入 n 则保留样本。After review 显示最终参与张数和总体 RMS。
4. 输出目录的 result.json 记录最终参数、逐图状态及 synthetic_demo 实验条件。detections.tsv 和 corners.png 来自注入偏移前的原图检测。

再次演示时替换命令中的 demo_run_1。省略 --synthetic-demo 可执行常规标定。

## 归档对照

[排除后结果](../examples/pinhole/demo/confirmed/result.json)与[保留后结果](../examples/pinhole/demo/retained/result.json)使用相同的原始检测数据。[角点预览](../examples/pinhole/baseline/corners.png)与[检测表](../examples/pinhole/baseline/detections.tsv)各归档一份。新运行仍独立生成完整文件。
