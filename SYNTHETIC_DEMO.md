# 普通镜头离群提示演示

在 Ubuntu 项目根目录运行。使用 45 张实拍图、9 × 6 个内角点、23 mm 方格。每次运行使用一个新的输出目录。

```bash
g++ -std=c++17 -O2 -I/usr/include/opencv4 pinhole_detect.cpp pinhole_calibrator.cpp outlier_detector.cpp -lopencv_calib3d -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -o /tmp/pinhole_demo
/tmp/pinhole_demo data/pinhole demo_run_1 9 6 23 --synthetic-demo
```

1. 查看 Original fit，读出真实数据的参与张数和总体 RMS。
2. 程序选取按文件名排序的第一张有效图，在内存中将第一个角点向右偏移 40 px，重新标定并显示 Before review。向观众说明这是人为注入的定位误差。
3. 查看 Review 行显示的文件名、单图 RMS 和本轮阈值。输入 y 并回车，确认排除并重算；直接回车或输入 n 则保留样本。After review 显示最终参与张数和总体 RMS。
4. 输出目录的 result.json 记录最终参数、逐图状态及 synthetic_demo 实验条件。detections.tsv 和 corners.png 来自注入偏移前的原图检测。

再次演示时替换命令中的 demo_run_1。省略 --synthetic-demo 可执行常规标定。
