# Ceres + OpenCV 小球轨迹拟合

本项目使用 OpenCV 从 60fps 视频中提取蓝色小球轨迹，并用 Ceres Solver 拟合指数阻尼运动模型的参数。

## 技术实现

### OpenCV 轨迹提取
- **视频读取**：逐帧读取视频，使用 `cv::VideoCapture`。
- **颜色分割**：转换 HSV 空间，阈值过滤蓝色区域（`cv::inRange`），生成二值掩码。
- **形态学处理**：腐蚀/膨胀去噪（`cv::erode`、`cv::dilate`）。
- **轮廓检测**：提取最大轮廓（`cv::findContours`），计算质心（`cv::moments`），记录像素坐标 `(x, y)` 和时间戳 `t`。

### Ceres 参数拟合
- **模型**：指数阻尼抛体运动（y 向下为正）。
  - x(t) = x0 + (vx0 / k) * (1 - e^{-k t})
  - y(t) = y0 + ((vy0 + g/k) / k) * (1 - e^{-k t}) - (g/k) * t
- **残差函数**：`DampedBallResidual`，使用 `AutoDiffCostFunction` 自动求导，计算预测与观测的差值。
- **参数**：拟合 `[vx0, vy0, g, k]`，施加边界约束（g ∈ [100, 1000] px/s², k ∈ [0.01, 1] 1/s）。
- **优化**：最小化残差平方和，使用 Huber 损失函数增强鲁棒性。

## 构建与运行
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/main
```
输出拟合参数和带标注的视频 [`build/annotated.avi`](build/annotated.avi )。

## 依赖
- CMake, C++, OpenCV, Ceres Solver (含 Eigen, glog, gflags)。

参考：Ceres 文档 (https://ceres-solver.googlesource.com/ceres-solver)。
