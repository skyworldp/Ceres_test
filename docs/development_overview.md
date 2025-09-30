# Ceres + OpenCV 轨迹拟合开发笔记

本文档总结 `src/main.cpp` 中的主要流程，帮助快速理解整个项目的开发思路和各关键步骤的用途。

## 整体流程概览

1. 使用 OpenCV 读取视频帧，通过 HSV 阈值和形态学操作提取目标小球的轮廓。
2. 根据轮廓质心生成观测序列（时间、像素坐标），并同步进行可视化/录像保存。
3. 基于指数阻尼模型构建 Ceres 残差，求解初始速度、重力加速度与阻尼系数，使预测轨迹最贴合观测数据。
4. 输出拟合参数、迭代日志以及带有预测轨迹的 CSV 文件，方便后续分析。

## OpenCV 模块详解

### 视频输入与预处理
- 通过 `cv::VideoCapture` 打开 `resource/video.mp4`，若失败立即退出。
- 设定帧率常量 `kFps = 60.0`，并计算每帧时间间隔 `dt_frame = 1 / kFps`（单位：秒）。
- 每帧先做 `GaussianBlur` 平滑降噪，再转换到 HSV 色彩空间以增强颜色分割的稳定性。

### 颜色阈值与形态学去噪
- 使用写死的 HSV 阈值（`HL/HH/SL/SH/VL/VH`）做 `cv::inRange` 生成二值 `mask`。
- 依次执行 `erode` 与 `dilate`（开运算）去除孤立噪点并填补空洞。

### 轮廓提取与筛选
- `findContours` 得到所有外部轮廓，遍历计算 `cv::contourArea`。
- 选择面积最大且大于 `MIN_AREA` 的轮廓（当前为 0，意味着总是取最大轮廓）。
- `cv::moments` 求取质心 `(cx, cy)`，若 `m.m00` 过小视为无效。

### 观测与可视化
- 将质心与当前时间 `t = frame_idx * dt_frame` 组成观测 `Observation {t, x, y}` 并追加到 `obs`。
- 维护 `trail` 向量保存历史质心，使用 `line` 连接形成轨迹。
- 拼接原图和 `mask` 形成可视化窗口，并可选写入 `build/annotated.avi`（首次成功写入即创建 `VideoWriter`）。
- 如果启用窗口显示（`kShowWindows = true`），展示并侦听 ESC 退出。

## Ceres 优化模块详解

### 坐标系与模型
- 观测坐标遵循 OpenCV 约定：`x` 向右为正，`y` 向下为正。
- 模型假设小球满足指数阻尼 + 恒定重力：
  - $x(t) = x_0 + \frac{v_{x0}}{k} \left(1 - e^{-k \Delta t}\right)$
  - $y(t) = y_0 + \frac{v_{y0} - g/k}{k} \left(1 - e^{-k \Delta t}\right) + \frac{g}{k}\,\Delta t$
- 参数向量 $\mathbf{p} = [v_{x0}, v_{y0}, g, k]$，其中 $g$ 为向下的重力加速度（px/s²），$k$ 为阻尼系数（1/s）。

### 时间归一化与初值估计
- 以首帧时间作为零点，对所有观测做 $t_i \leftarrow t_i - t_0$，避免大数影响稳定性。
- 采用简单差分估计初始速度：对每个观测计算 $(x_i - x_0)/\Delta t_i$ 与 $(y_i - y_0)/\Delta t_i$，求平均得到 `vx0` 与 `vy0`。
- `g`、`k` 使用经验初值 `550.0`、`0.2`。

### 残差与自动求导
- `DampedBallResidual` 在 `operator()` 内根据参数预测位置，返回二维残差 `[x_pred - x_obs, y_pred - y_obs]`。
- 使用 `ceres::AutoDiffCostFunction<DampedBallResidual, 2, 4>` 自动生成雅可比矩阵，无需手写导数。
- 所有观测都调用 `problem.AddResidualBlock(cost, nullptr, params)` 加入同一参数块。

### 参数约束与求解器设置
- `SetParameterLowerBound/UpperBound` 约束 `g ∈ [0, 1000]`、`k ∈ [0.01, 1]`，防止出现不合理解。
- 选择 `DENSE_QR` 线性求解器，适合当前问题规模。
- 打开 `options.minimizer_progress_to_stdout` 输出迭代日志，便于调试收敛过程。

### 结果输出
- `summary.BriefReport()` 给出终止状态、迭代次数和残差；紧接着打印参数估计值。
- 生成 `build/track_fit.csv`，保存每个时间点的观测和预测 `(x, y)`，方便用 Python/Excel 做进一步分析。
- 清理 `VideoWriter` 并提示结果文件路径。

## 单位与注意事项

- 时间全部以秒为单位：帧率恒定时 `dt_frame = 1 / kFps`，未来若改为非匀速采样需保证 `obs.t` 仍然是实际秒数。
- `g`、`k` 的含义基于像素坐标，若需要换算成物理单位需引入像素-米的尺度因子。
- 当前 `MIN_AREA = 0`，适合干净的合成数据；若视频含噪声，应调大该阈值以过滤伪轮廓。

## 扩展建议

- **鲁棒性**：可以为残差添加核函数（例如 `ceres::HuberLoss`）以减弱离群点影响。
- **鲁棒核如何起作用**：当使用普通平方损失时，少数异常观测的误差会被平方放大，导致求解器为了兼顾它们而牺牲整体拟合。加入 Huber、Cauchy 等鲁棒核后，残差在小幅度时保持二次惩罚，在残差超过阈值时逐渐转为线性或对数增长，从而“钝化”离群点的权重。实现方式是在 `AddResidualBlock` 时传入 `new ceres::HuberLoss(delta)` 等核函数；`delta` 决定何时开始降低权重，可通过经验或交叉验证选择。鲁棒核让正常观测主导拟合，同时仍保留对异常点的部分信息。
- **多模型比较**：若视频生成逻辑不同，可替换或扩展 `DampedBallResidual` 中的动力学模型。
- **调试工具**：结合 `summary.FullReport()`、CSV 曲线对齐、以及可视化窗口，快速定位参数设置与数据问题。

通过以上步骤，即可完成从视频到轨迹拟合的闭环流程，为后续实验或模型迭代提供清晰的基础。