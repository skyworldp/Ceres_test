#include <ceres/ceres.h>
#include <cmath>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

struct Observation {
    double t; // seconds since first detection
    double x; // pixel x
    double y; // pixel y
};

// 残差：严格使用指数阻尼模型（无退化分支）
// 其中坐标系采用 OpenCV 习惯：x 向右为正，y 向下为正。
// x(t) = x0 + vx0/k * (1 - exp(-k*dt))
// y(t) = y0 + ((vy0 + g/k)/k) * (1 - exp(-k*dt)) - (g/k) * dt
// 参数向量：p = [vx0, vy0, g, k]
struct DampedBallResidual {
    DampedBallResidual(double t, double x_obs, double y_obs, double x0,
                       double y0)
        : t_(t), x_obs_(x_obs), y_obs_(y_obs), x0_(x0), y0_(y0) {}

    template <typename T>
    bool operator()(const T *const p, T *residuals) const {
        const T vx0 = p[0];
        const T vy0 = p[1];
        const T g = p[2];
        const T k = p[3];
        const T dt = T(t_); // Δt = t - t0
        const T x0 = T(x0_);
        const T y0 = T(y0_);

        const T e = ceres::exp(-k * dt);
        const T x_pred = x0 + (vx0 / k) * (T(1.0) - e);
        const T y_pred = y0 - ((vy0 + g / k) / k) * (T(1.0) - e) + (g / k) * dt;

        residuals[0] = x_pred - T(x_obs_);
        residuals[1] = y_pred - T(y_obs_);
        return true;
    }

    double t_, x_obs_, y_obs_;
    double x0_, y0_;
};

// 写死参数配置（可直接在此修改）
static const char *kVideoPath = "../resource/video.mp4"; // 视频路径
static constexpr double kFps = 60.0;                     // 固定帧率 60 fps
static constexpr bool kShowWindows = false;              // 是否显示窗口
// HSV 阈值，蓝色范围
static constexpr int HL = 90, HH = 150;
static constexpr int SL = 60, SH = 255;
static constexpr int VL = 30, VH = 255;
// 轮廓最小面积过滤，避免噪声
static constexpr double MIN_AREA = 50.0;
// Huber 损失阈值（像素）（较大残差将被线性惩罚，减弱离群点影响）
static constexpr double HUBER_DELTA = 8.0;

int main() {
    cv::VideoCapture cap(kVideoPath);
    if (!cap.isOpened()) {
        std::cerr << "Failed to open video: " << kVideoPath << "\n";
        return 1;
    }

    const double dt_frame = 1.0 / kFps;

    std::vector<Observation> obs;
    std::vector<cv::Point2f> trail; // 轨迹点（质心历史）
    cv::Mat frame, hsv, mask;
    int frame_idx = 0;
    cv::Scalar lower(HL, SL, VL);
    cv::Scalar upper(HH, SH, VH);
    cv::VideoWriter writer;
    bool writer_opened = false;

    if (kShowWindows) {
        cv::namedWindow("mask", cv::WINDOW_NORMAL);
        cv::namedWindow("track", cv::WINDOW_NORMAL);
    }

    while (cap.read(frame)) {
        cv::GaussianBlur(frame, frame, cv::Size(5, 5), 0);
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, lower, upper, mask);
        // 形态学去噪
        cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);
        cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL,
                         cv::CHAIN_APPROX_SIMPLE);

        if (!contours.empty()) {
            size_t best = 0;
            double best_area = 0.0;
            for (size_t i = 0; i < contours.size(); ++i) {
                double a = cv::contourArea(contours[i]);
                if (a > best_area && a >= MIN_AREA) {
                    best_area = a;
                    best = i;
                }
            }
            if (best_area >= MIN_AREA) {
                cv::Moments m = cv::moments(contours[best]);
                if (m.m00 > 1e-6) {
                    double cx = m.m10 / m.m00;
                    double cy = m.m01 / m.m00;
                    double t = frame_idx * dt_frame;
                    obs.push_back({t, cx, cy});
                    trail.emplace_back(static_cast<float>(cx),
                                       static_cast<float>(cy));

                    // 可视化：绘制轮廓、质心、轨迹
                    cv::drawContours(frame, contours, static_cast<int>(best),
                                     cv::Scalar(0, 255, 0), 2);
                    cv::circle(frame, cv::Point2d(cx, cy), 6,
                               cv::Scalar(0, 0, 255), -1);
                    if (trail.size() >= 2) {
                        for (size_t i = 1; i < trail.size(); ++i) {
                            cv::line(frame, trail[i - 1], trail[i],
                                     cv::Scalar(255, 0, 0), 2);
                        }
                    }
                }
            }
        }

        // 组合可视化视图：原图+mask 并排
        cv::Mat mask_bgr;
        cv::cvtColor(mask, mask_bgr, cv::COLOR_GRAY2BGR);
        cv::Mat viz;
        cv::hconcat(frame, mask_bgr, viz);

        // 懒初始化视频写出器
        if (!writer_opened) {
            int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
            std::string out_path = "../build/annotated.avi";
            writer_opened =
                writer.open(out_path, fourcc, kFps, viz.size(), true);
            if (!writer_opened) {
                std::cerr
                    << "Failed to open VideoWriter for build/annotated.avi\n";
            }
        }
        if (writer_opened)
            writer.write(viz);

        if (kShowWindows) {
            cv::imshow("track | mask", viz);
            if (cv::waitKey(1) == 27)
                break; // ESC 退出
        }
        ++frame_idx;
    }

    if (obs.size() < 5) {
        std::cerr << "Not enough detections (" << obs.size() << ") to fit.\n";
        return 1;
    }

    // 以首个检测为初始位置 & 时间参考
    const double t0 = obs.front().t; // 首帧检测时间 t0
    const double x0 = obs.front().x;
    const double y0 = obs.front().y;
    for (auto &o : obs)
        o.t -=
            t0; // 归一化时间：o.t ← o.t - t0，即 Δt = t - t0，使首个观测 dt=0

    // 初值估计：vx0, vy0 用差分；g、k 设为中值
    double vx0 = 0.0, vy0 = 0.0;
    int n_est = 0;
    for (size_t i = 1; i < obs.size(); ++i) {
        double dt = obs[i].t;
        if (dt <= 1e-6)
            continue;
        vx0 += (obs[i].x - x0) / dt;
        vy0 += (obs[i].y - y0) / dt;
        ++n_est;
    }
    if (n_est > 0) {
        vx0 /= n_est;
        vy0 /= n_est;
    }
    double g0 = 550.0; // px/s^2（向下为正），初值取范围中位
    double k0 = 0.5;   // 1/s，初值取范围靠近低端
    ceres::Problem problem;
    // 参数块：p = [vx0, vy0, g, k]
    double params[4] = {vx0, vy0, g0, k0};

    for (const auto &o : obs) {
        ceres::CostFunction *cost =
            new ceres::AutoDiffCostFunction<DampedBallResidual, 2, 4>(
                new DampedBallResidual(o.t, o.x, o.y, x0, y0));
        problem.AddResidualBlock(cost, new ceres::HuberLoss(HUBER_DELTA),
                                 params);
    }

    // 边界约束：g ∈ [0, 1000], k ∈ [0.01, 1]
    problem.SetParameterLowerBound(params, 2, 100.0);
    problem.SetParameterUpperBound(params, 2, 1000.0);
    problem.SetParameterLowerBound(params, 3, 0.01);
    problem.SetParameterUpperBound(params, 3, 1.0);

    ceres::Solver::Options options;
    options.minimizer_progress_to_stdout = true;
    options.linear_solver_type = ceres::DENSE_QR;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    std::cout << summary.BriefReport() << "\n";
    std::cout << "Fitted vx0 = " << params[0] << ", vy0 = " << params[1]
              << ", g = " << params[2] << ", k = " << params[3] << "\n";

    if (writer_opened) {
        writer.release();
        std::cout << "Saved annotated video to build/annotated.avi\n";
    } else {
        std::cout << "Finished (no annotated video produced).\n";
    }
    return 0;
}