# Ceres 入门示例

本项目包含一个最小可运行的 Ceres Solver 示例：最小化 `(10 - x)^2`，从初值 `x=5` 迭代收敛到 `x=10`。

## 目录结构

```
Ceres_test/
├── CMakeLists.txt
├── src/
│   └── main.cpp
└── resource/ (可选)
```

## 依赖
- CMake (>= 3.14)
- C++ 编译器（GCC/Clang）
- Ceres Solver
  - 依赖：Eigen、glog、gflags、SuiteSparse（可选但推荐）

## 在 Linux 上安装 Ceres

你可以从系统包管理器、Conda、vcpkg 或源码安装，任选其一。

### 方案 A：APT（Ubuntu/Debian）
```bash
sudo apt-get update
sudo apt-get install -y cmake build-essential
sudo apt-get install -y libceres-dev
```
> 说明：`libceres-dev` 会拉取常见依赖（Eigen、glog 等）。如果系统较老版本，可补充：`sudo apt-get install -y libeigen3-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev`。

### 方案 B：DNF（Fedora/RHEL/CentOS Stream）
```bash
sudo dnf install -y cmake make gcc-c++
sudo dnf install -y ceres-solver ceres-solver-devel eigen3-devel gflags-devel glog-devel suitesparse-devel
```

### 方案 C：Pacman（Arch/Manjaro）
```bash
sudo pacman -S --needed cmake gcc
sudo pacman -S --needed ceres-solver eigen glog gflags suitesparse
```

### 方案 D：Conda（跨平台、无 sudo）
```bash
conda create -n ceres_env -y
conda activate ceres_env
conda install -c conda-forge -y ceres-solver
```
> 使用 Conda 时，配置步骤加上一行：`-DCMAKE_PREFIX_PATH=$CONDA_PREFIX` 让 CMake 找到 Ceres。

### 方案 E：vcpkg（跨平台、无 sudo）
```bash
# 安装 vcpkg（已安装可跳过）
git clone https://github.com/microsoft/vcpkg.git
./vcpkg/bootstrap-vcpkg.sh
# 安装 ceres
./vcpkg/vcpkg install ceres[suitesparse]
```
配置 CMake 时添加：
```bash
-DCMAKE_TOOLCHAIN_FILE=$(pwd)/vcpkg/scripts/buildsystems/vcpkg.cmake
```

### 方案 F：源码构建
```bash
# 依赖（示例为 Ubuntu）
sudo apt-get update
sudo apt-get install -y cmake build-essential libeigen3-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev

# 构建 Ceres
git clone https://github.com/ceres-solver/ceres-solver.git
cd ceres-solver
cmake -S . -B build -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
sudo cmake --install build
```
如安装到自定义前缀，配置时可设置：
```bash
-DCMAKE_PREFIX_PATH=/your/prefix
# 或显式指定
-DCeres_DIR=/your/prefix/lib/cmake/Ceres
```

## 构建与运行

成功安装 Ceres 后，在项目根目录执行：
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/ceres_hello
```
如果你通过 Conda 安装，请在第一条命令追加：
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=$CONDA_PREFIX
```
若使用 vcpkg，追加：
```bash
-DCMAKE_TOOLCHAIN_FILE=/path/to/vcpkg/scripts/buildsystems/vcpkg.cmake
```

## 代码要点
- `Problem`：装配优化变量与残差（误差）项。
- `CostFunction`：定义残差计算（可使用 `AutoDiffCostFunction` 自动求导）。
- `LossFunction`：鲁棒核（本例未使用，传 `nullptr` 等价于普通最小二乘）。
- `Solver`：配置求解选项并运行求解，获取 `Summary` 报告。

示例残差：`r = 10 - x`，使得目标函数 `min (10 - x)^2`，收敛解为 `x=10`。

## 常见问题
- CMake 报错 `Could not find Ceres`：未安装或未在 CMake 路径中。按照上面安装方式，并补充 `CMAKE_PREFIX_PATH`/`Ceres_DIR`。
- 链接找不到 glog/gflags：按系统包管理器安装对应 `-dev` 包，或使用 Conda/vcpkg。

## 参考
- Ceres 官方文档：https://ceres-solver.googlesource.com/ceres-solver/+/master/docs/index.rst
