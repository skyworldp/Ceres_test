cmake_minimum_required(VERSION 3.14)
project(CeresTest LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 寻找 Ceres Solver
find_package(Ceres REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(main src/main.cpp)

target_link_libraries(main PRIVATE Ceres::ceres ${OpenCV_LIBS})

# 更详细的编译信息（可选）
# set(CMAKE_VERBOSE_MAKEFILE ON)
