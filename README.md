# Hybrid A* 移动机器人路径规划算法库

Hybrid A* V1.0 是独立的 C++17 路径规划库。它在二维占据栅格中为阿克曼车辆规划可前进、可倒车的路径，返回连续位姿、行驶指令和搜索统计。规划以车辆后轴中心为参考，距离以米计，角度以弧度计。

## 构建和测试

Ubuntu 24.04（含 WSL）可通过以下命令安装构建工具。需要支持 C++17 的 GCC 和 Make。项目要求 CMake 3.16 或更新版本，下面的预设要求 CMake 3.21 或更新版本。CTest 中的可视化解析测试和绘图脚本均要求 Python 3.10 或更新版本。绘图另需 Matplotlib。

```sh
sudo apt update
sudo apt install build-essential cmake python3 python3-venv
```

使用 CMake 3.21 或更新版本时，在仓库根目录运行预设。

```sh
cmake --preset ubuntu-debug
cmake --build --preset ubuntu-debug
ctest --preset ubuntu-debug
```

CMake 3.16–3.20 可从同一目录运行以下命令。

```sh
cmake -S . -B build/ubuntu-debug -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build/ubuntu-debug
(cd build/ubuntu-debug && ctest --output-on-failure)
```

构建产物在 `build/ubuntu-debug/`，包括 `libhybrid_astar.a` 和 `basic_demo`。核心库只依赖 C++ 标准库。

## C++ API

车辆尺寸由调用方提供。栅格按行存储，第一行从左下角原点开始。下面的例子在一张空地图上规划直线路径。启用 `BUILD_TESTING` 时，`readme_example` 编译并运行此代码。

```cpp
#include "hybrid_astar/planner.hpp"

#include <vector>

int main()
{
    using namespace hybrid_astar;
    const GridMap map(20, 12, 0.5, 0.0, 0.0,
                      std::vector<CellState>(20 * 12, CellState::Free));
    const VehicleModel vehicle{1.0, 0.6, 0.2, 0.2, 0.5};
    const PlannerConfig config;
    const HybridAStarPlanner planner(config, vehicle);
    const PlanResult result = planner.plan(map, {2.0, 2.0, 0.0}, {6.0, 2.0, 0.0});
    return result.success() ? 0 : 1;
}
```

在同一 CMake 工程中用 `target_link_libraries(my_app PRIVATE hybrid_astar)` 链接库。也可将上述例子保存为 `my_app.cpp`，直接使用公开头文件和静态库编译。

```sh
c++ -std=c++17 -Iinclude my_app.cpp build/ubuntu-debug/libhybrid_astar.a -o build/my_app
./build/my_app
```

可在构造规划器前设置 `PlannerConfig`。字段、单位和初始实验值见 [配置示例](config/default_config.example)。

## Demo 和可视化

```sh
./build/ubuntu-debug/basic_demo --output-dir build/demo-output --heuristic obstacle
./build/ubuntu-debug/basic_demo --output-dir build/demo-euclidean --heuristic euclidean
```

默认输出目录为当前工作目录下的 `demo-output/`，默认启发式为 `obstacle`。上面的命令将两种模式的结果写入各自的目录，包含以下文件。

- `map.csv` 的首行记录地图尺寸、分辨率和原点，之后从地图底部到顶部逐行记录栅格。数值 `0`、`1`、`2` 分别表示空闲、占用、未知。[地图格式](examples/maps/README.md)
- `path.csv` 的列为 `x,y,yaw,direction,steering_angle,accumulated_length`。方向和转向描述从本点到下一点的弧段，`1` 为前进，`-1` 为倒车，终点的方向和转向均为 `0`。
- `summary.txt` 以 `key=value` 记录规划状态、统计信息、地图、起终点、车辆尺寸和生效配置。

在虚拟环境中安装绘图依赖并生成 PNG。

```sh
python3 -m venv build/visualization-venv
. build/visualization-venv/bin/activate
python3 -m pip install -r requirements-visualization.txt
python3 -m unittest tools/test_visualize.py -v
python3 tools/visualize.py --map build/demo-output/map.csv \
    --path build/demo-output/path.csv --output build/demo-output/plan.png
```

`--output` 使用无界面后端保存图片。具备图形会话时可省略该选项以打开交互窗口。空心圆标出路径实际终点。若同目录的 `summary.txt` 包含请求目标，星形和箭头标出该位置与朝向。`--show-footprints` 从该文件读取车辆尺寸和安全余量，并叠加膨胀后的车身轮廓。

## 模块与范围

- `GridMap` 管理栅格和坐标转换，`VehicleModel` 描述车辆几何，运动模型实现自行车模型传播和原语采样。
- `CollisionChecker` 检查矩形车身，`StateDiscretizer`、代价函数和启发式模块为搜索提供状态键、转移代价和优先级估计。
- `HybridAStarPlanner` 管理搜索、路径重建和统计。Demo 与绘图工具通过公开 API 和导出文件使用库。

V1.0 的非目标包括 Reeds–Shepp 距离和解析连接、路径平滑及平滑后可行性验证、ROS 2 消息适配和规划节点、RViz、控制器、Gazebo、SLAM、MLP 或其它学习型启发式、动态障碍处理及重规划。最优性和采样碰撞检测的边界见算法说明。

[需求与架构](docs/requirements_architecture.md) · [算法说明](docs/algorithm_notes.md) · [V1.0 验收报告](docs/test_report.md)
