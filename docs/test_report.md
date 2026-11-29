# Hybrid A* V1.0 验收报告

## 验证基线

验证的源代码提交为 `9b02326a80924d93bfc57dc7d8cea35a0c21d1b6`。本报告所在的后续文档提交增加了 README 示例的 CTest 构建规则。规划库、Demo、绘图代码和已有测试均使用上述源代码基线。

| 环境 | 实测版本 |
| --- | --- |
| 操作系统 | Ubuntu 24.04.1 LTS |
| GCC | 13.3.0（Ubuntu 13.3.0-6ubuntu2~24.04.1） |
| CMake / CTest | 3.28.3 |
| 系统 Python / 绘图虚拟环境 Python | 3.12.3 / 3.12.3 |
| Matplotlib | 3.11.2 |

## 构建、公开 API 与 Demo

以下命令从仓库根目录执行。Release 配置前 `build/v1-verification` 不存在。

```sh
cmake --preset ubuntu-debug
cmake --build --preset ubuntu-debug
ctest --preset ubuntu-debug
ctest --preset ubuntu-debug
cmake -S . -B build/v1-verification -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/v1-verification
ctest --test-dir build/v1-verification --output-on-failure
```

| 验证 | 退出码 | 实测结果 |
| --- | --- | --- |
| Debug 配置、构建 | 0、0 | 生成 `libhybrid_astar.a`、Demo 和测试可执行文件 |
| Debug CTest 第一次 | 0 | 12/12 通过，23.05 s |
| Debug CTest 第二次 | 0 | 12/12 通过，21.29 s |
| 全新 Release 配置、构建和 CTest | 0、0、0 | 12/12 通过，8.70 s |

`readme_example` 从 README 的 C++ 代码块生成源文件，只使用库的公开头文件目录并链接 `libhybrid_astar.a`。它在两次 Debug 和全新 Release 的 CTest 中均通过。以下独立的编译和运行命令也各自退出 0。[源码提取与链接规则](../CMakeLists.txt#L41) · [README 示例](../README.md#c-api)

```sh
c++ -std=c++17 -Iinclude build/ubuntu-debug/readme_example.cpp \
    build/ubuntu-debug/libhybrid_astar.a -o build/readme_public_consumer
./build/readme_public_consumer
```

```sh
./build/ubuntu-debug/basic_demo --output-dir build/demo-output --heuristic obstacle
./build/ubuntu-debug/basic_demo --output-dir build/demo-euclidean --heuristic euclidean
. build/visualization-venv/bin/activate
export MPLCONFIGDIR="$PWD/build/matplotlib-cache"
unset DISPLAY WAYLAND_DISPLAY
python3 -m unittest tools/test_visualize.py -v
python3 tools/visualize.py --map build/demo-output/map.csv \
    --path build/demo-output/path.csv --output build/demo-output/plan.png
test -s build/demo-output/plan.png
```

两次 Demo 各退出 0，均生成 `map.csv`、`path.csv` 和 `summary.txt`。障碍模式输出 `SUCCESS heuristic=obstacle path_points=231 expanded_nodes=4958`。欧氏模式输出 `SUCCESS heuristic=euclidean path_points=240 expanded_nodes=8077`。Python 单元测试为 18/18，绘图和非空检查均退出 0。`plan.png` 经文件类型检查为 1500 × 1050 的 RGBA PNG，实测 63,059 字节。[导出合约测试](../tests/test_demo_output.cmake) · [绘图测试](../tools/test_visualize.py)

另从 `git archive` 解包上述源代码基线到空目录。在其中以 `-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF` 构建 `basic_demo` 后，运行同一障碍模式命令并生成三项输出。随后从该目录无界面渲染标准图片和追加 `--show-footprints` 的图片，大小分别为 63,059 和 92,879 字节，均为 1500 × 1050 的 RGBA PNG。归档、配置、构建、Demo、两次渲染和文件检查全部退出 0。Demo 的动态链接项为常规 C/C++ 运行库和加载器。

## 综合场景

场景和 Demo 共用以下车辆尺寸及配置，按模式切换 `heuristic_type`。车辆尺寸由调用方显式提供。配置示例记录库的初始默认值。[场景配置](../tests/scenario_test_utils.hpp#L16) · [Demo 配置](../examples/basic_demo.cpp#L89) · [库默认配置](../config/default_config.example)

| 参数 | 生效值 |
| --- | --- |
| `wheelbase`、`width`、`front_overhang`、`rear_overhang` | 1.0、0.6、0.2、0.2 m |
| `max_steering_angle` | π/6 rad（0.52359877559829882） |
| `theta_bins` | 36 |
| `steering_fractions` | −1.0、−0.5、0.0、0.5、1.0 |
| `primitive_length` | 0.5 m |
| `max_body_point_motion` | 0.1 m |
| `safety_margin` | 0.0 m |
| `position_tolerance` | 0.3 m |
| `yaw_tolerance` | 10°（0.17453292519943295 rad） |
| `cost_weights.reverse`、`.steering`、`.gear_switch`、`.steering_change` | 1.0、0.1、5.0、0.2 |
| `max_expansions` | 500,000 |
| `max_planning_time` | 30,000,000,000 ns（30 s） |
| `unknown_is_obstacle` | `true` |
| `heuristic_type` | `Euclidean` 与 `ObstacleAware` 分别运行 |

所有地图分辨率均为 0.5 m，原点为 `(0, 0)`，边缘为占用栅格。行列索引从 0 开始。起点、目标位姿按 `(x, y, yaw)` 记录。D 场景包含一宽一窄两个用例。

| 场景 | 栅格数 | 起点 | 目标 | 障碍布局 |
| --- | --- | --- | --- | --- |
| A 空旷 | 30 × 20 | (2, 2, 0) | (10, 2, 0) | 边缘以内空旷 |
| B 绕障 | 30 × 24 | (2, 3, 0) | (12, 3, 0) | 第 15 列为墙，第 16–20 行为开口 |
| C 倒车 | 24 × 5 | (8, 1.25, 0) | (3, 1.25, 0) | 纵向走廊，车辆朝向远离目标 |
| D 宽通道 | 30 × 20 | (3, 5.25, 0) | (12, 5.25, 0) | 第 15 列为墙，第 9–11 行为 1.5 m 开口 |
| D 窄通道 | 30 × 20 | (3, 5.25, 0) | (12, 5.25, 0) | 第 15 列为墙，第 10 行为 0.5 m 开口 |
| E 封闭目标 | 30 × 30 | (2, 2, 0) | (10.75, 10.75, 0) | 目标位于由行、列索引 17 和 25 围成的墙内 |

实测值来自同一 Debug 库。验收时在构建目录复制场景测试与夹具，将夹具中唯一的启发式选择分别设为两种模式，并输出状态名及统计。每个用例规划两次。下表耗时为各用例首次 `plan()` 调用的单次读数，包含该调用的启发式准备和路径重建耗时。终点误差用实际终点计算，失败行中的零值为返回结构的初始值。失败路径为空，扫掠检查不适用。[场景测试](../tests/test_scenarios.cpp) · [场景校验](../tests/scenario_test_utils.hpp#L68)

| 场景 | 启发式 | 状态 | 耗时 (ms) | 长度 (m) | 扩展数 | 倒车 (m) | 换挡 | 位置误差 (m) | 航向误差 (rad) | 独立扫掠 |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| A | 障碍 | `SUCCESS` | 2.148759 | 8 | 16 | 0 | 0 | 0 | 0 | 通过 |
| B | 障碍 | `SUCCESS` | 717.132595 | 15.5 | 4,958 | 0 | 0 | 0.266827283 | 0.113248654 | 通过 |
| C | 障碍 | `SUCCESS` | 42.120057 | 5 | 389 | 5 | 0 | 0 | 0 | 通过 |
| D 宽 | 障碍 | `SUCCESS` | 2.451432 | 9 | 18 | 0 | 0 | 0 | 0 | 通过 |
| D 窄 | 障碍 | `NO_PATH_FOUND` | 9299.55121 | 0 | 66,106 | 0 | 0 | 0 | 0 | 空路径 |
| E | 障碍 | `NO_PATH_FOUND` | 0.118299 | 0 | 0 | 0 | 0 | 0 | 0 | 空路径 |
| A | 欧氏 | `SUCCESS` | 1.929235 | 8 | 16 | 0 | 0 | 0 | 0 | 通过 |
| B | 欧氏 | `SUCCESS` | 1178.28038 | 16 | 8,077 | 0 | 0 | 0.170702982 | 0.0925227119 | 通过 |
| C | 欧氏 | `SUCCESS` | 41.130516 | 5 | 394 | 5 | 0 | 0 | 0 | 通过 |
| D 宽 | 欧氏 | `SUCCESS` | 2.13941 | 9 | 18 | 0 | 0 | 0 | 0 | 通过 |
| D 窄 | 欧氏 | `NO_PATH_FOUND` | 9070.80444 | 0 | 65,964 | 0 | 0 | 0 | 0 | 空路径 |
| E | 欧氏 | `NO_PATH_FOUND` | 25629.2465 | 0 | 192,937 | 0 | 0 | 0 | 0 | 空路径 |

每种模式的六个用例均得到预期状态，其中四个可达用例返回成功。两个窄通道用例和欧氏模式的 E 用尽队列。障碍模式下的 E 由连通性检查提前结束。欧氏模式的 E 本次耗时约 25.6 s，距离 30 s 上限较近。

所有成功结果先由场景测试复核终点容差、逐段运动学、车身扫掠采样和统计。验收时另用独立圆弧积分复算每段终点，坐标与航向容差为 `1e-10`。独立扫掠将弧段划成至多 0.005 m 的子段，以中点处车身矩形加上 $(1+|\kappa|\rho)\times\text{子段弧长}/2$ 的位移界及 `1e-10 m` 的数值余量包住每段扫掠，再将矩形依次沿各占用格的四条边裁剪，检查无重叠且全部在地图内。圆弧积分和裁剪均在验收程序内计算。八个成功用例的首次及重复路径均通过。

每种模式的重复调用逐点比较坐标、航向、方向、转向和累积弧长，并比较状态、扩展数、路径长、倒车距离、换挡次数及终点误差，所有比较均相等。C 的整条路径为倒车，换挡次数为零。独立的前进再倒车用例确认两段弧长、倒车距离和一次换挡。[场景的重复检查](../tests/test_scenarios.cpp#L27) · [路径点比较](../include/hybrid_astar/types.hpp#L68) · [混合挡位统计测试](../tests/test_planner.cpp#L392)

可用以下命令重跑同一套场景夹具的状态、逐段运动学、扫掠采样与重复性断言。

```sh
ctest --preset ubuntu-debug -R '^scenarios$' -V
mkdir -p build/scenarios-euclidean
cp tests/test_scenarios.cpp build/scenarios-euclidean/
sed 's/HeuristicType::ObstacleAware/HeuristicType::Euclidean/' \
    tests/scenario_test_utils.hpp > build/scenarios-euclidean/scenario_test_utils.hpp
c++ -std=c++17 -Iinclude -Itests build/scenarios-euclidean/test_scenarios.cpp \
    build/ubuntu-debug/libhybrid_astar.a -o build/scenarios-euclidean/test_scenarios
./build/scenarios-euclidean/test_scenarios
```

## 规划状态覆盖

| `PlanStatus` | 直接验证 |
| --- | --- |
| `SUCCESS` | 空旷、绕行、倒车、宽通道成功。[场景测试](../tests/test_scenarios.cpp) |
| `INVALID_INPUT` | 检查非有限位姿、无效车辆和配置，以及膨胀车身尺寸溢出。[规划器测试](../tests/test_planner.cpp#L199) |
| `START_IN_COLLISION` | 起点碰撞优先于立即成功或超时。[端点测试](../tests/test_planner.cpp#L252) |
| `GOAL_IN_COLLISION` | 目标碰撞优先于立即成功或超时。[端点测试](../tests/test_planner.cpp#L252) |
| `NO_PATH_FOUND` | 封闭目标的搜索耗尽及障碍连通性提前退出。[封闭目标测试](../tests/test_planner.cpp#L276) |
| `MAX_EXPANSIONS_REACHED` | 节点上限为 1 时只扩展一个节点。[扩展限制测试](../tests/test_planner.cpp#L352) |
| `TIMEOUT` | 首次扩展前触发时限并返回空路径。[时限测试](../tests/test_planner.cpp#L381) |
| `INTERNAL_ERROR` | 通过输入校验的极小正采样间距使所需采样数超出容器上限。规划器返回空路径并保留一次扩展的统计。用同一配置运行两次额外确认消息为 `Internal planner error`。[故障测试](../tests/test_planner.cpp#L412) |

`HybridAStarPlanner::plan()` 仅在通过输入及端点校验后，用一个顶层 `catch (const std::exception&)` 捕获启发式构建、搜索或路径重建中的内部异常，并返回上述固定消息。车身构造中的尺寸溢出由单独的 `std::overflow_error` 分支转换为 `INVALID_INPUT`。[异常与状态分支](../src/planner.cpp#L64)

## V1.0 验收清单

以下 16 项逐项对应《Hybrid A* 路径规划算法库——软件需求与架构设计》V1.0 §11.5。[需求基线](requirements_architecture.md#需求基线)

- [x] C++17 项目能够通过 CMake 独立构建。[C++17 库目标](../CMakeLists.txt#L5) · [全新 Release 构建](#构建公开-api-与-demo)
- [x] 核心库不依赖 ROS。[核心库目标与依赖](../CMakeLists.txt#L5) · [独立 Demo 实测](#构建公开-api-与-demo)
- [x] 地图坐标转换通过测试。[worldToGrid 与 gridToWorld 测试](../tests/test_grid_map.cpp#L31)
- [x] 车辆运动学模型通过测试。[车辆几何、直线及圆弧测试](../tests/test_motion_model.cpp#L39)
- [x] 前进与倒车均能正确传播状态。[双向直线与圆弧传播测试](../tests/test_motion_model.cpp#L86) · [倒车场景](#综合场景)
- [x] 碰撞检测考虑车身尺寸。[车身角点碰撞测试](../tests/test_collision_checker.cpp#L23) · [两种通道宽度](#综合场景)
- [x] 运动原语中间轨迹参与碰撞检查。[原语中间和端点测试](../tests/test_collision_checker.cpp#L166) · [规划器拒绝穿越障碍的原语](../tests/test_planner.cpp#L173)
- [x] Hybrid A* 能够完成基本路径搜索。[基本搜索测试](../tests/test_planner.cpp#L74) · [场景 A](#综合场景)
- [x] 代价函数包含已设计的代价项。[转移代价测试](../tests/test_state_cost.cpp#L155)
- [x] 搜索状态键能够正确处理动作历史。[方向和转向历史测试](../tests/test_state_cost.cpp#L126)
- [x] 路径重建输出连续路径。[路径逐段验证](../tests/scenario_test_utils.hpp#L68) · [独立圆弧与扫掠结果](#综合场景)
- [x] 结果包含必要统计信息。[PlanResult 定义](../include/hybrid_astar/types.hpp#L86) · [混合挡位统计测试](../tests/test_planner.cpp#L392) · [实测统计](#综合场景)
- [x] 五类综合场景均有测试记录。[场景 A–E 的双模式结果](#综合场景)
- [x] Python 可视化工具能够展示地图和路径。[绘图代码](../tools/visualize.py#L192) · [PNG 实测](#构建公开-api-与-demo)
- [x] README 能指导他人构建并运行 Demo。[README 构建和使用说明](../README.md#构建和测试) · [命令实测](#构建公开-api-与-demo)
- [x] 关键模块和算法设计有文档记录。[需求与架构](requirements_architecture.md) · [算法说明](algorithm_notes.md)
