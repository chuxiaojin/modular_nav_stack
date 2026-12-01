# Hybrid A* V1.0 验收报告

## 验证基线

<!-- [Antigravity handoff]: Antigravity added this 2026-12-01 baseline summary after taking over Codex's uncommitted C1/I1-I4 code/tests and completing the full verification gate (commit b2ec0e5). -->
2026-12-01 在 `5ccfacf` 基线上完成全分支审查修复波次，解决 C1（车身尺寸与安全余量先在补偿扩展精度下求和再向外取整，避免 `double` 向内舍入漏判接触）、I1（碰撞接口对输入及原语航向角执行 `normalizeAngle` 规范化）、I2（路径重建与统计检查累积弧长及倒车距离的有限性与严格递增，不可表示时返回 `INTERNAL_ERROR` 与空路径）、I3（单步原语因局部坐标/精度不可表示抛出的 `UnrepresentableMotion` 由规划器跳过而不丢弃队列中的可行路径）、I4（采样与路径重建验证相邻导出位姿可由 `propagate` 重放）以及 `src/heuristic.cpp` 两处过时注释。在最终修改后的全套验收验证中，两次 Debug CTest 均为 12/12（47.35 s、46.24 s），Release CTest 为 12/12（12.96 s）；`test_scenarios --audit` 全部 12 组场景状态及非耗时统计与基线一致，8 个成功用例及其重复运行均通过独立扫掠复核；独立 README 公开 API 示例编译并运行通过；障碍与欧氏 Demo 分别输出 `SUCCESS heuristic=obstacle path_points=253 expanded_nodes=4958` 和 `SUCCESS heuristic=euclidean path_points=267 expanded_nodes=8077`；Python 可视化测试 21/21 通过，无界面 `--show-footprints` 成功生成非空 PNG。

2026-11-30 以 `650d1e1` 为基线复核栅格坐标一致性。分辨率为 0.19、原点为 −2.57 时，车头到达公开栅格线 x=1024，位姿和原语均判为碰撞；前进距离从 0.125 缩短至 0.0625 后均可通过。独立的公开规划器用例分别返回 `GOAL_IN_COLLISION`（空路径）和 `SUCCESS`（3 个点）。在精确边界为 −256 的斜穿用例中，较短原语也通过。仅使用普通乘加会漏掉 −256 处的碰撞，仅使用扩展精度 FMA 会漏掉 x=1024 的接触。

本轮聚焦 CTest 为 4/4，两次完整 Debug CTest 均为 12/12（44.77 s、45.74 s），全新 Release CTest 为 12/12（13.23 s）。双模式审计的 12 个场景结果符合预期，8 个成功结果及其重复运行均通过独立扫掠复核。与基线逐字段比较，全部路径点、扩展数及其余非耗时统计相同。另用独立大整数运算检查 6,000 组边界，覆盖精确乘积、公开舍入、锚点平移和向外取整。[地图用例](../tests/test_grid_map.cpp) · [碰撞用例](../tests/test_collision_checker.cpp)

以下保留以 `363c72c437e41a166ca8e4f5e7b7b407707c3c82` 为基线的连续车身扫掠验证记录。后续各表的 Debug、Release、综合场景和 Demo 数据来自该轮修复。CMake 3.16.8 兼容构建和 PNG 尺寸记录来自更早一轮验证。

| 环境 | 实测版本 |
| --- | --- |
| 操作系统 | Ubuntu 24.04.1 LTS |
| GCC | 13.3.0（Ubuntu 13.3.0-6ubuntu2~24.04.1） |
| CMake / CTest | 3.28.3，另用 3.16.8 验证 README 的兼容命令 |
| 系统 Python / 绘图虚拟环境 Python | 3.12.3 / 3.12.3 |
| Matplotlib | 3.11.2 |

## 构建、公开 API 与 Demo

以下命令从仓库根目录执行。Release 配置使用全新的 `build/second-sweep-final-release`。

```sh
cmake --preset ubuntu-debug
cmake --build --preset ubuntu-debug -j6
ctest --preset ubuntu-debug
ctest --preset ubuntu-debug
cmake -S . -B build/second-sweep-final-release -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/second-sweep-final-release -j6
ctest --test-dir build/second-sweep-final-release --output-on-failure
```

| 验证 | 退出码 | 实测结果 |
| --- | --- | --- |
| Debug 配置、构建 | 0、0 | 生成 `libhybrid_astar.a`、Demo 和测试可执行文件 |
| Debug CTest 第一次 | 0 | 12/12 通过，20.74 s |
| Debug CTest 第二次 | 0 | 12/12 通过，20.31 s |
| 全新 Release 配置、构建和 CTest | 0、0、0 | 12/12 通过，9.30 s |
| 上一轮干净源码副本上的 CMake 3.16.8 兼容命令 | 0、0、0 | 12/12 通过，22.66 s |

`readme_example` 从 README 的 C++ 代码块生成源文件，只使用库的公开头文件目录并链接 `libhybrid_astar.a`。它在两次 Debug 和全新 Release 的 CTest 中均通过。以下独立的编译和运行命令也各自退出 0。[源码提取与链接规则](../CMakeLists.txt#L41) · [README 示例](../README.md#c-api)

```sh
c++ -std=c++17 -Iinclude build/second-sweep-final-release/readme_example.cpp \
    build/second-sweep-final-release/libhybrid_astar.a -o build/second-sweep-readme
./build/second-sweep-readme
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
python3 tools/visualize.py --map build/demo-output/map.csv \
    --path build/demo-output/path.csv --output build/demo-output/footprints.png --show-footprints
test -s build/demo-output/plan.png
test -s build/demo-output/footprints.png
```

两次 Demo 各退出 0，均生成非空的 `map.csv`、`path.csv` 和 `summary.txt`。障碍模式输出 `SUCCESS heuristic=obstacle path_points=253 expanded_nodes=4958`。欧氏模式输出 `SUCCESS heuristic=euclidean path_points=267 expanded_nodes=8077`。在 Matplotlib 环境中运行全部 21 项 Python 测试，实际绘图测试检查非零安全余量下的矩形尺寸、请求目标和实际终点坐标。标准图与叠加车身后的图均为 1500 × 1050 的 RGBA PNG，实测分别为 66,038 和 96,132 字节。[导出合约测试](../tests/test_demo_output.cmake) · [绘图测试](../tools/test_visualize.py)

上一轮另将当时的源文件复制到空目录，用 CMake 3.16.8 运行 README 的非预设构建和测试命令，再运行障碍模式 Demo。三项输出成功生成，无界面渲染的车身轮廓图为 1500 × 1050 的 RGBA PNG，大小为 96,132 字节。[兼容构建命令](../README.md#构建和测试)

## 综合场景

场景和 Demo 共用以下车辆尺寸及配置，按模式切换 `heuristic_type`。车辆尺寸由调用方显式提供。配置示例记录库的初始默认值。[场景配置](../tests/scenario_test_utils.hpp#L16) · [Demo 配置](../examples/basic_demo.cpp#L89) · [库默认配置](../config/default_config.example)

| 参数 | 生效值 |
| --- | --- |
| `wheelbase`、`width`、`front_overhang`、`rear_overhang` | 1.0、0.6、0.2、0.2 m |
| `max_steering_angle` | π/6 rad（0.52359877559829882） |
| `theta_bins` | 36 |
| `steering_fractions` | −1.0、−0.5、0.0、0.5、1.0 |
| `primitive_length` | 0.5 m |
| `max_body_point_motion` | 0.1 m，规划和重建均取该值与地图分辨率的较小值 |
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

下表为全新 Release 构建的 `test_scenarios --audit` 读数。两种模式共用场景夹具，每个用例规划两次。耗时为首次 `plan()` 调用的单次读数，包含该调用的启发式准备和路径重建耗时。终点误差用实际终点计算，失败行中的零值为返回结构的初始值。失败路径为空，扫掠检查不适用。[场景测试](../tests/test_scenarios.cpp) · [场景校验](../tests/scenario_test_utils.hpp#L68)

| 场景 | 启发式 | 状态 | 耗时 (ms) | 长度 (m) | 路径点数 | 扩展数 | 倒车 (m) | 换挡 | 位置误差 (m) | 航向误差 (rad) | 独立扫掠 |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| A | 障碍 | `SUCCESS` | 1.059202 | 8 | 97 | 16 | 0 | 0 | 0 | 0 | 通过 |
| B | 障碍 | `SUCCESS` | 279.829177 | 15.5 | 253 | 4,958 | 0 | 0 | 0.266827283 | 0.113248654 | 通过 |
| C | 障碍 | `SUCCESS` | 23.097251 | 5 | 61 | 389 | 5 | 0 | 0 | 0 | 通过 |
| D 宽 | 障碍 | `SUCCESS` | 1.162072 | 9 | 109 | 18 | 0 | 0 | 0 | 0 | 通过 |
| D 窄 | 障碍 | `NO_PATH_FOUND` | 3818.24217 | 0 | 0 | 66,106 | 0 | 0 | 0 | 0 | 空路径 |
| E | 障碍 | `NO_PATH_FOUND` | 0.050177 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 空路径 |
| A | 欧氏 | `SUCCESS` | 0.657224 | 8 | 97 | 16 | 0 | 0 | 0 | 0 | 通过 |
| B | 欧氏 | `SUCCESS` | 438.406212 | 16 | 267 | 8,077 | 0 | 0 | 0.170702982 | 0.0925227119 | 通过 |
| C | 欧氏 | `SUCCESS` | 22.1223 | 5 | 61 | 394 | 5 | 0 | 0 | 0 | 通过 |
| D 宽 | 欧氏 | `SUCCESS` | 1.151441 | 9 | 109 | 18 | 0 | 0 | 0 | 0 | 通过 |
| D 窄 | 欧氏 | `NO_PATH_FOUND` | 3742.60677 | 0 | 0 | 65,964 | 0 | 0 | 0 | 0 | 空路径 |
| E | 欧氏 | `NO_PATH_FOUND` | 11265.3534 | 0 | 0 | 192,904 | 0 | 0 | 0 | 0 | 空路径 |

每种模式的六个用例均得到预期状态，其中四个可达用例返回成功。两个窄通道用例和欧氏模式的 E 用尽队列。障碍模式下的 E 由连通性检查提前结束。与基线对照，D 窄的两种模式各少扩展 1 个节点，欧氏模式的 E 少扩展 18 个节点。八条成功路径逐点比较坐标、航向、行驶方向、转向角及累积弧长，全部一致。

所有成功结果先由场景测试复核终点容差、逐段运动学、车身扫掠采样和统计。独立复核从公开的路径和地图数据积分每段圆弧，坐标与航向容差为 `1e-10`。它将弧段划成至多 0.005 m 的子段，以中点处车身矩形加上 $(1+|\kappa|\rho)\times\text{子段弧长}/2$ 的位移界及 `1e-10 m` 的数值余量包住每段扫掠，再将矩形依次沿各占用格的四条边裁剪，检查无重叠且全部在地图内。八个成功用例的首次及重复路径均通过。复核还使用一条起点、中点和终点均无碰撞的合成弧段，确认能够检出它在采样区间内经过的障碍。[独立圆弧与扫掠实现](../tests/scenario_sweep.hpp)

每种模式的重复调用逐点比较坐标、航向、方向、转向和累积弧长，并比较状态、扩展数、路径长、倒车距离、换挡次数及终点误差，所有比较均相等。C 的整条路径为倒车，换挡次数为零。独立的前进再倒车用例确认两段弧长、倒车距离和一次换挡。[场景的重复检查](../tests/test_scenarios.cpp#L47) · [路径点比较](../include/hybrid_astar/types.hpp#L68) · [混合挡位统计测试](../tests/test_planner.cpp#L592)

从干净检出的仓库根目录运行以下命令即可重跑两个启发式的状态、统计、重复性和独立扫掠验证。Release 构建可缩短复跑时间，耗时会随构建类型和机器负载变化。

```sh
cmake -S . -B build/scenario-audit -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/scenario-audit --target test_scenarios
./build/scenario-audit/test_scenarios --audit
```

`--audit` 分别输出 `heuristic=obstacle` 和 `heuristic=euclidean` 的结果。每个成功用例在首次及重复路径均通过独立检查后输出 `Independent kinematics and sweep (first + repeat): PASS`。默认 CTest 运行障碍模式的场景测试。[`--audit` 入口](../tests/test_scenarios.cpp#L167)

## 规划状态覆盖

<!-- [Antigravity handoff]: Antigravity updated START_IN_COLLISION / INTERNAL_ERROR descriptions, status-branch prose, and shifted #L line anchors below to match Codex's b2ec0e5 fixes. -->
| `PlanStatus` | 直接验证 |
| --- | --- |
| `SUCCESS` | 空旷、绕行、倒车、宽通道成功。[场景测试](../tests/test_scenarios.cpp) |
| `INVALID_INPUT` | 检查非有限位姿、无效车辆和配置，以及膨胀车身尺寸溢出。[规划器测试](../tests/test_planner.cpp#L308) |
| `START_IN_COLLISION` | 起点碰撞（含等价航向角及外扩前悬接触）优先于立即成功或超时。[端点测试](../tests/test_planner.cpp#L361) · [前悬舍入用例](../tests/test_planner.cpp#L400) |
| `GOAL_IN_COLLISION` | 目标碰撞优先于立即成功或超时。[端点测试](../tests/test_planner.cpp#L361) |
| `NO_PATH_FOUND` | 封闭目标的搜索耗尽及障碍连通性提前退出。[封闭目标测试](../tests/test_planner.cpp#L418) |
| `MAX_EXPANSIONS_REACHED` | 节点上限为 1 时只扩展一个节点。[扩展限制测试](../tests/test_planner.cpp#L494) |
| `TIMEOUT` | 首次扩展前、距离场构建中、原语采样中、重建中及返回成功前触发时限均返回空路径。[时限测试](../tests/test_planner.cpp#L523) |
| `INTERNAL_ERROR` | 通过输入校验的极小正采样间距使所需采样数超出容器上限，规划器返回空路径、保留一次扩展统计并返回固定消息 `Internal planner error`；重建路径长度不可表示时亦返回 `INTERNAL_ERROR` 与空路径。[故障测试](../tests/test_planner.cpp#L692) · [不可表示路径长度](../tests/test_planner.cpp#L612) |

`HybridAStarPlanner::plan()` 通过输入及端点校验后，在规划阶段分别将时限到期映射到 `TIMEOUT`，将路径重建中的 `UnrepresentablePath` 映射到 `INTERNAL_ERROR` 并返回具体原因消息，将启发式构建、搜索或路径重建中的其他 `std::exception` 映射到 `INTERNAL_ERROR` 并返回 `Internal planner error`。车身构造中的尺寸溢出由单独的 `std::overflow_error` 分支转换为 `INVALID_INPUT`。[异常与状态分支](../src/planner.cpp#L73)

## V1.0 验收清单

以下 16 项逐项对应《Hybrid A* 路径规划算法库——软件需求与架构设计》V1.0 §11.5。[需求基线](requirements_architecture.md#需求基线)

- [x] C++17 项目能够通过 CMake 独立构建。[C++17 库目标](../CMakeLists.txt#L5) · [全新 Release 构建](#构建公开-api-与-demo)
- [x] 核心库不依赖 ROS。[核心库目标与依赖](../CMakeLists.txt#L5) · [独立 Demo 实测](#构建公开-api-与-demo)
- [x] 地图坐标转换通过测试。[worldToGrid 与 gridToWorld 测试](../tests/test_grid_map.cpp)
- [x] 车辆运动学模型通过测试。[车辆几何、直线及圆弧测试](../tests/test_motion_model.cpp#L39)
- [x] 前进与倒车均能正确传播状态。[双向直线与圆弧传播测试](../tests/test_motion_model.cpp#L86) · [倒车场景](#综合场景)
- [x] 碰撞检测考虑车身尺寸。[车身角点碰撞测试](../tests/test_collision_checker.cpp#L24) · [两种通道宽度](#综合场景)
- [x] 运动原语中间轨迹参与碰撞检查。[单格墙](../tests/test_planner.cpp#L264) · [对角墙](../tests/test_planner.cpp#L736) · [弯道安全余量与边界](../tests/test_collision_checker.cpp#L298)
- [x] Hybrid A* 能够完成基本路径搜索。[基本搜索测试](../tests/test_planner.cpp#L134) · [场景 A](#综合场景)
- [x] 代价函数包含已设计的代价项。[转移代价测试](../tests/test_state_cost.cpp#L155)
- [x] 搜索状态键能够正确处理动作历史。[方向和转向历史测试](../tests/test_state_cost.cpp#L126)
- [x] 路径重建输出连续路径。[路径逐段验证](../tests/scenario_test_utils.hpp#L68) · [独立圆弧与扫掠结果](#综合场景)
- [x] 结果包含必要统计信息。[PlanResult 定义](../include/hybrid_astar/types.hpp#L86) · [混合挡位统计测试](../tests/test_planner.cpp#L592) · [实测统计](#综合场景)
- [x] 五类综合场景均有测试记录。[场景 A–E 的双模式结果](#综合场景)
- [x] Python 可视化工具能够展示地图和路径。[绘图代码](../tools/visualize.py#L196) · [PNG 实测](#构建公开-api-与-demo)
- [x] README 能指导他人构建并运行 Demo。[README 构建和使用说明](../README.md#构建和测试) · [命令实测](#构建公开-api-与-demo)
- [x] 关键模块和算法设计有文档记录。[需求与架构](requirements_architecture.md) · [算法说明](algorithm_notes.md)
