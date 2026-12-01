# V1.0 需求与架构

## 需求基线

权威来源为《Hybrid A* 路径规划算法库——软件需求与架构设计》V1.0，编制日期为 2026-11-19。原文件为 `Hybrid_AStar_软件需求与架构设计文档_V1.0.md`，§11.5 定义第一阶段的 16 项最低验收条件。[仓库内实施设计摘要](superpowers/specs/2026-11-27-hybrid-astar-v1-design.md) · [逐项验收证据](test_report.md#v10-验收清单)

V1.0 交付独立的 C++17 库和命令行 Demo。库以二维静态占据栅格、后轴中心起终位姿、车辆尺寸和规划配置为输入，搜索符合自行车运动学与车身碰撞约束的路径。调用方通过状态、消息和搜索统计处理失败。

## 模块边界

| 模块 | 职责 |
| --- | --- |
| [公开类型](../include/hybrid_astar/types.hpp)、[配置](../include/hybrid_astar/planner_config.hpp) | 定义位姿、栅格状态、动作、路径点、状态和统计，集中校验搜索参数 |
| [地图](../include/hybrid_astar/grid_map.hpp) | 保存占据状态，转换世界坐标与栅格索引 |
| [车辆](../include/hybrid_astar/vehicle_model.hpp)、[运动](../include/hybrid_astar/motion_model.hpp) | 校验车辆几何，从后轴位姿生成定转向角、有方向的圆弧和采样 |
| [碰撞](../include/hybrid_astar/collision_checker.hpp) | 检查膨胀车身与地图边界、栅格障碍的相交 |
| [状态离散化](../include/hybrid_astar/state_discretizer.hpp)、[代价](../include/hybrid_astar/cost_function.hpp)、[启发式](../include/hybrid_astar/heuristic.hpp) | 对连续位姿和动作历史构造状态键，计算转移代价及剩余距离估计 |
| [规划器](../include/hybrid_astar/planner.hpp)、[路径重建](../src/path_reconstruction.cpp) | 每次调用建立搜索上下文，回溯父节点，将原语重新采样并统计结果 |
| [Demo](../examples/basic_demo.cpp)、[可视化](../tools/visualize.py) | 通过公开接口规划，写出及读取地图、路径和摘要 |

库通过 `HybridAStarPlanner::plan` 接收 `const GridMap&`，搜索上下文在调用结束时释放。规划器按值保存车辆和配置。碰撞、离散化及障碍启发式对象借用地图，用作独立组件时调用方须保证地图在对象整个生存期内有效，且在障碍启发式使用期间保持不变。

原语计算、搜索顺序、启发式保证及限制记录在 [算法说明](algorithm_notes.md)。
