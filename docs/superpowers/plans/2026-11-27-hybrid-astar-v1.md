# Hybrid A* V1.0 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现一个独立的 C++17 Hybrid A* 算法库，能在二维占据栅格中为可前进/倒车的阿克曼车辆输出运动学可行、车身无碰撞的连续路径以及可复现统计。

**Architecture:** 采用已确认的风险优先混合路线：先用单元测试固定地图、运动学和扫掠碰撞，再串起使用欧氏启发式的最小 Hybrid A* 闭环。搜索使用连续位姿传播、含上一方向/转向索引的离散状态键、节点池、可跳过过期项并允许重开的确定性 Open List；基线稳定后再增加障碍物感知启发式、五类场景、Demo 和可视化。

**Tech Stack:** C++17, GCC, CMake >= 3.16, STL, CTest, Python 3, Matplotlib

**Spec:** `docs/superpowers/specs/2026-11-27-hybrid-astar-v1-design.md` and source baseline `/mnt/d/课程/Hybrid_AStar_软件需求与架构设计文档_V1.0.md`

## Global Constraints

- 核心库必须是 C++17，目标环境是 Ubuntu Linux / GCC，构建基线是 CMake 3.16 或更高。
- 核心库只依赖 C++ 标准库；不引入 ROS、Gazebo、RViz、PyTorch、GPU 或其他运行时依赖。
- 全项目使用米、弧度和秒；车辆位姿参考点是后轴中心，yaw 归一化至 `[-pi, pi)`。
- 地图原点表示左下角栅格边界，不支持旋转原点；默认将 UNKNOWN 作为不可通行。
- 车身使用矩形近似，车身与障碍栅格接触即视为碰撞；每段运动原语必须检查中间采样。
- 基础搜索同时生成前进和倒车原语，状态键必须包含上一方向与上一转向索引。
- Open List 必须允许更优路径重开状态，跳过过期队列项，并按 `f` 、`h` 、插入序号依次平局。
- 航向分箱、原语长度、采样上限、目标容差、代价权重和资源上限必须集中配置，不能散落在搜索代码中。
- 同一输入与配置的路径和搜索统计必须可重复；时间统计除外。
- Reeds-Shepp、解析连接、路径平滑、ROS 2 适配和机器学习不在本计划内。

## Review Focus

- 非有限位姿、非法车辆参数和非法搜索参数必须返回 `INVALID_INPUT` 或在构造地图时明确拒绝，不允许 NaN/Inf 进入容器比较。
- 负地图原点、恰在栅格边界上的世界坐标以及地图右/上边界必须使用 floor 语义并严格区分内外。
- 车身角点接触障碍栅格、原语中点穿过障碍以及车身部分越界都必须判为碰撞。
- 起点没有上一动作，第一段原语不得产生换挡或转向变化惩罚，但后续同位姿/同航向不同动作历史不得合并。
- 无路径、超过扩展数和超时必须返回不同状态并保留已有统计，不能返回无原因的空路径。

---

## File Map

### Public library surface

- `include/hybrid_astar/math_utils.hpp`: 角度归一化、最小角差和有限数检查。
- `include/hybrid_astar/types.hpp`: 位姿、点、栅格索引、方向、栅格状态、状态键、路径点和规划结果。
- `include/hybrid_astar/planner_config.hpp`: 代价权重、启发式类型、搜索参数和校验。
- `include/hybrid_astar/grid_map.hpp`: 不可变地图数据、坐标转换和栅格查询。
- `include/hybrid_astar/vehicle_model.hpp`: 车辆几何、转弯半径和局部轮廓。
- `include/hybrid_astar/motion_model.hpp`: 圆弧积分、原语生成和中间采样。
- `include/hybrid_astar/collision_checker.hpp`: 位姿车身与整段原语碰撞检查。
- `include/hybrid_astar/state_discretizer.hpp`: 连续位姿及动作历史到 `StateKey` 的映射。
- `include/hybrid_astar/cost_function.hpp`: 单次状态转移代价。
- `include/hybrid_astar/heuristic.hpp`: 欧氏和二维障碍物感知启发式。
- `include/hybrid_astar/planner.hpp`: `HybridAStarPlanner` 稳定公共入口。

### Implementations and internal search

- `src/*.cpp`: 每个公共模块的实现。
- `src/search_context.hpp`: 仅规划器与内部测试可见的搜索节点、Open List 记录、最优 `g` 和确定性比较器。
- `src/path_reconstruction.hpp` and `src/path_reconstruction.cpp`: 父节点回溯、原语重采样和路径统计。

### Tests, demo, and tools

- `tests/test_support.hpp`: 无第三方依赖的断言和测试主入口。
- `tests/test_*.cpp`: 按模块分开的 CTest 可执行测试。
- `tests/scenario_test_utils.hpp`: 五类场景共享的地图构造与独立路径复核。
- `examples/basic_demo.cpp` and `examples/demo_io.hpp`: 构造障碍物绕行场景、调用公共 API 并导出 CSV/摘要。
- `tools/visualize.py`: 读取 Demo 输出并绘制地图、路径、方向和车身。
- `requirements-visualization.txt`: 可视化的独立 Python 依赖。

### Documentation and configuration

- `config/default_config.example`: 初始实验基线，不作为自动解析的运行时配置。
- `docs/requirements_architecture.md`: 将权威需求文档纳入仓库的位置和版本说明。
- `docs/algorithm_notes.md`: 实际算法、启发式保证与已知限制。
- `docs/test_report.md`: 环境、配置、五类场景和性能基线。
- `README.md`: 构建、测试、Demo、可视化与公共 API 入门。

### Task 1: Establish the library, shared types, configuration, and test harness

**Files:**
- Create: `include/hybrid_astar/math_utils.hpp`
- Create: `include/hybrid_astar/types.hpp`
- Create: `include/hybrid_astar/planner_config.hpp`
- Create: `src/planner_config.cpp`
- Create: `tests/test_support.hpp`
- Create: `tests/test_types_config.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: existing CMake preset and C++17 toolchain.
- Produces: `normalizeAngle(double)`, `shortestAngleDifference(double,double)`, `Direction`, `CellState`, `Pose2D`, `Point2D`, `GridIndex`, `StateKey`, `PathPoint`, `PlanStatus`, `PlanResult`, `CostWeights`, `HeuristicType`, `PlannerConfig`, and `validatePlannerConfig(const PlannerConfig&) -> std::optional<std::string>`.

- [ ] **Step 1: Add the failing public-foundation tests and CTest target**

  Add cases whose assertions are equivalent to:

  ```cpp
  CHECK_NEAR(normalizeAngle(kPi), -kPi, 1e-12);
  CHECK_NEAR(normalizeAngle(-kPi - 0.2), kPi - 0.2, 1e-12);
  CHECK_NEAR(shortestAngleDifference(-kPi + 0.1, kPi - 0.1), 0.2, 1e-12);
  CHECK(static_cast<int>(Direction::Reverse) == -1);
  CHECK(static_cast<int>(Direction::None) == 0);
  CHECK(static_cast<int>(Direction::Forward) == 1);
  CHECK(default_config.steering_fractions == std::vector<double>({-1.0, -0.5, 0.0, 0.5, 1.0}));
  CHECK(!validatePlannerConfig(default_config).has_value());
  CHECK(validatePlannerConfig(config_with_negative_weight).has_value());
  CHECK(validatePlannerConfig(config_with_zero_theta_bins).has_value());
  CHECK(validatePlannerConfig(config_with_nan_tolerance).has_value());
  ```

- [ ] **Step 2: Configure and build to prove the new test fails**

  Run: `cmake --preset ubuntu-debug && cmake --build --preset ubuntu-debug --target test_types_config`

  Expected: FAIL because the `hybrid_astar` headers or symbols do not exist.

- [ ] **Step 3: Implement the public foundations and initial experimental defaults**

  Define `kPi`, inline angle helpers, and these exact public types:

  ```cpp
  enum class Direction : std::int8_t { Reverse = -1, None = 0, Forward = 1 };
  enum class CellState : std::uint8_t { Free = 0, Occupied = 1, Unknown = 2 };
  struct Point2D { double x; double y; };
  struct Pose2D { double x; double y; double yaw; };
  struct GridIndex { int x; int y; };
  struct StateKey {
      int x_index; int y_index; int theta_bin;
      Direction previous_direction; int previous_steering_index;
  };
  struct PathPoint {
      double x; double y; double yaw;
      Direction direction; double steering_angle; double accumulated_length;
  };
  enum class PlanStatus {
      SUCCESS, INVALID_INPUT, START_IN_COLLISION, GOAL_IN_COLLISION,
      NO_PATH_FOUND, MAX_EXPANSIONS_REACHED, TIMEOUT, INTERNAL_ERROR
  };
  enum class HeuristicType { Euclidean, ObstacleAware };
  struct CostWeights {
      double reverse; double steering; double gear_switch; double steering_change;
  };
  ```

  Add field-wise `operator==` for `Point2D`, `Pose2D`, `GridIndex`, `StateKey`, and `PathPoint`; exact equality is used only for deterministic repeated-output checks, while numerical correctness tests use tolerances. `PlanResult` contains `status`, `path`, `path_length`, `planning_time_ms`, `expanded_nodes`, `reverse_distance`, `gear_switch_count`, `goal_position_error`, `goal_yaw_error`, `message`, plus `success() const noexcept`.

  `PlannerConfig` has fields `std::size_t theta_bins`, `std::vector<double> steering_fractions`, `double primitive_length`, `double max_body_point_motion`, `double safety_margin`, `double position_tolerance`, `double yaw_tolerance`, `CostWeights cost_weights`, `std::size_t max_expansions`, `std::chrono::nanoseconds max_planning_time`, `bool unknown_is_obstacle`, and `HeuristicType heuristic_type`. Use these explicitly labeled experimental defaults: `theta_bins=72`, steering fractions `{-1,-0.5,0,0.5,1}`, `primitive_length=0.5 m`, `max_body_point_motion=0.1 m`, `safety_margin=0`, `position_tolerance=0.3 m`, `yaw_tolerance=10 degrees in radians`, weights `{reverse=1.0, steering=0.1, gear_switch=5.0, steering_change=0.2}`, `max_expansions=200000`, `max_planning_time=5 s`, `unknown_is_obstacle=true`, `heuristic_type=Euclidean`.

  `validatePlannerConfig` rejects non-finite values, empty/non-finite/out-of-range `[-1,1]` steering fractions, zero bins, nonpositive primitive/sampling/tolerance/resource values, safety margin below zero, yaw tolerance above `pi`, and negative weights.

  Add `hybrid_astar` as a library target, expose `include/`, keep C++17 public, and add a small `add_hybrid_astar_test(name, source)` CMake helper. Do not add external test dependencies.

- [ ] **Step 4: Run the foundation test and the existing smoke test**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(types_config|basic_demo_runs)$'`

  Expected: both tests PASS.

- [ ] **Step 5: Commit the foundation**

  ```bash
  git add CMakeLists.txt include/hybrid_astar src/planner_config.cpp tests
  git commit -m "feat: add Hybrid A* public foundations"
  ```

### Task 2: Implement `GridMap` and coordinate conversion

**Files:**
- Create: `include/hybrid_astar/grid_map.hpp`
- Create: `src/grid_map.cpp`
- Create: `tests/test_grid_map.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `CellState`, `Point2D`, and `GridIndex` from Task 1.
- Produces: `GridMap(std::size_t,std::size_t,double,double,double,std::vector<CellState>)`, `width()`, `height()`, `resolution()`, `originX()`, `originY()`, `worldMaxX()`, `worldMaxY()`, `isInside(int,int)`, `worldToGrid(double,double) -> std::optional<GridIndex>`, `gridToWorld(int,int) -> std::optional<Point2D>`, `cell(int,int) -> CellState`, and `cells() const`.

- [ ] **Step 1: Write failing map validation and boundary tests**

  Use a `4 x 3`, `0.5 m` map with origin `(-1.0,-2.0)` and assert:

  ```cpp
  CHECK(map.worldToGrid(-1.0, -2.0) == GridIndex{0, 0});
  CHECK(map.worldToGrid(-0.5, -1.5) == GridIndex{1, 1});
  CHECK(!map.worldToGrid(1.0, -1.0).has_value());       // right edge is outside
  CHECK(!map.worldToGrid(-0.5, -0.5).has_value());      // top edge is outside
  CHECK(map.gridToWorld(0, 0) == Point2D{-0.75, -1.75});
  CHECK(!map.gridToWorld(-1, 0).has_value());
  CHECK(map.cell(occupied_x, occupied_y) == CellState::Occupied);
  CHECK_THROWS_AS(GridMap(0, 3, 0.5, 0, 0, {}), std::invalid_argument);
  CHECK_THROWS_AS(GridMap(2, 2, 0.0, 0, 0, cells), std::invalid_argument);
  CHECK_THROWS_AS(GridMap(2, 2, 1.0, 0, 0, wrong_size), std::invalid_argument);
  CHECK_THROWS_AS(GridMap(huge_width, huge_height, 1.0, 0, 0, {}), std::invalid_argument);
  CHECK(!map.worldToGrid(std::numeric_limits<double>::quiet_NaN(), 0).has_value());
  ```

- [ ] **Step 2: Build the map test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_grid_map`

  Expected: FAIL because `GridMap` is not defined.

- [ ] **Step 3: Implement immutable row-major map storage**

  Validate nonzero dimensions, checked `width * height`, finite positive resolution, finite origin, exact data length, and valid `CellState` values. Use `floor((world-origin)/resolution)` and half-open world bounds. `cell()` throws `std::out_of_range` for invalid indices; conversion methods return `std::nullopt`.

- [ ] **Step 4: Run the map tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^grid_map$'`

  Expected: PASS.

- [ ] **Step 5: Commit the map module**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/grid_map.hpp src/grid_map.cpp tests/test_grid_map.cpp
  git commit -m "feat: add occupancy grid map"
  ```

### Task 3: Implement vehicle geometry and sampled bicycle motion

**Files:**
- Create: `include/hybrid_astar/vehicle_model.hpp`
- Create: `include/hybrid_astar/motion_model.hpp`
- Create: `src/vehicle_model.cpp`
- Create: `src/motion_model.cpp`
- Create: `tests/test_motion_model.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `Pose2D`, `Point2D`, `Direction`, angle helpers, and planner sampling limits.
- Produces: `VehicleModel {double wheelbase,width,front_overhang,rear_overhang,max_steering_angle}`, `validateVehicleModel(const VehicleModel&)`, `minimumTurningRadius(const VehicleModel&)`, `localFootprint(const VehicleModel&,double)`, `footprintRadius(const VehicleModel&,double)`, `MotionPrimitive {Direction direction; double steering_angle; double arc_length; std::vector<Pose2D> samples;}`, `propagate(...) -> Pose2D`, and `samplePrimitive(...) -> MotionPrimitive`.

- [ ] **Step 1: Write failing vehicle and motion tests**

  With vehicle `{wheelbase=2.0,width=1.0,front_overhang=0.5,rear_overhang=0.5,max_steering_angle=pi/4}`, assert:

  ```cpp
  CHECK(!validateVehicleModel(vehicle).has_value());
  CHECK(validateVehicleModel(vehicle_with_zero_wheelbase).has_value());
  CHECK(validateVehicleModel(vehicle_with_pi_over_2_steering).has_value());
  CHECK_NEAR(minimumTurningRadius(vehicle), 2.0, 1e-12);
  CHECK_POSE_NEAR(propagate({0,0,0}, Forward, 0, 2, vehicle), {2,0,0}, 1e-12);
  CHECK_POSE_NEAR(propagate({0,0,0}, Reverse, 0, 2, vehicle), {-2,0,0}, 1e-12);
  CHECK_POSE_NEAR(propagate({0,0,0}, Forward, pi/4, pi, vehicle), {2,2,pi/2}, 1e-9);
  CHECK_POSE_NEAR(propagate({0,0,0}, Reverse, pi/4, pi, vehicle), {-2,2,-pi/2}, 1e-9);
  CHECK(samplePrimitive(...).samples.front() == start);
  CHECK(samplePrimitive(...).samples.back() == propagate(...));
  CHECK(curved_primitive.samples.size() > straight_primitive.samples.size());
  CHECK_EACH_CONSECUTIVE_BODY_POINT_DISPLACEMENT_LEQ(primitive, 0.1 + 1e-9);
  ```

- [ ] **Step 2: Build the motion test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_motion_model`

  Expected: FAIL because vehicle and motion APIs are absent.

- [ ] **Step 3: Implement exact straight/circular propagation and conservative sampling**

  `propagate(const Pose2D&, Direction, double steering_angle, double arc_length, const VehicleModel&)` accepts only Forward/Reverse, positive finite arc length, and `abs(steering_angle) <= max_steering_angle`; it uses the source-spec closed-form line/arc equations and normalizes yaw.

  `samplePrimitive(..., double max_body_point_motion, ...)` computes curvature `kappa`, footprint radius `r`, and maximum arc step `max_body_point_motion / (1 + abs(kappa) * r)`. Use `ceil(arc_length / max_arc_step)` equal substeps so samples include both endpoints and every body point displacement respects the configured bound.

- [ ] **Step 4: Run motion and foundation tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(motion_model|types_config)$'`

  Expected: PASS.

- [ ] **Step 5: Commit vehicle and motion modules**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/vehicle_model.hpp include/hybrid_astar/motion_model.hpp src/vehicle_model.cpp src/motion_model.cpp tests/test_motion_model.cpp
  git commit -m "feat: add vehicle and bicycle motion models"
  ```

### Task 4: Implement rectangular body and swept primitive collision checking

**Files:**
- Create: `include/hybrid_astar/collision_checker.hpp`
- Create: `src/collision_checker.cpp`
- Create: `tests/test_collision_checker.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `GridMap`, `VehicleModel`, `MotionPrimitive`, and transformed local footprint corners.
- Produces: `CollisionChecker(const GridMap&,const VehicleModel&,bool,double)`, `isPoseCollision(const Pose2D&)`, and `isPrimitiveCollision(const MotionPrimitive&)`.

- [ ] **Step 1: Write failing pose, contact, policy, boundary, and swept-path tests**

  Build small maps and assert:

  ```cpp
  CHECK(!checker.isPoseCollision(clear_pose));
  CHECK(checker.isPoseCollision(reference_point_free_but_front_corner_overlaps_obstacle));
  CHECK(checker.isPoseCollision(footprint_exactly_touches_obstacle_cell));
  CHECK(checker.isPoseCollision(body_partly_outside_map));
  CHECK(unknown_blocking_checker.isPoseCollision(pose_over_unknown));
  CHECK(!unknown_free_checker.isPoseCollision(pose_over_unknown));
  CHECK(!checker.isPoseCollision(primitive.samples.front()));
  CHECK(!checker.isPoseCollision(primitive.samples.back()));
  CHECK(checker.isPrimitiveCollision(primitive_crossing_thin_middle_obstacle));
  CHECK(clearance_checker.isPoseCollision(pose_that_is_clear_without_margin));
  ```

- [ ] **Step 2: Build the collision test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_collision_checker`

  Expected: FAIL because `CollisionChecker` is absent.

- [ ] **Step 3: Implement oriented-rectangle versus occupied-cell intersection**

  Transform the four rear-axle-relative corners `[-rear_overhang, wheelbase+front_overhang] x [-width/2,width/2]`, expanded by nonnegative safety margin. Reject a pose if the footprint is outside the map. Enumerate cells covered by the world AABB and use a two-dimensional separating-axis test between the oriented vehicle rectangle and each axis-aligned cell box; use inclusive overlap so contact counts as collision. Treat UNKNOWN according to the single constructor policy. Check every primitive sample.

- [ ] **Step 4: Run collision, map, and motion tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(collision_checker|grid_map|motion_model)$'`

  Expected: PASS.

- [ ] **Step 5: Commit collision checking**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/collision_checker.hpp src/collision_checker.cpp tests/test_collision_checker.cpp
  git commit -m "feat: add swept vehicle collision checking"
  ```

### Task 5: Implement state discretization and transition cost

**Files:**
- Create: `include/hybrid_astar/state_discretizer.hpp`
- Create: `include/hybrid_astar/cost_function.hpp`
- Create: `src/state_discretizer.cpp`
- Create: `src/cost_function.cpp`
- Create: `tests/test_state_cost.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `GridMap`, `Pose2D`, `Direction`, `StateKey`, `VehicleModel`, `CostWeights`.
- Produces: `StateDiscretizer(const GridMap&,std::size_t)`, `makeKey(const Pose2D&,Direction,int) -> std::optional<StateKey>`, `StateKeyHash`, and `transitionCost(double,Direction,double,std::optional<Direction>,std::optional<double>,const VehicleModel&,const CostWeights&) -> double`.

- [ ] **Step 1: Write failing state-key and exact-cost tests**

  Assert:

  ```cpp
  CHECK(discretizer.makeKey({0.1,0.1,-kPi}, None, -1)->theta_bin == 0);
  CHECK(discretizer.makeKey({0.1,0.1,kPi}, None, -1)->theta_bin == 0);
  CHECK(discretizer.makeKey(same_pose, Forward, 0) != discretizer.makeKey(same_pose, Reverse, 0));
  CHECK(discretizer.makeKey(same_pose, Forward, 0) != discretizer.makeKey(same_pose, Forward, 1));
  CHECK(!discretizer.makeKey(outside_pose, Forward, 0).has_value());
  CHECK_NEAR(transitionCost(1, Forward, 0, nullopt, nullopt, vehicle, weights), 1.0, 1e-12);
  CHECK_NEAR(transitionCost(1, Reverse, 0, nullopt, nullopt, vehicle, weights), 2.0, 1e-12);
  CHECK_NEAR(transitionCost(1, Forward, max_steer, Reverse, -max_steer, vehicle, weights), 6.3, 1e-12);
  CHECK_THROWS_AS(transitionCost(...negative_weight...), std::invalid_argument);
  ```

  The `6.3` expectation uses the Task 1 defaults: base `1`, full steering `0.1`, gear switch `5`, full normalized steering change `0.2`, and no reverse penalty on the new forward segment.

- [ ] **Step 2: Build the state/cost test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_state_cost`

  Expected: FAIL because discretizer and cost APIs are absent.

- [ ] **Step 3: Implement the five-dimensional key and source-spec cost formula**

  Position bins are map cells; yaw bins shift normalized yaw by `pi`, divide by `2*pi/theta_bins`, and clamp only for floating-point roundoff. Store `direction` and `steering_index` in the key; the start uses `Direction::None` and `-1`.

  Implement exactly `length * [1 + reverse_weight*I(reverse) + steering_weight*(abs(delta)/delta_max)^2] + gear_switch_weight*I(direction changed) + steering_change_weight*abs(delta-prev_delta)/(2*delta_max)`. Skip the last two terms when previous action optionals are empty.

- [ ] **Step 4: Run the state and cost tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^state_cost$'`

  Expected: PASS.

- [ ] **Step 5: Commit state and cost modules**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/state_discretizer.hpp include/hybrid_astar/cost_function.hpp src/state_discretizer.cpp src/cost_function.cpp tests/test_state_cost.cpp
  git commit -m "feat: add search state and motion cost"
  ```

### Task 6: Add the heuristic interface and Euclidean baseline

**Files:**
- Create: `include/hybrid_astar/heuristic.hpp`
- Create: `src/heuristic.cpp`
- Create: `tests/test_heuristic.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `Pose2D` and the goal pose.
- Produces: abstract `Heuristic::estimate(const Pose2D&) const noexcept` and `EuclideanHeuristic(Pose2D)`; the factory is added only when the second implementation exists in Task 9.

- [ ] **Step 1: Write failing Euclidean heuristic tests**

  ```cpp
  CHECK_NEAR(EuclideanHeuristic({3,4,1}).estimate({0,0,-2}), 5.0, 1e-12);
  CHECK_NEAR(EuclideanHeuristic(goal).estimate(goal), 0.0, 1e-12);
  CHECK(std::isfinite(EuclideanHeuristic(goal).estimate(finite_pose)));
  ```

- [ ] **Step 2: Build the heuristic test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_heuristic`

  Expected: FAIL because the heuristic API is absent.

- [ ] **Step 3: Implement the interface and Euclidean estimate**

  Keep the interface independent of search containers. Reject non-finite goal construction with `std::invalid_argument`; the planner prevents non-finite query poses.

- [ ] **Step 4: Run the heuristic test**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^heuristic$'`

  Expected: PASS.

- [ ] **Step 5: Commit the heuristic baseline**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/heuristic.hpp src/heuristic.cpp tests/test_heuristic.cpp
  git commit -m "feat: add Euclidean planning heuristic"
  ```

### Task 7: Build the minimum deterministic Hybrid A* search loop

**Files:**
- Create: `include/hybrid_astar/planner.hpp`
- Create: `src/search_context.hpp`
- Create: `src/path_reconstruction.hpp`
- Create: `src/path_reconstruction.cpp`
- Create: `src/planner.cpp`
- Create: `tests/test_planner.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: all Tasks 1-6 interfaces.
- Produces: `HybridAStarPlanner(PlannerConfig,VehicleModel)`, `plan(const GridMap&,const Pose2D&,const Pose2D&) const -> PlanResult`; internal `SearchNode`, `OpenEntry`, `OpenEntryCompare`, `SearchContext::tryRelax`, `SearchContext::isCurrent`, and `reconstructPath(...)`.

- [ ] **Step 1: Write failing search-context and open-space planner tests**

  Add internal tests proving:

  ```cpp
  CHECK(OpenEntryCompare orders by lower f, then lower h, then lower sequence);
  CHECK(context.tryRelax(key, 10.0, node_a));
  CHECK(!context.tryRelax(key, 12.0, node_b));
  context.markExpanded(key, 10.0);
  CHECK(context.tryRelax(key, 8.0, node_c));            // reopen is allowed
  CHECK(!context.isCurrent(key, 10.0));                 // stale entry is rejected
  ```

  Add public tests on a clear `30 x 20`, `0.5 m` map with the standard test vehicle `{1.0,0.6,0.2,0.2,pi/6}`:

  ```cpp
  CHECK(planner.plan(map, {2,2,0}, {8,2,0}).status == PlanStatus::SUCCESS);
  CHECK_NEAR(result.path.front().x, start.x, 1e-12);
  CHECK_NEAR(result.path.front().y, start.y, 1e-12);
  CHECK_NEAR(result.path.front().yaw, start.yaw, 1e-12);
  CHECK(result.goal_position_error <= config.position_tolerance);
  CHECK(result.goal_yaw_error <= config.yaw_tolerance);
  CHECK_EVERY_SEGMENT_MATCHES_BICYCLE_PROPAGATION(result.path, vehicle);
  const auto repeated = planner.plan(map, start, goal);
  CHECK(repeated.path == result.path);
  CHECK(repeated.expanded_nodes == result.expanded_nodes);
  ```

- [ ] **Step 2: Build the planner test to verify it fails**

  Run: `cmake --build --preset ubuntu-debug --target test_planner`

  Expected: FAIL because planner/search internals do not exist.

- [ ] **Step 3: Implement search initialization, expansion, relaxation, and basic reconstruction**

  Use a per-call `SearchContext` containing a `std::vector<SearchNode>` node pool, `std::priority_queue<OpenEntry,...>`, `std::unordered_map<StateKey,double,StateKeyHash> best_g`, expanded costs, and monotonic insertion sequence. A node stores continuous pose, key, `g`, `h`, parent index, arrival direction, arrival steering index, steering angle, and primitive arc length.

  For each pop, skip if its `g` no longer equals `best_g[key]`. Goal-test the continuous pose. Expand steering fractions in stored vector order and, within each steering, Forward then Reverse (document this fixed order); sample the primitive, reject collisions, compute transition cost, discretize with the arrival action, and relax only a strictly lower `g` using a `1e-12` comparison tolerance. Reopening a previously expanded key is permitted.

  Reconstruct by following parent indices, reversing commands, and resampling each primitive with the same motion model. Deduplicate shared primitive endpoints. Set each path point's direction/steering to the segment leaving it; set the final point to `Direction::None`, steering `0`.

- [ ] **Step 4: Run the minimum search and module suite**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(planner|collision_checker|state_cost|heuristic)$'`

  Expected: PASS, including repeatability checks.

- [ ] **Step 5: Commit the first end-to-end planner**

  ```bash
  git add CMakeLists.txt include/hybrid_astar/planner.hpp src/search_context.hpp src/path_reconstruction.hpp src/path_reconstruction.cpp src/planner.cpp tests/test_planner.cpp
  git commit -m "feat: add deterministic Hybrid A* search"
  ```

### Task 8: Complete input failures, resource limits, path statistics, and result semantics

**Files:**
- Modify: `src/planner.cpp`
- Modify: `src/path_reconstruction.cpp`
- Modify: `tests/test_planner.cpp`

**Interfaces:**
- Consumes: Task 7 planner API without changing its public signature.
- Produces: all specified `PlanStatus` branches and complete `PlanResult` statistics.

- [ ] **Step 1: Add failing status, resource, and statistics tests**

  ```cpp
  CHECK(plan(nan_start, goal).status == PlanStatus::INVALID_INPUT);
  CHECK(planner_with_invalid_vehicle.plan(...).status == PlanStatus::INVALID_INPUT);
  CHECK(planner_with_invalid_config.plan(...).status == PlanStatus::INVALID_INPUT);
  CHECK(plan(start_in_collision, goal).status == PlanStatus::START_IN_COLLISION);
  CHECK(plan(start, goal_in_collision).status == PlanStatus::GOAL_IN_COLLISION);
  CHECK(plan(start_equal_goal).path.size() == 1);
  CHECK(plan(sealed_goal).status == PlanStatus::NO_PATH_FOUND);
  CHECK(config_with_max_expansions_1_result.status == PlanStatus::MAX_EXPANSIONS_REACHED);
  CHECK(config_with_1ns_limit_result.status == PlanStatus::TIMEOUT);
  CHECK(invalid_input_result.expanded_nodes == 0);
  CHECK(timeout_result.expanded_nodes == 0);
  CHECK(max_expansion_result.expanded_nodes == 1);
  CHECK(no_path_result.expanded_nodes > 0);
  CHECK_NEAR(success.path_length, sum_of_segment_lengths, 1e-9);
  CHECK_NEAR(success.reverse_distance, sum_of_reverse_segments, 1e-9);
  CHECK(success.gear_switch_count == counted_direction_changes);
  CHECK(success.planning_time_ms >= 0.0);
  ```

- [ ] **Step 2: Run the planner test to verify new cases fail**

  Run: `cmake --build --preset ubuntu-debug --target test_planner && ctest --preset ubuntu-debug -R '^planner$'`

  Expected: FAIL on one or more unimplemented status/statistic assertions.

- [ ] **Step 3: Implement validation order, steady-clock budget, and complete statistics**

  Validate finite poses, vehicle, config, start bounds/collision, then goal bounds/collision before allocating search containers. Check `std::chrono::steady_clock` before each expansion; a `1 ns` positive limit must deterministically time out before the first expansion because the timer starts before validation. Check max expansions before expanding the next node. When Open List exhausts, return `NO_PATH_FOUND`.

  Always fill elapsed time and expanded nodes after search begins. On success derive path length, reverse distance, gear changes, and terminal errors from the reconstructed path. On failure use an empty path, zero path-derived metrics, and a nonempty stable message explaining the status. Place a narrow `try`/`catch (const std::exception&)` around internal search allocation/execution after input validation; translate unexpected internal exceptions to `PlanStatus::INTERNAL_ERROR` without catching programmer validation branches that already have a specific status. Document this branch as fault-only because the public API provides no fault injection hook.

- [ ] **Step 4: Run all C++ tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug`

  Expected: all current tests PASS.

- [ ] **Step 5: Commit planner hardening**

  ```bash
  git add src/planner.cpp src/path_reconstruction.cpp tests/test_planner.cpp
  git commit -m "feat: complete planner status and statistics"
  ```

### Task 9: Add the optional obstacle-aware two-dimensional heuristic

**Files:**
- Modify: `include/hybrid_astar/heuristic.hpp`
- Modify: `src/heuristic.cpp`
- Modify: `src/planner.cpp`
- Modify: `tests/test_heuristic.cpp`
- Modify: `tests/test_planner.cpp`

**Interfaces:**
- Consumes: `GridMap`, goal pose, unknown policy, and `HeuristicType`.
- Produces: `ObstacleAwareHeuristic(const GridMap&,Pose2D,bool)`, `estimate`, and `makeHeuristic(HeuristicType,const GridMap&,Pose2D,bool)`.

- [ ] **Step 1: Write failing Dijkstra field and planner-selection tests**

  ```cpp
  CHECK_NEAR(obstacle_heuristic.estimate(goal), 0.0, 1e-12);
  CHECK(obstacle_heuristic.estimate(start_behind_wall_with_gap) > euclidean.estimate(start_behind_wall_with_gap));
  CHECK_NEAR(obstacle_heuristic.estimate(cell_unreachable_in_2d), euclidean.estimate(cell_unreachable_in_2d), 1e-12);
  CHECK(unknown_blocking_field != unknown_free_field);
  CHECK(obstacle_mode_result.status == PlanStatus::SUCCESS);
  CHECK(obstacle_mode_result.expanded_nodes <= euclidean_mode_result.expanded_nodes_on_fixed_wall_map);
  ```

- [ ] **Step 2: Run the heuristic tests to verify they fail**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(heuristic|planner)$'`

  Expected: FAIL because obstacle-aware construction/selection is absent.

- [ ] **Step 3: Implement reverse eight-connected Dijkstra and factory selection**

  Build a target-rooted grid distance field with orthogonal edge cost `resolution` and diagonal cost `resolution*sqrt(2)`. Block OCCUPIED and conditionally UNKNOWN cells; allow a diagonal only when both adjacent orthogonal cells are traversable so the field cannot cut an occupied corner. `estimate()` returns the grid field value for finite reachable cells and Euclidean distance otherwise. The planner creates the selected heuristic per `plan()` call.

  In `docs/algorithm_notes.md` later, explicitly state that this discrete obstacle-aware estimate is a practical guide and is not claimed to be admissible for continuous Hybrid A*; V1.0 does not claim graph or continuous-space optimality.

- [ ] **Step 4: Run heuristic and planner regression tests**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^(heuristic|planner)$'`

  Expected: PASS.

- [ ] **Step 5: Commit obstacle-aware guidance**

  ```bash
  git add include/hybrid_astar/heuristic.hpp src/heuristic.cpp src/planner.cpp tests/test_heuristic.cpp tests/test_planner.cpp
  git commit -m "feat: add obstacle-aware heuristic"
  ```

### Task 10: Add the five acceptance scenarios and independent path validation

**Files:**
- Create: `tests/scenario_test_utils.hpp`
- Create: `tests/test_scenarios.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: only the public library API for planning; uses collision/motion APIs independently to validate returned paths.
- Produces: reusable map builders and five deterministic acceptance scenarios.

- [ ] **Step 1: Write the five failing/initially unregistered scenario tests**

  Use resolution `0.5 m`, origin `(0,0)`, primitive length `0.5 m`, `theta_bins=36`, steering fractions `{-1,-0.5,0,0.5,1}`, `max_expansions=500000`, `max_planning_time=30 s`, the standard test vehicle `{wheelbase=1.0,width=0.6,front_overhang=0.2,rear_overhang=0.2,max_steering=pi/6}`, and these exact cell-indexed maps (all maps have a one-cell OCCUPIED outer border and are FREE elsewhere unless stated):

  - A, open space: `30 x 20`; start `(2.0,2.0,0)`, goal `(10.0,2.0,0)`.
  - B, obstacle bypass: `30 x 24`; occupy `x=15, y=1..22` except gap `y=16..20`; start `(2.0,3.0,0)`, goal `(12.0,3.0,0)`.
  - C, reverse required: `24 x 5`; its bordered interior is a `1.5 m` corridor; start `(8.0,1.25,0)`, goal `(3.0,1.25,0)`.
  - D, narrow passage: `30 x 20`; occupy `x=15, y=1..18`, first leaving gap `y=9..11` and then, in a second map, leaving only `y=10`; start `(3.0,5.25,0)`, goal `(12.0,5.25,0)`.
  - E, unreachable goal: `30 x 30`; add an OCCUPIED square-ring perimeter spanning `x=17..25, y=17..25`; start `(2.0,2.0,0)`, goal at cell `(21,21)` center `(10.75,10.75,0)`.

  ```cpp
  CHECK(open_space.status == PlanStatus::SUCCESS);
  CHECK_PATH_KINEMATIC_AND_COLLISION_VALID(open_space);

  CHECK(wall_with_offset_gap.status == PlanStatus::SUCCESS);
  CHECK(path_crosses_only_the_gap);
  CHECK_PATH_KINEMATIC_AND_COLLISION_VALID(wall_with_offset_gap);

  CHECK(narrow_corridor_goal_behind_start.status == PlanStatus::SUCCESS);
  CHECK(narrow_corridor_goal_behind_start.reverse_distance > 0.0);
  CHECK_PATH_KINEMATIC_AND_COLLISION_VALID(narrow_corridor_goal_behind_start);

  CHECK(wide_passage.status == PlanStatus::SUCCESS);
  CHECK(too_narrow_passage.status == PlanStatus::NO_PATH_FOUND);

  CHECK(sealed_goal.status == PlanStatus::NO_PATH_FOUND);
  CHECK(sealed_goal.path.empty());
  ```

  Every successful scenario also asserts position/yaw tolerances, finite statistics, and a second independent collision pass over all returned path points and segments.

- [ ] **Step 2: Build/run the scenario target to establish the baseline**

  Run: `cmake --build --preset ubuntu-debug --target test_scenarios && ctest --preset ubuntu-debug -R '^scenarios$'`

  Expected: FAIL until the fixed maps/configurations and any exposed integration defects are resolved.

- [ ] **Step 3: Implement scenario fixtures and fix only demonstrated integration defects**

  `scenario_test_utils.hpp` creates the exact bordered maps, walls with cell-indexed gaps, corridor, and sealed square ring listed above. For each adjacent returned `PathPoint`, compute traveled distance from `accumulated_length`, propagate the first point using its `direction` and `steering_angle`, and compare the resulting pose to the next point; independently check every pose with `CollisionChecker`. Do not weaken collision assertions or enlarge tolerances to hide failures. If a core fix is needed, first add the smallest reproducing unit test to the owning module, fix it there, then rerun the scenario.

- [ ] **Step 4: Run the complete C++ suite twice for repeatability**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug && ctest --preset ubuntu-debug`

  Expected: all tests PASS twice with identical path/statistic assertions.

- [ ] **Step 5: Commit acceptance scenarios**

  ```bash
  git add CMakeLists.txt tests/scenario_test_utils.hpp tests/test_scenarios.cpp
  git commit -m "test: add Hybrid A* acceptance scenarios"
  ```

### Task 11: Turn `basic_demo` into a reproducible planner demo and exporter

**Files:**
- Create: `examples/demo_io.hpp`
- Create: `examples/maps/README.md`
- Modify: `examples/basic_demo.cpp`
- Modify: `CMakeLists.txt`
- Create: `tests/test_demo_output.cmake`

**Interfaces:**
- Consumes: public planner API and the obstacle-bypass scenario conventions.
- Produces: CLI `basic_demo [--output-dir DIR] [--heuristic euclidean|obstacle]` and files `map.csv`, `path.csv`, `summary.txt`.

- [ ] **Step 1: Add a failing CTest script for the demo contract**

  The script runs the demo in a build-local temporary output directory and asserts exit code `0`, then checks:

  ```text
  map.csv: metadata header plus exactly height rows of width integer cells
  path.csv: header x,y,yaw,direction,steering_angle,accumulated_length plus at least two rows
  summary.txt: status=SUCCESS and fields for all PlanResult statistics and all effective parameters
  ```

- [ ] **Step 2: Run the demo contract to verify it fails**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug -R '^demo_output$'`

  Expected: FAIL because the smoke demo does not accept arguments or export results.

- [ ] **Step 3: Implement the demo using public interfaces only**

  Build one fixed wall-with-gap scenario, select the heuristic from CLI, create the output directory via `std::filesystem`, call `plan`, print a concise summary, and write the three documented files. Return `0` only for successful planning; return `2` for CLI errors and `1` for planning/export failure. Keep serialization helpers in `examples/demo_io.hpp`; do not expose search internals.

- [ ] **Step 4: Run demo and full CTest suite**

  Run: `cmake --build --preset ubuntu-debug && ctest --preset ubuntu-debug`

  Expected: PASS, including `basic_demo_runs` updated to invoke the real planner and `demo_output`.

- [ ] **Step 5: Commit the reproducible demo**

  ```bash
  git add CMakeLists.txt examples tests/test_demo_output.cmake
  git commit -m "feat: add reproducible Hybrid A* demo"
  ```

### Task 12: Add Python/Matplotlib visualization with parser tests

**Files:**
- Create: `tools/visualize.py`
- Create: `tools/test_visualize.py`
- Create: `requirements-visualization.txt`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: Task 11 `map.csv`, `path.csv`, and `summary.txt` schema.
- Produces: `python3 tools/visualize.py --map FILE --path FILE [--output PNG] [--show-footprints]`.

- [ ] **Step 1: Write failing standard-library parser and CLI tests**

  Use `unittest` and temporary fixtures to assert:

  ```python
  self.assertEqual(load_map(...).shape, (height, width))
  self.assertEqual(load_path(...)[0].direction, 1)
  self.assertRaises(ValueError, load_map, ragged_map)
  self.assertRaises(ValueError, load_path, missing_required_column)
  self.assertEqual(main(["--help"]), 0)
  ```

  Parser tests must not import Matplotlib; plotting imports are lazy so core CTest remains runnable before visualization dependencies are installed.

- [ ] **Step 2: Run the Python test to verify it fails**

  Run: `python3 -m unittest tools/test_visualize.py -v`

  Expected: FAIL because `tools.visualize` does not exist.

- [ ] **Step 3: Implement parsing, direction styling, headings, and optional footprints**

  Plot FREE/OCCUPIED/UNKNOWN distinctly, use different colors/line styles for forward and reverse contiguous segments, draw start/goal and sampled heading arrows, and optionally draw the configured rectangular body. Support headless PNG output with the `Agg` backend. On missing Matplotlib, print the exact install command `python3 -m pip install -r requirements-visualization.txt` and exit nonzero without affecting parser tests.

  Pin only the supported floor in `requirements-visualization.txt`: `matplotlib>=3.8`; record the actually verified version later in the test report.

- [ ] **Step 4: Run parser tests, then a real headless render when Matplotlib is available**

  Run: `python3 -m unittest tools/test_visualize.py -v`

  Expected: PASS.

  Run after installing the optional dependency: `./build/ubuntu-debug/basic_demo --output-dir build/demo-output && python3 tools/visualize.py --map build/demo-output/map.csv --path build/demo-output/path.csv --output build/demo-output/plan.png`

  Expected: exit `0` and a nonempty `build/demo-output/plan.png`. The current environment has Python 3.12.3 but does not yet have Matplotlib, so dependency installation is an explicit execution-time prerequisite for this second check.

- [ ] **Step 5: Commit visualization support**

  ```bash
  git add CMakeLists.txt tools requirements-visualization.txt
  git commit -m "feat: add path visualization tool"
  ```

### Task 13: Complete repository documentation, configuration baseline, and V1.0 verification

**Files:**
- Create: `config/default_config.example`
- Create: `docs/requirements_architecture.md`
- Create: `docs/algorithm_notes.md`
- Create: `docs/test_report.md`
- Modify: `README.md`

**Interfaces:**
- Consumes: final public API, test names, demo CLI/output schema, verified compiler/tool versions, and measured scenario results.
- Produces: a reproducible handoff and a checked V1.0 acceptance matrix.

- [ ] **Step 1: Draft documentation directly from verified commands and outputs**

  `README.md` must include prerequisites, configure/build/test commands, a minimal C++ API example, demo commands, visualization setup, output locations, module overview, and explicit non-goals. `docs/requirements_architecture.md` records the source document name/version and links the in-repo design summary. `docs/algorithm_notes.md` records equations, state key, collision method, deterministic tie-breaking, reopen behavior, heuristic guarantees, and limitations. `default_config.example` mirrors every `PlannerConfig` field and labels values as an initial experimental baseline, not a parser input.

- [ ] **Step 2: Run and capture the clean verification baseline**

  Run:

  ```bash
  cmake --preset ubuntu-debug
  cmake --build --preset ubuntu-debug
  ctest --preset ubuntu-debug
  ./build/ubuntu-debug/basic_demo --output-dir build/demo-output --heuristic obstacle
  python3 -m unittest tools/test_visualize.py -v
  python3 tools/visualize.py --map build/demo-output/map.csv --path build/demo-output/path.csv --output build/demo-output/plan.png
  ```

  Expected: every command exits `0`; CTest reports zero failures; Demo reports `SUCCESS`; PNG is nonempty.

- [ ] **Step 3: Write `docs/test_report.md` using actual, not estimated, results**

  Record GCC, CMake, Python and Matplotlib versions; git commit; full effective vehicle/config parameters; for each of scenarios A-E record status, planning time, path length, expanded nodes, reverse distance, gear changes, terminal errors, and independent collision-validity result. Add the source document's 16-item V1.0 checklist and mark an item complete only when linked evidence exists.

- [ ] **Step 4: Perform a fresh-build and public-header consumer check**

  Configure a new directory without deleting the existing build:

  `cmake -S . -B build/v1-verification -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && cmake --build build/v1-verification && ctest --test-dir build/v1-verification --output-on-failure`

  Expected: clean Release build and all tests PASS. Also compile the README's minimal example against the produced library as a CTest or CMake check so undocumented transitive includes cannot hide a broken public API.

- [ ] **Step 5: Commit the V1.0 documentation and evidence**

  ```bash
  git add README.md config docs
  git commit -m "docs: complete Hybrid A* V1.0 handoff"
  ```

## Final Verification Gate

Before claiming V1.0 complete:

- [ ] Run Debug CTest twice and the clean Release verification once.
- [ ] Run the five scenario tests with both Euclidean and obstacle-aware heuristic modes where applicable.
- [ ] Confirm all successful paths pass independent kinematic and swept-collision validation.
- [ ] Confirm all eight `PlanStatus` values are either directly tested or documented as unreachable under validated construction; `INTERNAL_ERROR` must be returned only from a narrow top-level exception boundary with a stable message.
- [ ] Confirm repeated plans have identical poses, directions, steering values, expanded-node counts, reverse distance and gear switches.
- [ ] Confirm Demo artifacts can be generated from a clean checkout and visualized headlessly.
- [ ] Compare `docs/test_report.md` with every checkbox in source section 11.5; leave the release incomplete if any evidence is missing.

## Explicitly Deferred Work

- Reeds-Shepp distance and analytic connection.
- Path smoothing and post-smoothing feasibility validation.
- ROS 2 message adapters, planning node, RViz, controller, and Gazebo simulation.
- MLP or other learned heuristics.
- Dynamic obstacle handling and replanning.
