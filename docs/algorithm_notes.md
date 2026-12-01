# Hybrid A* V1.0 算法说明

## 坐标与运动模型

地图原点 `(ox, oy)` 为左下角栅格边界，分辨率为 `r`。每个轴按半开区间分格，公开边界为一次舍入的 `fma(i, r, origin)`。世界坐标落在边界时归入右侧或上侧，等于地图上界时越界。对这些边界二分查找可避免直接计算 `floor((x−origin)/r)` 时消减或除法舍入造成的错格。例如当 `r=2^60`、原点为 `−4r` 时，第 4 列始于 0，故 `x=−0.23` 属于第 3 列。反向转换返回单元格中心。车辆位姿 `(x,y,θ)` 以其后轴中心为参考，航向归一化至 `[−π, π)`。

设轴距为 $L$、转向角为 $\delta$、原语弧长为 $\ell > 0$、方向符号为 $d\in\{1,-1\}$。每个转向角由配置中的转向比例乘最大转向角得到。运动学自行车模型的曲率 $\kappa=\tan(\delta)/L$，有符号弧长 $s=d\ell$。用弦长形式积分恒曲率弧，令 $u=\kappa s/2$、$c=s\operatorname{sinc}(u)$，其中 $\operatorname{sinc}(u)=\sin(u)/u$ 且 $\operatorname{sinc}(0)=1$。

$$
x'=x+c\cos(\theta+u),\qquad
y'=y+c\sin(\theta+u),\qquad
\theta'=\operatorname{wrap}(\theta+2u).
$$

直行时 $\kappa=0$。倒车以负弧长积分，最小转弯半径为 $L/\tan(\delta_{\max})$。[运动模型实现](../src/motion_model.cpp)

## 车身碰撞与原语采样

<!-- [Antigravity handoff]: Added compensated outward footprint extent (C1) and canonical yaw normalization (I1) notes for Codex's b2ec0e5 fix. -->
局部车身矩形的纵向范围从负的后悬长到轴距加前悬长，横向范围为半车宽对称区间。`wheelbase + front_overhang`、`rear_overhang` 和半车宽各自加上 `safety_margin` 时先在补偿扩展精度下求和并向外取整，避免 `double` 舍入缩小车身。碰撞接口先用 `normalizeAngle` 规范化输入航向角，再按位姿旋转和平移。先检查车身是否全部在地图内，再用世界轴上的包围盒找候选栅格，并在车身纵、横两轴上做分离轴测试。闭区间重叠计入碰撞，因此车身接触障碍的边或角即被拒绝。占用栅格始终阻塞，未知栅格由 `unknown_is_obstacle` 控制。

碰撞查询以当前位姿或原语起点为坐标锚点。内部栅格线的区间同时包住公开边界和用地图参数精确计算的边界。乘积的 FMA 残差与逐次加法的舍入残差一直保留到减去锚点之后，再向外取整。候选格二分查找和矩形投影使用同一组区间，阻塞格使用下边界的最小值和上边界的最大值。在这段舍入差内的净空可能按接触处理。有限的地图上界遵从公开值；若该值上溢，则用精确计算的地图范围检查车身。[栅格坐标实现](../src/grid_coordinates.hpp)

<!-- [Antigravity handoff]: Added outgoing propagate replay verification (I4) and UnrepresentableMotion candidate-skipping (I3) notes for Codex's b2ec0e5 fix. -->
膨胀矩形最远角点离后轴中心的距离为 $\rho$。规划和重建共用位移上限 $b=\min(\text{max_body_point_motion},r)$，其中 $r$ 为地图分辨率。每单位弧长的车身点位移至多为 $1+|\kappa|\rho$。等长区间数至少为 $\lceil\ell(1+|\kappa|\rho)/b\rceil$，向上取到至少为 2 的偶数，使采样包含起点、半程和终点。实现复核相邻采样点未退化为重复坐标、可经公开 `propagate` 在 `1e-12`（米/弧度）容差内重放对应弧段，以及返回位姿与角点的位移界；舍入导致越限时在两半各增加一个区间。单个动作若因坐标溢出或精度不足无法表示，则抛出 `std::range_error`（内部为 `UnrepresentableMotion`），规划器将其视为不可用候选动作跳过而不中止搜索。[采样实现](../src/motion_model.cpp)

对相邻采样点间弧长为 $h$ 的每一段，在该段起点车身坐标系中取包住两端车身的矩形。直行时该矩形就是扫掠区域。转弯时，车身上任一点相对弧长的二阶导数模长至多为 $M=|\kappa|(1+|\kappa|\rho)$，所以该点与两端线性插值的距离至多为 $Mh^2/8$。矩形四边按这一上界向外扩展，再计入数值余量及公开采样位姿相对理想圆弧的偏差。只有当整个包围矩形处于地图内且与阻塞栅格分离时，才接受该段。曲线段若仍有重叠则检查中点并二分；深度达到 20 或车身位移上界降到 $10^{-6}\min(r,\rho)$ 时，剩余重叠按碰撞处理。细分和大范围栅格查询均检查规划时限。[碰撞检查实现](../src/collision_checker.cpp)

## 搜索、代价与重建

状态键为 `(x_index, y_index, theta_bin, previous_direction, previous_steering_index)`。位置按地图栅格离散，航向等分为 `theta_bins` 个左闭右开区间。起点动作历史用 `(None, -1)`。两个位置和航向箱相同的节点可因到达动作不同而具有不同后续代价，因此动作历史参与键的比较。

设 $v=\delta/\delta_{\max}$。具备上一动作时，用 $I_{\rm gear}$ 标记方向改变，并用 $v_p$ 表示上一转向。每一步累加下列转移代价。起始动作无历史，其换挡和转向变化项均省略。

$$
\Delta g = \ell\bigl(1 + w_{\rm rev}I_{d=-1} + w_{\rm steer}v^2\bigr)
         + w_{\rm gear}I_{\rm gear} + w_{\rm change}|v-v_p|/2 .
$$

优先队列按 $(f=g+h,h,\text{插入序号})$ 升序取出。按配置顺序枚举转向，每个转向先前进后倒车。同键候选必须比当前最优 $g$ 低超过 `1e-12` 才更新并入队。出队时跳过已被更优代价替换的条目。若状态已扩展，改善的 $g$ 仍可重新扩展该状态。搜索在到达位置圆盘内且最短航向差满足容差时重建路径，也可因耗尽队列、达到节点上限或超时结束。

搜索内部在 `long double` 精度下计算转移代价、累积代价和优先级。加法超过该类型的表示上限时饱和到最大有限值，继续按启发值和插入顺序处理平局。公开的 `transitionCost` 仍返回 `double`，超出其范围时抛出 `std::overflow_error`。

<!-- [Antigravity handoff]: Added finite/increasing accumulated_length, outgoing arc replay, and UnrepresentablePath -> INTERNAL_ERROR notes (I2, I4) for Codex's b2ec0e5 fix. -->
重建沿父索引取回运动原语并重新采样。每个点的方向与转向作用于到下一点的弧段，末点记录 `None`、零转向。重建过程中会检查累积弧长 `accumulated_length` 保持有限且严格递增，并用公开 `propagate` 重放每段导出弧段以重新核验位移上限与扫掠碰撞边界；若重建路径长度不可表示或倒车距离非有限，则返回空路径与 `INTERNAL_ERROR`。统计用弧长累积计算长度及倒车距离，从相邻行驶弧段计数换挡，并记录扩展数、耗时及终点位置和航向误差。输入及两端碰撞检查通过后，起点已满足目标容差即返回。其余搜索在距离场构建、原语采样及重建中分批检查时限，并在接受成功前再次检查。[状态离散化](../src/state_discretizer.cpp) · [代价函数](../src/cost_function.cpp) · [搜索上下文](../src/search_context.hpp) · [规划器](../src/planner.cpp) · [路径重建](../src/path_reconstruction.cpp)

## 启发式保证与限制

- 欧氏模式使用当前位置到目标点的平面直线距离，忽略航向，必要时饱和到最大有限 `double`。直线距离是到确切目标点的弧长下界。目标位置容差为 $\tau$ 时，到目标圆盘的对应下界是 $\max(0,h-\tau)$，当前优先队列使用未经修正的 $h$。
- 障碍模式在目标栅格上反向建立八邻域 Dijkstra 距离场，直边代价为分辨率，斜边代价为分辨率乘 $\sqrt{2}$。斜向移动要求两侧相邻的直向格也可通行。距离场在其离散图上给出最短距离，作为车辆搜索的排序估计。越界、阻塞或不可达的查询回退到欧氏距离。网格近似、目标容差及格内位置均影响其连续问题下界性质，因此该模式无连续空间可采纳性保证。
- 障碍模式可提前判定分离的栅格连通域。起点满足终点容差时仍允许立即成功。起点所在单元格与目标单元格断开时，仅在所有未连通的可通行格均与目标容差圆盘分离的情况下提前结束。判断包含格边界并保守处理浮点舍入。[启发式实现](../src/heuristic.cpp)

有限的转向、航向箱、原语长度和搜索预算限制搜索的完备性。离散键合并格内不同位姿，启发式用于排序，因此 V1.0 无连续空间全局最优性保证。连续扫掠检查会保守拒绝在细分和数值精度范围内无法可靠分离的极小净空路径。贴近障碍的曲线段需要更多几何查询。[验证场景中的独立扫掠复核](test_report.md#综合场景)
