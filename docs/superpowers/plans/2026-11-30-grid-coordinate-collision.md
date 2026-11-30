# Canonical Grid-Coordinate Collision Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make public grid lookup, static footprint collision, and continuous swept collision share one conservative map-local boundary representation with no floating-point gaps.

**Architecture:** Introduce a private grid-coordinate helper that constructs compensated, anchor-relative boundary intervals from `GridMap` metadata. Refactor map lookup and both collision paths to consume that helper, widening representational disagreement outward rather than selecting one incompatible world-edge formula.

**Tech Stack:** C++17, GCC 13, CMake/CTest, standard library only

**Spec:** `docs/superpowers/specs/2026-11-30-grid-coordinate-collision-design.md`

## Global Constraints

- Preserve the public `GridMap`, planner, vehicle, and result interfaces unless a private implementation hook is strictly required.
- Core library remains C++17 and standard-library-only.
- Lower map boundaries and occupied-cell contact are inclusive; published upper map boundaries are exclusive.
- UNKNOWN and out-of-map behavior must remain controlled by the existing collision policy.
- Continuous sweep remains deadline-checkpoint-aware and conservative at numeric/subdivision limits.
- Do not alter successful scenario paths or search statistics without updating measured evidence.

## Review Focus

- Shifted decimal grids where `origin + index * resolution`, FMA, and public lookup disagree.
- Huge finite origins/resolutions whose cancellation reveals low product bits.
- Negative origins, both axes, adjacent representable boundary values, and overflowed published upper bounds.
- Candidate-cell selection and SAT using identical outward boundary intervals.
- Nearby clear controls proving the conservative model does not reject all motion.

---

### Task 1: Centralize grid-coordinate collision geometry

**Files:**
- Create: `src/grid_coordinates.hpp` (or an equivalently focused private header)
- Modify: `src/grid_map.cpp`
- Modify: `src/collision_checker.cpp`
- Modify: `tests/test_grid_map.cpp`
- Modify: `tests/test_collision_checker.cpp`
- Modify: `tests/test_planner.cpp` only if the public planner regression is not already sufficient
- Modify: `docs/algorithm_notes.md` and `docs/test_report.md` only when behavior/evidence changes

**Interfaces:**
- Consumes: binary64 map origin, resolution, size, published maximum, query anchor, and existing checkpoint/collision policy.
- Produces: canonical anchor-relative axis boundary intervals, containing-cell classification, and conservative intersecting-cell ranges shared by map and collision code.

- [ ] **Step 1: Add the failing shifted-decimal regression**

  Add the exact `resolution=0.19`, `origin_x=-2.57`, boundary `x=1024`, occupied-cell contact case and a nearby clear control. Assert both static pose and primitive/planner collision behavior. Run focused CTest and record RED on `650d1e1`.

- [ ] **Step 2: Add boundary-consistency regressions**

  Cover the existing `-256` cancellation fixture, `10 * 0.1`, negative origins, both axes, adjacent representable values, and an overflowing upper bound. Expectations must be literal or derived from the public cell convention, not from the new helper.

- [ ] **Step 3: Implement the canonical private coordinate helper**

  Use compensated binary64 sum/product data to build anchor-relative outward intervals. Keep exact/public alternatives as an interval; never discard one merely because another formula is finite. Provide the one containing-cell/range path used by both `GridMap` and collision geometry.

- [ ] **Step 4: Refactor static and swept collision to the shared helper**

  Candidate lookup and rectangle/SAT edges must use the same intervals. Preserve continuous-sweep curvature bounds, recursive conservative termination, safety margin, UNKNOWN/out-of-map policy, and deadline checkpoints.

- [ ] **Step 5: Run focused GREEN and mutation probes**

  Run `grid_map`, `collision_checker`, `motion_model`, and `planner`. Re-run the ordinary diagonal, shifted-decimal, `-256`, curved forward/reverse, margin, UNKNOWN, and boundary controls. Demonstrate that replacing the helper with either legacy single formula reproduces a failure.

- [ ] **Step 6: Run the complete release gate**

  Configure/build; run Debug CTest twice; run `test_scenarios --audit`; run a fresh Release build/CTest; run obstacle and Euclidean demos, README consumer, and headless visualization if evidence files change. Compare successful paths/statistics against `650d1e1`.

- [ ] **Step 7: Document, self-review, and commit**

  Update algorithm/test evidence only with measured results, run `git diff --check`, ensure the worktree contains no generated artifacts, and commit the architecture correction with its tests and approved design/plan.
