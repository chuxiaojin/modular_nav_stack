# Canonical Grid-Coordinate Collision Design

## Intent

Eliminate collision false negatives caused by reconstructing the same grid line with different floating-point expressions in `GridMap`, static footprint checks, and continuous primitive sweeps. The accepted V1.0 rule remains conservative: contact, UNKNOWN-as-blocked, and leaving the map are collisions; a tiny false-positive band caused by representational uncertainty is acceptable, but a gap between two representations is not.

## Scope

This change owns only map-coordinate arithmetic used by grid lookup and collision geometry. It does not change Hybrid A* expansion, heuristics, cost policy, path reconstruction, vehicle shape, or the existing continuous-sweep motion bound.

## Approaches Considered

1. **Add another special case to `GridAxis::edge`.** Smallest diff, but three successive fixes showed that one rounding regime can be repaired while another develops a gap. Rejected.
2. **Choose one world-coordinate formula as the exact boundary.** Long-double FMA preserves large cancellation residuals, while public double operations intentionally define decimal contact differently. No single value matches every supported public operation. Rejected.
3. **Canonical conservative map-local boundary intervals.** Chosen. A shared internal component represents each axis boundary relative to a nearby query anchor and encloses every supported public/exact representation. Candidate-cell lookup and SAT use the same interval, so rounding differences can widen a blocked cell but cannot create a collision-free gap.

## Design

- Add one internal grid-coordinate component under `src/`, used by both `grid_map.cpp` and `collision_checker.cpp`. No new public dependency or runtime library is introduced.
- Use compensated sum/product primitives (`TwoSum`/FMA residuals or an equivalent exact expansion for binary64 inputs) before converting to an anchor-relative `long double` interval.
- An interior boundary interval must enclose:
  - the exact mathematical sum of the stored binary64 origin and `index * resolution`;
  - the published fused/rounded boundary used by map bounds and centers;
  - the transition implied by public `worldToGrid` classification for representable coordinates.
- The lower map edge remains inclusive and the published upper edge remains exclusive. If the published upper edge overflows, retain the existing finite-coordinate fallback semantics.
- Candidate-cell range selection and cell rectangles must consume the same intervals. Static pose collision and continuous swept collision therefore cannot disagree merely because one reconstructed a boundary differently.
- Perform geometry in an anchor-relative frame. Large origins must cancel before small vehicle motion is subtracted, and the compensation residual must remain separate until the final comparison.
- Where two valid representations disagree, expand the occupied/out-of-map region outward. This can conservatively reject clearance inside the uncertainty band; it must never shrink a blocked cell.

## Tests

- Preserve the ordinary diagonal wall/opening, curved forward/reverse, safety-margin, UNKNOWN, map-boundary, and power-of-two large-origin cases.
- Add the shifted-decimal contact case (`resolution=0.19`, `origin=-2.57`, public boundary `x=1024`) with a clear control.
- Preserve the non-power-of-two cancellation case (`0x1.0000000000001p60`, true local edge `-256`) with its clear control.
- Add agreement checks around negative origins, decimal resolutions, overflowing upper bounds, and adjacent representable values on both sides of a boundary.
- Mutation target: replacing the canonical interval with either plain `origin + index * resolution` or long-double FMA alone must fail at least one regression.

## Non-goals

- Exact symbolic geometry for arbitrary vehicle shapes.
- Removing conservative subdivision limits.
- Changing the public `GridMap` cell convention or accepting rotated map origins.
- Solving portability outside the stated Ubuntu/GCC target when `long double` has no wider precision.
