# AUSPEX Simulator Performance Profiling — Findings & Actions

Date: 2026-05-26. Profiled with `profiler/auspex_headless_profile.py` (headless,
RaytracedLighting). Each scenario = 5s warmup + 10–12s capture. Terrain fixed at
999 x 999 m (cannot be reduced). Goal: 60 fps (≤ 16.7 ms app frame time).

## Measurements

`app_ms` = wall-clock time of one `sim.update()` (the number that determines fps).
Baseline (`full`) = 25.1 ms ≈ 40 fps, matching the reported ~30 ms.

| Scenario              | FPS  | app ms | Δ app | GPU ms | phys ms |
|-----------------------|------|--------|-------|--------|---------|
| **full (baseline)**   | 41   | 25.1   | —     | 17.1   | 7.2     |
| physics 60→30 Hz      | 51   | 21.9   | −3.2  | 17.0   | 4.6     |
| no drone cameras      | 47   | 22.3   | −2.8  | 7.9    | 7.6     |
| no forest             | 41   | 25.3   | ~0    | 10.6   | 7.1     |
| **no people+carters** | 60   | 17.7   | −7.4  | 15.2   | 3.6     |
| terrain only          | 491  | 2.3    | −22.8 | 0.4    | 0.0     |

GPU node breakdown (from `top_gpu_nodes`):
- Each drone camera (640x480) re-renders the whole scene: ~4.2 ms each (~9.2 ms for both).
- Perspective viewport (1280x720) renders even in headless: ~5.3 ms.
- Forest adds ~2 ms to **every** render target (viewport + each camera) → ~6.6 ms total.

## Key finding: the sim is CPU / main-thread bound, not GPU bound

- Removing the **forest cut GPU by 6.6 ms but changed frame time by ~0 ms** — the
  GPU (17 ms) runs with slack behind the main thread.
- The **999x999 terrain is not a bottleneck**: `terrain_only` = 491 fps, 0.36 ms GPU.
- The most expensive aspect by frame time is the **dynamic agents (2 people + 2
  carters): 7.4 ms**. Only ~3.6 ms is the PhysX solve; the other ~3.8 ms is
  non-physics CPU: `omni.anim.graph` skinned-character animation (2 people) plus
  per-physics-step ROS work in the controllers.
- Confirmed code cost: `people_controller.py` / `carter_controller.py` called
  `rclpy.spin_once` and published a `PoseStamped` **every physics step (60 Hz),
  with one ROS node per agent**.
- The biggest *GPU* cost is the **drone cameras (9.2 ms)**: each renders the full
  scene every frame, even though the ROS writer is gated to 10 Hz (the
  `IsaacSimulationGate` throttles publishing, not the render pass).

## Recommendations (priority order)

1. **[IMPLEMENTED] Physics 60 → 30 Hz** (`config.jsonnet` `physics_hz`).
   Verified −3.2 ms → 51 fps. Scales down both the PhysX solve and the
   physics-callback controllers.
2. **[IMPLEMENTED] Throttle the agent controllers** to 20 Hz instead of every
   physics step (`people_controller.py`, `carter_controller.py`). Movement /
   waypoint logic still runs every step so motion stays smooth; only the ROS
   `spin_once` + pose publish is rate-limited.
3. **[TODO] Stop drone cameras rendering every frame** (−9.2 ms GPU). Gate the
   render product to the publish rate (10 Hz) and/or drop resolution 640x480 →
   320x240. Matters once CPU is fixed and especially when a viewport is open.
4. **[TODO] Disable the perspective viewport render in headless** (−5.3 ms GPU).
5. **[TODO] Lower `canopy_max_instances`** (forest.libsonnet, 50k → ~15–20k) for
   GPU headroom so cameras don't become the new ceiling. No frame-time effect today.

Optional further win for #2: share one `rclpy` executor/node across all agents
instead of one node per agent.

## How to re-profile

```bash
cd .../auspex.platform_interface
AUSPEX_PROFILE_SCENARIO=full AUSPEX_PROFILE_WARMUP_SEC=5 AUSPEX_PROFILE_CAPTURE_SEC=10 \
  profiler/run_profile.sh    # writes profiler/results/summary_full.json
```

Scenarios: `full`, `no_drone_cameras`, `no_forest`, `no_people_carters`,
`no_follow_cameras`, `no_drones`, `terrain_only`.
