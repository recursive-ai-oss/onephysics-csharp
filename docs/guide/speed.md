# Speed

Measured against the managed .NET engines in their default configurations (BepuPhysics 2.5.0-beta.33, Jitter2 2.13.0, Box2D.NET 3.1.654), median step time, on the same scene files, with tiered compilation off. Machines: AMD Ryzen 9 7950X3D (x64, 32 logical CPUs; 8-thread rows on one core complex) and Apple M2 (arm64, 8 cores). Method and scenes: [docs/spec/bench.md](https://github.com/recursive-ai-oss/onephysics-csharp/blob/v1.3.0/docs/spec/bench.md).

- **2D:** at or ahead of Box2D.NET on every scene at every thread count (large pile 0.11× its step time at 1 thread on x64, 0.17× on arm64).
- **3D:** within 15% of the fastest stable managed engine, or faster, on large piles, mesh and height-field terrain, joint grids and queries at 1 thread; joint chains and tall pyramids, where no managed engine is stable at its defaults, are gated on stability only.
- **Soft bodies:** ahead of Jitter2 on cloth. OnePhysics cloth sleeps once it settles, so the median step is a sleeping one; while awake, an 8-thread step is about 0.46 ms against Jitter2's 0.13–0.19 ms.
- **Where OnePhysics is slower** (ratio of its step time to the fastest stable managed engine; every row that misses is listed; all other measured rows are within 15% or faster):

| scene | x64 1 thread | x64 8 threads | x64 all cores | arm64 1 thread | arm64 8 threads |
|---|---|---|---|---|---|
| large pile (3000 bodies) | 0.92× (pass) | 1.05× (pass) | 1.19× | 0.81× (pass) | 0.76× (pass) |
| ragdoll pile (1500 parts) | 2.19× | 1.28× | 1.64× | 1.43× | 1.03× (pass) |
| sleep–wake (3000 bodies) | 2.30× | 1.45× | 1.18× | 1.64× | 1.03× (pass) |
| queries (3000-body pile) | 1.14× (pass) | 1.22× | 1.29× | 0.93× | 0.87× |

  The gap is per-pair contact cost and the solver's pass structure (four substeps for jointed islands), and at all cores the cost of synchronising many threads on small stages; the determinism rules don't cost it.

- **Stable everywhere:** every scene meets its stability thresholds on both machines (the 113 scenes and their limits are in [docs/spec/scenes.md](https://github.com/recursive-ai-oss/onephysics-csharp/blob/v1.3.0/docs/spec/scenes.md)).
