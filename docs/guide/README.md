# OnePhysics guide

Task-oriented pages with examples that are compiled and run by the test suite. For the exact members, read the XML documentation in your editor. The normative, bit-level descriptions for ports live in [../spec](../spec/).

| Page | Read it to |
|---|---|
| [What OnePhysics does](features.md) | see every capability and the related packages in one list |
| [Install](install.md) | add the package, know the targets |
| [Quick start](quick-start.md) | step a world, react to a collision, cast a ray, move a character |
| [The three tiers](tiers.md) | choose between one-liners, definitions and the raw tier |
| [Events](events.md) | pick per-body handlers or polled events; know the order |
| [Queries, layers and filters](queries-and-layers.md) | decide what collides and what a query sees |
| [Rollback and lockstep](rollback.md) | snapshot into a ring, restore, resimulate, hash |
| [Determinism](determinism.md) | know exactly what is guaranteed, and the coordinate rule |
| [Units and sizes](units.md) | avoid half-extent and degree mistakes |
| [Names and conventions](api-names.md) | handles, joint one-liners and definitions, callbacks across restore |
| [Soft bodies](soft-bodies.md) | make a cloth, a jelly or a pressurised ball; know what they collide with and how they push rigid bodies |
| [Editable and sampled terrain](terrain.md) | carve a 2D bitmask, dig a voxel grid, collide with a signed distance field |
| [Destruction](destruction.md) | fracture, slice and bond bodies; budget the debris |
| [Particle fluids](fluids.md) | pour, splash and float things in a liquid; query particles and see when a body gets wet |
| [Shallow water](water.md) | make a lake or wave tank that floats bodies and boats, reads currents and takes waves |
| [Articulations](articulations.md) | build a robot arm, a walker or a long chain that cannot come apart; drive joints, steer a tool to a point |
| [Bringing a world to rest](settle.md) | settle a built level, read the tip margin of a cabinet, the sag of a rope and whether a peg seats |
| [Baking a simulation](bake.md) | record a run into a compact cache, play it back with no world, and run a world at offline quality |
| [Big worlds](world-scale.md) | stream terrain tiles, step far islands less often, run a region in slow motion |
| [Moving bodies between worlds](transfer.md) | take a set of bodies, a stack or a ragdoll out of one world and put it into another, through a portal if you like |
| [Partial worlds](interest.md) | stream what a client can see: interest regions, kinematic proxies, deltas, the shared-entity hash |
| [Diagnosis](diagnosis.md) | ask a world what is wrong with it: findings with codes, values and suggested changes; the same over a recording |
| [A follower world for cosmetics](presentation.md) | keep debris, hair, cloth, ropes and particles in a second world that follows the authority, with budgets and a recording |
| [Input limits](limits.md) | know what is refused |
| [Coming from Unity](unity-mapping.md) | find the name of the thing you know |
| [Speed](speed.md) | compare step times with BepuPhysics, Jitter2 and Box2D.NET, including where OnePhysics is slower |
- [Importing robots, scenes and maps](interchange.md)
- [Checking a part: deflection, stress and safety factor](statics.md)
