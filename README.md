# OnePhysics

[Website](https://recursiveai.org/onephysics/) · [Docs](https://recursiveai.org/onephysics/docs/) · [Cookbook](https://recursiveai.org/onephysics/cookbook/)

**Deterministic 2D and 3D physics for .NET: the same world, bit for bit, on
every OS, CPU, vector width, WebAssembly mode and thread count, at speeds that
compete with the fastest managed .NET engines.** Rigid bodies and joints,
characters, vehicles and ragdolls, ropes, cloth and soft bodies, fluids,
fracture and articulations, plus the tooling lockstep and rollback netcode
need: byte-exact snapshots, world hashes and replays. Pure C# with one
dependency, [OneMath](https://github.com/recursive-ai-oss/onemath-csharp) for
the deterministic math; NativeAOT and trimming compatible.

[![NuGet](https://img.shields.io/nuget/v/RecursiveAI.OnePhysics)](https://www.nuget.org/packages/RecursiveAI.OnePhysics)
[![.NET 10](https://img.shields.io/badge/.NET-10.0-512BD4)](#install)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

## Install

```sh
dotnet add package RecursiveAI.OnePhysics
```

Target framework `net10.0`, on Linux, macOS and Windows (x64 and arm64) and
browser WebAssembly, under the JIT and NativeAOT.

## 2D in a minute

<!-- example: Quickstart2D.cs -->
```csharp
using System;
using RecursiveAI.OneMath;               // Vector2F, Vector2D
using RecursiveAI.OnePhysics;            // BodyType, events, exceptions
using RecursiveAI.OnePhysics.Physics2D;  // PhysicsWorld2D, Body, Character

var world = new PhysicsWorld2D();
world.AddBox(new Vector2F(20, 1), at: new Vector2D(0, -1), type: BodyType.Static);
var ball = world.AddCircle(0.5f, at: new Vector2D(0, 5));
ball.OnCollisionEnter += c => Console.WriteLine($"hit {c.Other} along {c.Normal}");

var player = world.AddCharacter(at: new Vector2D(3, 1));
for (int i = 0; i < 600; i++)
{
    player.Move(new Vector2F(0.05f, -0.1f), 1f / 60);
    world.Step(1f / 60);                        // fixed dt; events fire after the step, in a deterministic order
}
if (world.Raycast(new Vector2D(0, 10), new Vector2F(0, -1), out var hit)) Console.WriteLine(hit.Point);

byte[] saved = world.Snapshot();                // byte-exact; Restore(saved) continues bit for bit
ulong hash = world.ComputeHash();               // the same on every platform
```

Positions are `double` (`Vector2D`), stored relative to a world origin;
sizes, directions and velocities are `float` (`Vector2F`). The 3D world has
the same members with 3D types: `PhysicsWorld3D`,
`AddSphere`, `Vector3F` and `Vector3D`
([quick start](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/quick-start.md)).

## Why OnePhysics

- **Lockstep and rollback without fixed point.** Only IEEE-exact
  `+ - * /` and `sqrt` and OneMath's own functions, fixed-order reductions
  and constraint colouring: the world hash after N steps is the same on x64,
  arm64 and WebAssembly, scalar or SIMD, one thread or all cores. Snapshots
  and restores are byte-exact, with delta snapshots, per-step hashes, a desync
  finder, world forks and a replay format
  ([rollback](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/rollback.md),
  [what is guaranteed](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/determinism.md)).
- **Both dimensions, one API.** `PhysicsWorld2D` and `PhysicsWorld3D` share
  bodies, shapes, joints, events, queries and options. One-liners use Unity's
  vocabulary (`AddBox`, `OnCollisionEnter`, `AddCharacter`); definitions and
  polled events serve the hot paths
  ([the three tiers](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/tiers.md),
  [coming from Unity](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/unity-mapping.md)).
- **More than rigid bodies.** Cloth, soft bodies, ropes, particle fluids,
  shallow water, fracture, editable terrain, robot articulations, moving
  bodies between worlds and streaming part of a world to a client, all under
  the same determinism rule
  ([everything it does](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/features.md)).
- **Checks a world for you.** `world.Diagnose()` names what is wrong (joints
  fighting, extreme mass ratios, tunnelling risk) with a code and a suggested
  change, and `world.Settle(...)` brings a level to rest and reports what never
  found support. Hostile input is refused with typed errors.

## Speed

Median step time against the managed .NET engines at their defaults
(BepuPhysics, Jitter2, Box2D.NET) on the same scenes, on a Ryzen 9 7950X3D and
an Apple M2:

- **2D:** at or ahead of Box2D.NET on every scene at every thread count; a
  large pile steps in 0.11 times Box2D.NET's time at 1 thread on x64.
- **3D:** within 15% of the fastest stable managed engine, or faster, on large
  piles, mesh and height-field terrain, joint grids and queries at 1 thread.
- **Where it is slower:** a ragdoll pile (up to 2.2 times BepuPhysics' step
  time at 1 thread on x64), sleep and wake of 3000 bodies (up to 2.3 times),
  and some multi-thread rows; awake cloth steps slower than Jitter2's.

Every scene meets its stability thresholds on both machines.
[Every row, the losses and the method](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/speed.md).

## Compatibility across 1.x

Results are bit-identical across platforms, vector widths and thread counts in
every release, and patch releases never change a result. A minor release may
change results (a faster or more accurate solver path), and the
[changelog](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/CHANGELOG.md)
says so when one does, so peers in a lockstep or rollback session run the same
minor version. Snapshots, replays and scene files written by any 1.x release
load in every later 1.x release. The raw tier (`LowLevel`) is marked
`[Experimental]` because its shapes follow the engine's internals.

## Related packages

- `RecursiveAI.OnePhysics.Tools`: authoring-time geometry: convex
  decomposition, tetrahedralization, a static stress solve, ragdoll fitting,
  sprite outlines ([its page](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/src/OnePhysics.Tools/README.md)).
- `RecursiveAI.OnePhysics.Interchange`: imports URDF and MJCF robots, glTF
  physics scenes, and Tiled and LDtk maps
  ([its page](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/src/OnePhysics.Interchange/README.md)).
- `RecursiveAI.OnePhysics.Scope`: plays, forks and diffs replays and snapshots
  in the OneScope viewer
  ([its page](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/src/OnePhysics.Scope/README.md)).

## Where to go

- **Using it:** [the guide](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/docs/guide/README.md),
  a page per task with compiled examples: events, queries and layers,
  rollback, soft bodies, fluids, water, terrain, destruction, articulations,
  big worlds, diagnosis and more. The API reference is the XML documentation
  your IDE shows.
- **Porting or auditing the bits:**
  [the specifications](https://github.com/recursive-ai-oss/onephysics-csharp/tree/main/docs/spec),
  a language-neutral description of every choice that affects the result.
- **What changed:** [CHANGELOG.md](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/CHANGELOG.md).
- **Contributing:** [CONTRIBUTING.md](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/CONTRIBUTING.md),
  [third-party notices](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/THIRD-PARTY-NOTICES.md).

## License

Licensed under either of MIT or Apache-2.0 at your option
([LICENSE-MIT](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/LICENSE-MIT),
[LICENSE-APACHE](https://github.com/recursive-ai-oss/onephysics-csharp/blob/main/LICENSE-APACHE)).

Copyright (c) Recursive AI, LLC.
