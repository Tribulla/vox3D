# Vox3D

**A real-time voxel destruction physics engine.**

Vox3D is a fork of Erin Catto's [Box3D](https://github.com/erincatto/box3d)
specialized for **voxel structures**: it adds a built-in impact damage and
fracture engine so voxel walls, towers, and machines crack, crumble, and shatter
when something hits them — on top of Box3D's proven soft-step rigid-body solver.

## What makes it "Vox3D"

Standard Box3D treats geometry as convex hulls, capsules, spheres, meshes, and
height fields. Vox3D adds a first-class notion of a **voxel lattice** — a body
made of unit cells on a grid — and reasons about it two ways:

- **Damage** — every hard contact deposits its impact energy into the struck
  body: material near the hit is crushed, damage spreads and accumulates further
  out, and cracks run along material grains, so the break pattern comes from the
  actual hit instead of pre-authored seams.
- **Physically** — voxel bodies collide, stack, and break into independent rigid
  pieces, with the renderer instancing thousands of voxel cubes efficiently.

## Features

### Voxel impact damage + fracture (the core of Vox3D)

Public API in [`include/box3d/fracture.h`](include/box3d/fracture.h), implemented
in [`src/fracture.c`](src/fracture.c). See [`docs/fracture.md`](docs/fracture.md)
for the model and tuning.

- **Voxel bodies** built from a set of lattice cells (`b3World_CreateFractureVoxels`,
  `b3World_CreateFractureBox`) with a configurable cell size, plus convex bodies
  pre-sliced into Voronoi chunks (`b3World_CreateFractureConvex`,
  `b3World_MakeBodyFracture`).
- **Impact-based, not stress-based.** Damage comes only from collisions, measured
  as impact energy (½ · impulse · approach speed). Structures never break under
  their own weight.
- **Craters, accumulated damage, and cracks.** A hit crushes a crater whose volume
  grows with its energy, adds damage further out so repeated hits wear a structure
  down, and cracks damaged material along grain boundaries. Anything that loses
  its connection becomes a new rigid body; crushed voxels become chips or dust. A
  small body that slams into something breaks into fragments instead of vanishing.
- **Destructible terrain.** Anchor the bottom layer of a voxel ground and it stays
  one static body that craters in place, while chunks knocked loose fall out as
  dynamic bodies.
- **Six built-in materials** — concrete, brick, stone, wood, glass, metal — each
  with toughness, brittleness, and a grain shape (brick courses, wood splinters,
  glass shards).
- **Projectiles pay per voxel** — during the step, a fast impactor crushes the
  voxels in its path while it can afford them and keeps the energy it did not
  spend, so it punches through one wall and carries on into the next.
- **Cheap.** Impacts come from the solver's hit-event flags, so resting structures
  cost nothing. Craters are carved out of the existing voxel shape in place, and a
  lockstep flood fill only walks the parts that actually break off.
- **Anchors** for fixing parts of a structure in place (`b3FractureAnchorFcn`).
- **Events and damage queries** (`b3World_GetFractureEvents`, `b3World_GetFractureDamage`),
  material/fragment colouring, and per-stage profiling (gather / damage / split / debris).

### Voxel collision shape — *in development*

`b3VoxelData` collision geometry (see
[`include/box3d/voxel.h`](include/box3d/voxel.h)) ported from the fast
KRUNCH_AVBD voxel collider: **one broadphase proxy per body** (not one per voxel)
plus a dedicated SAT narrowphase over the solid lattice, so large voxel bodies
collide cheaply and slot precisely into matching cavities. The data model and
query layer are implemented and tested; the SAT narrowphase and shape wiring are
the next phases.

### Samples

A voxel-only demo suite (~28 samples + a recording replay viewer), built with
sokol (D3D11 / Metal / OpenGL 4.5) and Dear ImGui, in four categories:

- **Voxel** — Sandbox, Materials, Shapes, Solid vs Hollow, Anchors, Castle
- **Damage** — Materials, Wear Down, Penetration, Drop Test, Tower Topple, Cantilever, Arch, Jenga, Silo, Voxel Terrain
- **Impact** — Wall Smash, Bullet Holes, Demolition, Crate Smash, Crush, Dominoes, Colonnade, Cratering
- **Benchmark** — Voxel Wall (Large), Voxel Rain, Collapse Storm, Idle City, Barrage, Debris Storm

Every demo exposes the fracture tuning live, a material/fragment colour toggle
(**V**), a per-voxel damage heat overlay (**N**), and a HUD profiler. Fire
projectiles with **Space** or **Shift+Left-click**.

### Inherited from Box3D

- Robust *Soft Step* rigid-body solver, continuous collision, island-based sleep.
- Convex hulls, capsules, spheres, meshes, height fields; multiple shapes per body.
- Revolute, prismatic, distance, motor, weld, and wheel joints.
- Ray casts, shape casts, overlap queries, sensors, a character mover.
- Data-oriented C17 core, multithreading and SIMD, cross-platform determinism,
  recording and replay.

## Quick start (voxel API)

```c
#include "box3d/box3d.h"

b3WorldDef wd = b3DefaultWorldDef();
wd.gravity = ( b3Vec3 ){ 0.0f, -9.81f, 0.0f };
b3WorldId world = b3CreateWorld( &wd );

// Enable impact damage and fracture with 1-unit cells.
b3World_EnableFracture( world, 1.0f );

// Build a wall out of concrete voxels on the integer lattice.
b3Vec3i cells[40 * 20];
int count = 0;
for ( int x = 0; x < 40; ++x )
    for ( int y = 0; y < 20; ++y )
        cells[count++] = ( b3Vec3i ){ x, y, 0 };

b3FractureDef def = b3DefaultFractureDef();
b3World_CreateFractureVoxels( world, cells, count, b3GetFractureMaterial( b3_fractureConcrete ), &def );

for ( int i = 0; i < 300; ++i )
{
    b3World_Step( world, 1.0f / 60.0f, 4 ); // the wall stands until something hits it

    b3FractureEvents events = b3World_GetFractureEvents( world );
    for ( int k = 0; k < events.count; ++k )
    {
        // play a sound or spawn dust at events.events[k].point, scaled by .energy
    }
}
```

See [`docs/hello.md`](docs/hello.md) for the base Box3D hello-world.

## Building

Requires [CMake](https://cmake.org/) and a C17 compiler (plus C++20 for the
samples). The base engine builds on Windows, Linux, and macOS.

**CMake presets** (recommended):

- Windows: `cmake --preset windows` then `cmake --build --preset windows-release`
- Linux: `cmake --preset linux-release` then `cmake --build --preset linux-release`
- macOS: `cmake --preset macos` then `cmake --build --preset macos-release`

**Visual Studio 2026** (the primary dev setup):

```bat
cmake -S . -B build -G "Visual Studio 18 2026"
cmake --build build --config Release --target samples -j
build\bin\Release\samples.exe
```

Run a demo headless (renders N frames then self-exits — used for smoke tests):

```bat
build\bin\Release\samples.exe --sample <index> --frames <N>
```

Unit tests build via the `test` target (`build/bin/Release/test.exe`), and include
the voxel/fracture suites.

SIMD (SSE2 / Neon) can be disabled with `BOX3D_DISABLE_SIMD`.

## Credits and license

Vox3D is a fork of **[Box3D](https://github.com/erincatto/box3d) by Erin Catto**.
All of the core rigid-body solver, collision, and tooling are
Erin Catto's work; Vox3D adds the voxel damage/fracture engine, dedicated voxel collision shape based,
a improved joint solver that is a lot more rigid than the original box3D one and a proper aerodynamics
system that allows for advanced aerodynamics based vehicles.
The custom voxel collision shape is made by ThePlasticPotato (also known as tomato or handspoken)
and comes from the closed source Krunch_Konstant physics engine powering the
valkyrien skies minecraft mod.

Vox3D and Box3D are released under the [MIT license](LICENSE). The voxel collider
work is being ported from the KRUNCH_Konstant collider which is licensed as ARR.

Please star and support upstream Box3D via
[GitHub Sponsors](https://github.com/sponsors/erincatto).
