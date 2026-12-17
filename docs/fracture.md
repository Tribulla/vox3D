# Impact Damage and Fracture

Vox3D breaks bodies when they are hit. There is no stress simulation: a structure
holds its own weight forever, however thin, until something strikes it.

API: [`include/box3d/fracture.h`](../include/box3d/fracture.h). Implementation:
[`src/fracture.c`](../src/fracture.c).

## Quick start

```c
b3World_EnableFracture( worldId, 1.0f ); // 1 m voxels

b3FractureDef def = b3DefaultFractureDef();
b3World_CreateFractureVoxels( worldId, cells, cellCount, b3GetFractureMaterial( b3_fractureBrick ), &def );
```

Cell `c` fills `[c, c + 1] * voxelSize`. Disconnected groups of cells become
separate bodies, and the call returns how many bodies it made.

## How damage works

Each step, every contact on a destructible body that approached faster than
`b3FractureTuning::impactSpeed` becomes an *impact*. Its energy is the energy lost
in the collision, `0.5 × normal impulse × approach speed`, capped at the
collision's kinetic energy, `0.5 × reduced mass × approach speed²`. A resting or
sliding body has almost no approach speed, so it does no damage, however heavy it
is. Impacts below a tenth of the energy needed to crush one voxel are ignored, so
debris landing on a structure does not wear it away.

A contact's points within 2.5 voxels of each other count as one impact. A block
hitting face-first delivers all its energy where it lands, instead of spreading
it as many tiny dents across the face. Points far apart, such as along a long
edge landing flat, stay separate impacts.

**Who absorbs it.** When two destructible bodies collide, the energy is split
between them by compliance (`1 / toughness`): equal materials take half each,
and glass hitting stone takes most of it. A body that cannot break (not
destructible, frozen, or unbreakable) absorbs nothing, so a destructible body
hitting the ground takes it all.

The energy is turned into damage around the impact point:

1. **Crater.** `E / toughness` is the volume the hit can crush. Voxels inside a
   hemisphere of that volume are crushed. One step's impacts crush at most
   `maxCrushFraction` (15%) of the struck body; energy beyond that cracks the body
   instead. A small body hitting something hard therefore breaks into fragments
   rather than vanishing. Walls and terrain are far too large for this limit to
   matter, so they still crater fully.
2. **Falloff.** A voxel at distance `d` from the hit gains `(rc / d)^3` damage,
   where `rc` is the crater radius. Damage never heals, so repeated light hits
   wear a structure down until it breaks.
3. **Cracks.** Neighbouring voxels in *different grains* separate once their
   damage passes `1 / brittleness^3`, so cracks reach `brittleness` times the
   crater radius. Bonds inside a grain never crack. A grain only comes loose when
   the crack zone surrounds it, so small hits only dent, and big hits break off
   grain-sized chunks.
4. **Chips and dust.** `debrisFraction` (35%) of the crushed volume flies off as
   chips of up to 4 voxels, sprayed sideways and back out of the struck surface.
   One impact throws at most `maxChipsPerImpact` (6) chips. The rest of the
   crater is destroyed.
5. **Split.** Anything that lost its connection to the rest becomes a new body. A
   cracked-off bit smaller than `minFragment` is glued back across one crack onto
   its biggest neighbour (another fragment or the main body), so fragments come
   out large. Bits cut out by crushing alone, with nothing left to attach to,
   count as crater debris: some become chips, the rest are destroyed. The struck
   body keeps its id, contacts and warm starting: its voxel shape is carved in
   place.
6. **No chain reactions.** Fragments keep the motion of the body they came from;
   they are not kicked. For `graceSteps` steps after a split, pieces of the same
   original body do no damage to each other, since they are still touching along
   the crack.
7. **Projectiles pay per voxel.** See below: a fast body that cannot break
   itself crushes its way through during the step, before the solver sees the
   contact.

Both bodies in a collision take damage, each according to its own material.

## Projectiles: energy spent per voxel

A body that is not itself destructible (a cannonball, a steel beam, a bullet;
sphere, capsule or hull shapes) hitting a voxel body faster than `impactSpeed`
does not wait for the crater pass. During the step, after the narrow phase and
before the solver, it crushes the voxels in its path one at a time:

- Its energy is the collision's kinetic energy, `0.5 × reduced mass × speed²`.
  For a roughly head-on hit (within 45° of the surface normal) that is the whole
  speed along its path of travel, and the hole runs straight. A glancing hit only
  spends its speed into the surface; the solver deflects the rest.
- The voxels its shape sweeps through this step are visited nearest first. Each
  costs `toughness × strengthScale × voxelSize³`, less the damage it already has
  (at least 5% of that). While the impactor can pay for the next voxel and reach
  it this step, the voxel is crushed and its price deducted.
- The impactor keeps the rest of its energy (times `penetration`, 1 by default),
  and both bodies get the matching impulse, so momentum is conserved. A slug with
  30 kJ that crushes voxels worth 20 kJ leaves with 10 kJ, and goes on to the next
  wall with that.
- It stops at the first voxel it cannot afford. That voxel stops it the usual
  way, and the hit dents or cracks it in the crater pass.
- Contact points on crushed voxels are switched off for the step, so the solver
  never pushes against material that is gone. Points on the walls of the hole,
  which the impactor only grazes, give it room to slide past.

Bodies cannot be created during the step, so the rest happens after it: the
crushed voxels become chips (`debrisFraction`, trailing the impactor so they do
not block the hole) or dust, the energy spent cracks the material around the
hole, and anything that lost its connection splits off.

On a loose body, crushing during the step shares the `maxCrushFraction` budget
with the crater pass, so a small block hit by something heavy cracks apart
instead of being drilled away. Anchored (static) bodies such as walls and
terrain have no budget: a projectile tunnels as far as its energy takes it.

Destructible bodies hitting each other, and hits too weak to crush even a
damaged voxel, only use the crater model.

Convex bodies (`b3World_CreateFractureConvex`, `b3World_MakeBodyFracture`) use the
same rules, with Voronoi chunks in place of voxels and grains. A crushed chunk is
destroyed. Use fewer chunks for larger fragments. A converted body made of
several hull shapes bonds the shapes whose bounds touch, so a hard hit can crack
them apart.

## Terrain

Ground made of voxels is a voxel body anchored by its bottom layer:

```c
static bool Bedrock( b3Vec3i cell, void* context ) { return cell.y < 1; }

b3FractureDef def = b3DefaultFractureDef();
def.anchor = Bedrock;
b3World_CreateFractureVoxels( worldId, terrainCells, terrainCount, rock, &def );
```

A body with anchored cells is static, so the terrain is never simulated. Hits
carve craters into its voxel shape in place. Anything cracked loose that no
longer contains bedrock becomes a dynamic body. A loosened chunk that still
reaches the bedrock becomes a separate static body and stays put. The sample
**Damage > Voxel Terrain** shows this, with meteors and falling boulders on a
hilly 18k-voxel terrain.

## Materials

Densities are real (kg/m³), matching other Box3D bodies, whose default density is
1000. With 1 m voxels:

- The samples' Shift+click shot (a 262 kg ball at 100 m/s, about 1.3 MJ) knocks
  out 1 voxel of concrete or 2 of brick and stops. It punches through 4 m of
  glass (leaving at about 49 m/s) or wood (about 29 m/s).
- A 4 t steel slug at 60 m/s (7.4 MJ) leaves a 1 m glass pane at 58.9 m/s, and
  6 m of concrete at 32.6 m/s.
- A 3×3×3 concrete block slamming into a concrete wall:
  - 10 m/s barely marks either body.
  - 20 m/s knocks out about 7 voxels and throws a few chips.
  - 35 m/s knocks out about 20 voxels and breaks chunks off.
- A concrete block thrown into a rigid wall keeps 80–95% of its voxels at any
  speed, broken into grain-sized fragments plus a few chips.
- A meteor of a few tens of MJ leaves a crater of a few dozen voxels and frees
  grain-sized chunks around it.

| Material | Density | Toughness (J/m³) | Brittleness | Grain (voxels) | Behaviour |
|----------|---------|------------------|-------------|----------------|-----------|
| Concrete | 2400 | 0.9e6 | 2.5 | 4 irregular | chunky blocks |
| Brick    | 1900 | 0.65e6 | 2.5 | 4×2×2 staggered | breaks along courses |
| Stone    | 2600 | 1.5e6 | 2.2 | 5 irregular | tough, big blocks |
| Wood     | 700  | 0.3e6 | 2.8 | 6×2×2 | long splinters along x |
| Glass    | 2500 | 0.25e6 | 4.0 | 3 irregular | shatters wide into shards |
| Metal    | 7800 | 1.2e7 | 1.0 | —   | dents, never cracks |

`grainJitter` 0 gives regular blocks with alternate rows offset by half a block,
like brick courses. 1 gives irregular Voronoi grains. A toughness of 0 or less
makes a material unbreakable.

`b3World_MakeBodyFracture` keeps the body's mass. It rescales the material
density to match, and scales toughness by the same factor, so a heavy body is not
fragile against its own falls.

## Tuning (`b3FractureTuning`)

| Field | Default | Meaning |
|-------|---------|---------|
| `strengthScale` | 1 | multiplies every toughness |
| `impactSpeed` | 2 m/s | contacts slower than this do nothing |
| `maxDamageRadius` | 10 | cap, in voxels, on one impact's reach |
| `maxCrushFraction` | 0.15 | most of a body one step can crush; the rest of the energy cracks it |
| `debrisFraction` | 0.35 | share of the crushed volume that flies off as chips (0 = all destroyed) |
| `maxChipsPerImpact` | 6 | most chips one impact throws (negative = no limit) |
| `ejectScale`, `maxEjectSpeed` | 0.15, 6 m/s | chip speed as a fraction of the impact speed, and its cap |
| `penetration` | 1 | share of its leftover energy a projectile keeps after crushing voxels in its path (1 = exact) |
| `minFragment` | 8 | smaller cracked-off bits are glued to a neighbour instead of becoming bodies |
| `graceSteps` | 20 | steps after a split during which sibling pieces do no damage to each other |
| `maxDebris`, `debrisVoxels` | 2000, 16 | cap on live small pieces (oldest removed first) |
| `maxImpactsPerStep` | 256 | only the strongest impacts are processed beyond this |

For more damage overall, lower `strengthScale`. For larger fragments, raise the
material's `grainSize`. To make big hits break off more, raise `brittleness`. For
more or fewer chips, change `debrisFraction` and `maxChipsPerImpact`. To let small
bodies be destroyed outright by hard hits, raise `maxCrushFraction` towards 1. To
have smaller cracked-off bits survive as bodies, lower `minFragment`.

Impacts are read from the solver's hit-event flags. Keep
`b3WorldDef::hitEventThreshold` at or below `impactSpeed`. Fracture shapes enable
hit events, so they also show up in `b3World_GetContactEvents`.

## Events and queries

- `b3World_GetFractureEvents` lists the impacts that broke something in the last
  step: point, direction, energy, crushed count and fragment count.
- `b3World_GetFractureDamage` lists damaged voxels with their world pose, for
  effects or debug overlays. The samples use it for the **N** heat overlay.
- `b3World_GetFractureStats` gives body, voxel and debris counts, plus the last
  step's impacts, crushes and splits.
- `b3World_RemoveVoxelBodyFracture` freezes a body so it no longer takes damage.
- `b3World_GetFractureRemovals` lists the cells that left kept bodies (see below).

## Keeping your own bodies

`b3World_MakeVoxelBodyFracture` normally replaces the body with destructible
bodies of its own. An application that mirrors its bodies elsewhere, such as a
game whose blocks are the real state, can keep the body instead:

```c
b3FractureDef def = b3DefaultFractureDef();
def.keepBody = true;
b3World_MakeVoxelBodyFracture( worldId, shipBody, b3GetFractureMaterial( b3_fractureStone ), &def );
```

The body must have exactly one shape, a voxel shape whose voxel size matches the
fracture world. The application keeps owning the body, the shape and its voxel
data, including per-cell geometry, mass and joints. The body takes damage like
any destructible body, with these differences:

- Crushed cells are carved out of its voxel shape in place.
- Parts that break off do not become bodies. `b3World_GetFractureRemovals` lists
  them after the step, with the crushed cells. Each removal gives its cells in the
  voxel shape's coordinates, whether it `detached` (broke off in one piece) or was
  destroyed, and its centre and velocity. The application decides what they
  become.
- The fracture system never destroys or retypes the body. When nothing of it is
  left, it is released. Its voxel shape keeps one cell, because a voxel shape is
  never empty.
- Edits the application makes to the shape (`b3VoxelShape_AddCells`,
  `b3VoxelShape_RemoveCells`) must be passed on with
  `b3World_UpdateFractureVoxels`. Removed cells take their damage with them, and
  added cells start undamaged.
- `b3World_RemoveVoxelBodyFracture` releases the body: the fracture system forgets
  it and its damage. Call it before destroying the body or its voxel shape.

## Cost

Work scales with the number of impacts, not with how much destructible geometry
exists:

- With nothing hitting anything, the fracture step does no work.
- Each impact touches only the cells within its reach.
- The connectivity check floods from the damaged area and stops as soon as only
  one connected part is still growing. It walks the pieces that break off, never
  the whole structure.

## Changes from the stress-based system

- `b3World_EnableFracture( world, voxelSize )` lost its `groundY` argument.
- The stress tuning fields are gone: contact smoothing, settle speed, hold frames,
  warm-up, analysis stride, parallel analysis, bearing and radius. So are
  `b3World_GetFractureMaxStress` and the stress colour mode.
- In `b3FractureMaterial`, `strength` and `compressiveFactor` are replaced by
  `toughness`, `brittleness`, `grainSize` and `grainJitter`.
- Material densities are now real kg/m³ (concrete 2400, was 2.4). Projectiles
  tuned against the old values need about 1000× their density for the same
  momentum.
- `b3FractureDef::merge` is ignored. Voxel bodies always use one voxel shape.
- The create functions return the number of bodies created.
- In `b3Profile`, `fractureAnalyze` / `fractureSever` are now `fractureDamage` /
  `fractureSplit`.
