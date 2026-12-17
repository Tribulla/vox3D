#pragma once

#include "base.h"
#include "id.h"
#include "math_functions.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct b3HullData b3HullData;


typedef struct b3FractureMaterial
{
	/// Density in kg/m^3 (real units: other Box3D bodies default to 1000).
	float density;

	/// Impact energy needed to crush one cubic metre of material, in J/m^3. A voxel of size s needs
	/// toughness * s^3. Crushed material is destroyed. Zero or negative makes the material unbreakable.
	float toughness;

	/// How far cracks run past the crushed zone, as a multiple of the crater radius (>= 1). A grain only
	/// breaks off when the crack zone surrounds it, so small hits dent and big hits free whole grains.
	/// 1 = no cracking (ductile), around 2-3 = masonry, 4+ = shatters like glass.
	float brittleness;

	/// Fragment size in voxels along the lattice x, y and z axes. Cracks only form between grains, so
	/// this sets the size and shape of the chunks that break off. Larger grains give larger fragments.
	b3Vec3 grainSize;

	/// Grain shape: 0 = regular blocks with every other row offset by half a block (bricks, planks),
	/// 1 = irregular Voronoi grains (stone, concrete, glass).
	float grainJitter;

	float restitution;
	float friction;

	/// 0xRRGGBB debug-draw colour.
	uint32_t color;
} b3FractureMaterial;

typedef enum b3FractureMaterialType
{
	b3_fractureConcrete,
	b3_fractureBrick,
	b3_fractureStone,
	b3_fractureWood,
	b3_fractureGlass,
	b3_fractureMetal,
} b3FractureMaterialType;

/// Get one of the built-in materials.
B3_API b3FractureMaterial b3GetFractureMaterial( b3FractureMaterialType type );

/// Return true for lattice cells that are fixed in place. A body with any anchored cell is static
/// until all its anchored cells are destroyed or knocked away.
typedef bool b3FractureAnchorFcn( b3Vec3i cell, void* context );

/// Options for a destructible body.
typedef struct b3FractureDef
{
	/// Initial linear velocity.
	b3Vec3 velocity;

	/// Make every cell an anchor (ignored when anchor is set).
	bool isStatic;

	/// Deprecated, ignored. Voxel bodies always collide through a single voxel shape.
	bool merge;

	/// Optional per-cell anchor test.
	b3FractureAnchorFcn* anchor;
	void* anchorContext;

	int internalValue;
} b3FractureDef;

B3_API b3FractureDef b3DefaultFractureDef( void );

/// World-wide fracture settings.
typedef struct b3FractureTuning
{
	/// Global multiplier on every material's toughness (higher = harder to break).
	float strengthScale;

	/// Approach speed (m/s) below which a contact does no damage. Filters resting and sliding contact.
	float impactSpeed;

	/// Cap, in voxels, on how far one impact's crushing and cracking reaches.
	float maxDamageRadius;

	/// Most of a body that one step's impacts may crush (destroy), as a fraction of its volume. Energy beyond
	/// that cracks the body into fragments instead, so a small body slamming into something hard breaks
	/// apart rather than vanishing. Large bodies such as walls and terrain are never limited by this, and a
	/// projectile tunnelling through a static (anchored) body ignores it.
	float maxCrushFraction;

	/// Fraction of crushed voxels that fly off as small chips (clumps of up to 4 voxels). The rest are
	/// destroyed. 0 destroys everything that is crushed.
	float debrisFraction;

	/// Most chips one impact throws. The rest of a big crater is destroyed, so a big hit does not become a
	/// cloud of tiny bodies. Negative = no limit.
	int maxChipsPerImpact;

	/// Speed of chips thrown out of a crater, as a fraction of the impact speed. They spray sideways and
	/// back out of the struck surface. Fragments that crack off get no kick.
	float ejectScale;

	/// Cap on the chip speed, m/s.
	float maxEjectSpeed;

	/// Share of its leftover energy a projectile keeps after crushing voxels in its path during the step.
	/// 1 (default) is exact: it loses only what the crushed voxels cost and carries on with the rest. Lower
	/// values make it lose more, 0 stops it at the first voxel it breaks. [0, 1]
	float penetration;

	/// Fragments with fewer voxels than this are destroyed instead of becoming bodies. A loose body worn
	/// down below this size is destroyed too.
	int minFragment;

	/// Cap on live debris bodies (see debrisVoxels). The oldest are removed first. 0 = unlimited.
	int maxDebris;

	/// Bodies with at most this many voxels or chunks count as debris for maxDebris.
	int debrisVoxels;

	/// For this many steps after a split, pieces of the same original body do no damage to each other.
	/// They are still touching along the crack; without this, separating would count as an impact.
	int graceSteps;

	/// When more impacts arrive in one step, only the strongest this many are processed.
	int maxImpactsPerStep;

	/// Master switch. When false, impacts do no damage.
	bool fractureEnabled;
} b3FractureTuning;

B3_API b3FractureTuning b3DefaultFractureTuning( void );

typedef enum b3FractureColorMode
{
	b3_fractureColorMaterial, ///< material colour
	b3_fractureColorFragment, ///< a distinct colour per body
} b3FractureColorMode;

/// One impact that damaged a destructible body during the last step.
typedef struct b3FractureEvent
{
	/// The damaged body. Invalid if the impact destroyed it completely.
	b3BodyId bodyId;

	/// World impact point.
	b3Pos point;

	/// Direction the impact pushed the damaged body.
	b3Vec3 normal;

	/// Impact energy in joules.
	float energy;

	/// Approach speed of the impact, m/s.
	float speed;

	/// Voxels (or convex chunks) crushed by this impact.
	int crushedCount;

	/// New bodies that split off because of this impact (fragments and rubble).
	int fragmentCount;
} b3FractureEvent;

/// Impact events from the last step. Valid until the next step.
typedef struct b3FractureEvents
{
	const b3FractureEvent* events;
	int count;
} b3FractureEvents;

/// Damage state of one voxel, for visualisation.
typedef struct b3FractureVoxelDamage
{
	b3Pos center;	 ///< world centre of the voxel
	b3Quat rotation; ///< world orientation of its body
	float damage;	 ///< accumulated damage; the voxel is crushed at about 1
} b3FractureVoxelDamage;

/// Counters for profiling and HUDs.
typedef struct b3FractureStats
{
	int bodyCount;	  ///< live destructible bodies
	int voxelCount;	  ///< live voxels
	int debrisCount;  ///< live debris bodies (see b3FractureTuning::debrisVoxels)
	int impactCount;  ///< damaging impacts processed in the last step
	int crushedCount; ///< voxels and chunks crushed in the last step
	int splitCount;	  ///< bodies created by splits in the last step
} b3FractureStats;

/// Enable fracture on a world. voxelSize is the edge length of a lattice cell.
B3_API void b3World_EnableFracture( b3WorldId worldId, float voxelSize );

B3_API bool b3World_IsFractureEnabled( b3WorldId worldId );

B3_API void b3World_SetFractureTuning( b3WorldId worldId, b3FractureTuning tuning );
B3_API b3FractureTuning b3World_GetFractureTuning( b3WorldId worldId );

B3_API int b3World_CreateFractureVoxels( b3WorldId worldId, const b3Vec3i* cells, int count,
										 b3FractureMaterial material, const b3FractureDef* def );

B3_API int b3World_CreateFractureBox( b3WorldId worldId, b3Vec3 center, b3Vec3 halfExtents,
									  b3FractureMaterial material, const b3FractureDef* def );

B3_API int b3World_CreateFractureConvex( b3WorldId worldId, const b3HullData* hull, b3WorldTransform transform,
										 int chunkCount, b3FractureMaterial material, const b3FractureDef* def );

B3_API int b3World_MakeBodyFracture( b3WorldId worldId, b3BodyId bodyId, b3FractureMaterial material,
									 const b3FractureDef* def );

B3_API int b3World_MakeVoxelBodyFracture( b3WorldId worldId, b3BodyId bodyId, b3FractureMaterial material,
										 const b3FractureDef* def );

B3_API void b3World_RemoveVoxelBodyFracture( b3WorldId worldId, b3BodyId bodyId );

B3_API bool b3World_IsFractureBody( b3WorldId worldId, b3BodyId bodyId );

B3_API b3FractureEvents b3World_GetFractureEvents( b3WorldId worldId );

B3_API void b3World_ApplyFractureColors( b3WorldId worldId, b3FractureColorMode mode );

B3_API int b3World_GetFractureDamage( b3WorldId worldId, float minDamage, b3FractureVoxelDamage* out, int capacity );

B3_API b3FractureStats b3World_GetFractureStats( b3WorldId worldId );

B3_API int b3World_GetFractureBodyCount( b3WorldId worldId );

B3_API int b3World_GetFractureVoxelCount( b3WorldId worldId );

/**@}*/
