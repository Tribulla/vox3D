// Impact-driven fracture for voxel and convex bodies. See include/box3d/fracture.h for the model.

#include "fracture.h"

#include "body.h"
#include "contact.h"
#include "container.h"
#include "core.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"
#include "voxel_shape.h"

#include "box3d/box3d.h"
#include "box3d/constants.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static const int b3F_face[6][3] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };

// Radius of a hemisphere with unit volume: cbrt( 3 / ( 2 pi ) )
#define B3F_CRATER_SCALE 0.78159f

// Impacts weaker than this fraction of the energy that crushes a voxel do no damage. Debris landing on a
// structure stays below it, so falling chips do not erode what they land on.
#define B3F_MIN_DAMAGE_UNITS 0.1f

// Largest chip thrown out of a crater, in voxels.
#define B3F_MAX_CHIP_VOXELS 4


static uint32_t b3F_mix32( uint32_t h )
{
	h ^= h >> 16;
	h *= 0x7feb352du;
	h ^= h >> 15;
	h *= 0x846ca68bu;
	h ^= h >> 16;
	return h;
}

static uint32_t b3F_hash3( int x, int y, int z, uint32_t seed )
{
	uint32_t h = (uint32_t)x * 73856093u ^ (uint32_t)y * 19349663u ^ (uint32_t)z * 83492791u ^ seed * 0x9E3779B9u;
	return b3F_mix32( h );
}

// [0, 1)
static float b3F_unit( uint32_t h )
{
	return (float)( h >> 8 ) * ( 1.0f / 16777216.0f );
}

static uint32_t b3F_fragmentColor( uint32_t serial )
{
	uint32_t h = b3F_mix32( serial * 2654435761u + 0x1234567u );
	return ( h & 0x7f7f7fu ) | 0x404040u;
}

// Per-cell toughness variation so crater edges are ragged rather than perfect spheres.
static float b3F_cellStrength( b3Vec3i c )
{
	return 0.8f + 0.4f * b3F_unit( b3F_hash3( c.x, c.y, c.z, 0x5bd1e995u ) );
}


typedef struct b3F_Voxel
{
	b3Vec3i cell;	// lattice cell in its body's frame
	int piece;		// owning piece, -1 when the slot is free
	int slot;		// index in the piece's member list
	uint32_t grain; // cracks only form between different grains
	float damage;	// accumulated impact damage; crushed at about 1
	uint32_t mark;	// scratch stamp
	int scratch;	// scratch value, valid while mark matches the current stamp
	uint32_t seedMark;
	int mat;
	uint8_t anchor;
	uint8_t broken; // severed face bonds, one bit per face
	uint8_t listed; // present in fw->damaged
} b3F_Voxel;

typedef struct b3F_Chunk
{
	b3HullData* hull; // owned, in the local frame of the body it was sliced in
	b3Vec3 centroid;
	float volume;
	float radius; // radius of a sphere with the same volume
	float damage;
	int mat;
	int piece; // -1 = destroyed
	int ifStart, ifCount;
	int scratch; // local index while its piece is being processed
	b3ShapeId shape;
	uint8_t anchor;
} b3F_Chunk;

typedef struct b3F_Interface
{
	int a, b;
	uint8_t broken;
} b3F_Interface;

enum
{
	b3F_kindVoxel = 0,
	b3F_kindChunk = 1,
};

typedef struct b3F_Piece
{
	b3BodyId body;
	b3ShapeId shape;		// voxel: the body's single shape; chunk: the intact hull (null after the first split)
	b3VoxelData* voxelData; // voxel: owned geometry, NULL when the shape is a single-voxel box
	b3Array( int ) members; // voxel or chunk ids
	int* grid;				// voxel: lattice -> voxel id over [gmin, gmin + gdim)
	b3Vec3i gmin, gdim;
	b3Vec3i origin; // voxel: lattice cell at the body origin
	uint32_t serial;
	uint32_t family; // shared by every piece split from the same original body
	uint32_t born;	 // fracture step the piece was created in
	int mat;
	int anchorCount;
	uint8_t kind;
	uint8_t active;
	uint8_t isStatic;
	uint8_t debris;
	uint8_t frozen; // takes no damage
	uint32_t drillPass; // in-step pass that drillCount belongs to
	int drillCount;		// voxels crushed in-step during that pass
} b3F_Piece;

typedef struct b3F_Impact
{
	b3Pos point;
	b3Vec3 pushDir; // direction of the impulse the struck piece received
	b3BodyId other;
	b3ShapeId otherShape; // in-step crushes: the impactor's shape
	float energy;
	float impulse;
	float speed;
	float exitSpeed; // in-step crushes: the impactor's approach speed after crushing
	int piece;
	uint32_t serial;
	int otherIsFracture;
	int crushed;
	int chips;		 // chip bodies thrown
	int chipVoxels;	 // voxels in those chips
	int drillStart;	 // in-step crushes: this impact's voxels in fw->drilled
	int drillCount;	 // in-step crushes: voxels already crushed during the step (0 for ordinary impacts)
	int order;
} b3F_Impact;

// A voxel in the path of an impactor, considered for in-step crushing.
typedef struct b3F_DrillCandidate
{
	int voxel;
	float key;	 // processing order: nearest first, then closest to the impactor's axis
	float reach; // how far the impactor's front must travel to touch the voxel, in voxels
	float cost;	 // energy that crushes the voxel
} b3F_DrillCandidate;

typedef struct b3F_Touch
{
	int voxel;
	int impact; // impact that added the most damage
	float best;
	float extra;   // this step's crack-only damage: impact energy beyond the body's crush budget
	uint8_t state; // 0 intact, 1 crushed to dust, 3 crushed into a chip
} b3F_Touch;

typedef struct b3F_DebrisRef
{
	int piece;
	uint32_t serial;
} b3F_DebrisRef;

typedef struct b3F_Motion
{
	b3WorldTransform xf;
	b3Pos center;
	b3Vec3 v, w;
	float gravityScale, linearDamping, angularDamping;
	bool isStatic;
} b3F_Motion;

b3DeclareArrayNative( b3F_Voxel );
b3DeclareArrayNative( b3F_Chunk );
b3DeclareArrayNative( b3F_Interface );
b3DeclareArrayNative( b3F_Piece );
b3DeclareArrayNative( b3F_Impact );
b3DeclareArrayNative( b3F_DrillCandidate );
b3DeclareArrayNative( b3F_Touch );
b3DeclareArrayNative( b3F_DebrisRef );
b3DeclareArrayNative( b3FractureMaterial );
b3DeclareArrayNative( b3FractureEvent );
b3DeclareArrayNative( b3Vec3i );
b3DeclareArrayNative( b3Vec3 );
b3DeclareArrayNative( float );

typedef struct b3FractureWorld
{
	b3WorldId worldId;
	float voxel;
	b3FractureTuning tuning;
	b3FractureColorMode colorMode;
	uint32_t stamp;
	uint32_t serialCounter;
	uint32_t familyCounter;
	uint32_t frame;

	b3Array( b3F_Voxel ) voxels;
	b3Array( int ) freeVoxels;
	b3Array( b3F_Piece ) pieces;
	b3Array( int ) freePieces;
	b3Array( b3FractureMaterial ) materials;
	b3Array( b3F_Chunk ) chunks;
	b3Array( b3F_Interface ) interfaces;
	b3Array( int ) chunkIfList;
	b3Array( int ) bodyPiece; // body index -> piece, -1 when not a fracture body
	b3Array( b3F_DebrisRef ) debrisQueue;
	int debrisHead;
	b3Array( int ) damaged; // voxel ids with damage > 0 (may hold stale entries until pruned)

	b3Array( b3F_Impact ) impacts;
	b3Array( b3FractureEvent ) events;

	// In-step crushing (b3FractureWorld_PreSolve): impacts and voxels crushed during the solver step, handed to
	// the damage pass after the step for chips, cracks and splitting.
	b3Array( b3F_Impact ) drills;
	b3Array( int ) drilled; // crushed voxels: out of their piece and its shape, not freed yet
	b3Array( b3F_DrillCandidate ) drillCandidates;
	b3Array( b3Vec3i ) drillCells;
	uint32_t drillPass;
	uint64_t drillTicks;

	// scratch, reused every step
	b3Array( b3F_Touch ) touches;
	b3Array( int ) seeds;
	b3Array( int ) queue;
	b3Array( int ) uf;
	b3Array( int ) pending;
	b3Array( int ) rootIsland;
	b3Array( int ) islandStart;
	b3Array( int ) islandVox;
	b3Array( int ) fragStart;
	b3Array( int ) fragVox;
	b3Array( int ) fragKeep;
	b3Array( int ) clumpStart;
	b3Array( int ) clumpImpact;
	b3Array( int ) clumpVox;
	b3Array( b3Vec3 ) clumpShift;
	b3Array( int ) dust;
	b3Array( int ) tmp;
	b3Array( b3Vec3i ) cells;
	b3Array( float ) fscratch;
	b3Array( float ) fextra;

	int liveVoxels;
	int livePieces;
	int liveDebris;
	b3FractureStats stats;
	uint64_t splitTicks;
} b3FractureWorld;


b3FractureMaterial b3GetFractureMaterial( b3FractureMaterialType type )
{
	// density (kg/m^3), toughness (J/m^3), brittleness, grain size (voxels), grain jitter, restitution, friction, colour.
	// Densities are real, so voxels weigh what other Box3D bodies (default density 1000) expect. Impact energy
	// is the collision's kinetic energy. A body can lose at most tuning.maxCrushFraction of itself per hit; the
	// rest of a hard hit cracks it into grain-sized fragments. Crushed material becomes chips or dust.
	static const b3FractureMaterial table[] = {
		{ 2400.0f, 0.9e6f, 2.5f, { 4.0f, 4.0f, 4.0f }, 1.0f, 0.03f, 0.70f, 0x9E9E96 },	// concrete
		{ 1900.0f, 0.65e6f, 2.5f, { 4.0f, 2.0f, 2.0f }, 0.0f, 0.05f, 0.65f, 0xB35442 }, // brick: staggered blocks
		{ 2600.0f, 1.5e6f, 2.2f, { 5.0f, 5.0f, 5.0f }, 1.0f, 0.04f, 0.75f, 0x80808C },	// stone
		{ 700.0f, 0.3e6f, 2.8f, { 6.0f, 2.0f, 2.0f }, 0.5f, 0.10f, 0.60f, 0x8C6133 },	// wood: long splinters along x
		{ 2500.0f, 0.25e6f, 4.0f, { 3.0f, 3.0f, 3.0f }, 1.0f, 0.08f, 0.40f, 0x8CC7D9 }, // glass: shards
		{ 7800.0f, 1.2e7f, 1.0f, { 6.0f, 6.0f, 6.0f }, 1.0f, 0.20f, 0.45f, 0xB8BCCC },	// metal: dents, never cracks
	};
	int i = (int)type;
	if ( i < 0 || i >= (int)( sizeof( table ) / sizeof( table[0] ) ) )
	{
		i = 0;
	}
	return table[i];
}

b3FractureDef b3DefaultFractureDef( void )
{
	b3FractureDef def = { 0 };
	def.internalValue = B3_SECRET_COOKIE;
	return def;
}

b3FractureTuning b3DefaultFractureTuning( void )
{
	b3FractureTuning t = { 0 };
	t.strengthScale = 1.0f;
	t.impactSpeed = 2.0f;
	t.maxDamageRadius = 10.0f;
	t.maxCrushFraction = 0.15f;
	t.debrisFraction = 0.35f;
	t.maxChipsPerImpact = 6;
	t.ejectScale = 0.15f;
	t.maxEjectSpeed = 6.0f;
	t.penetration = 1.0f;
	t.minFragment = 8;
	t.maxDebris = 2000;
	t.debrisVoxels = 16;
	t.graceSteps = 20;
	t.maxImpactsPerStep = 256;
	t.fractureEnabled = true;
	return t;
}

static int b3F_internMaterial( b3FractureWorld* fw, const b3FractureMaterial* m )
{
	for ( int i = 0; i < fw->materials.count; ++i )
	{
		if ( memcmp( fw->materials.data + i, m, sizeof( b3FractureMaterial ) ) == 0 )
		{
			return i;
		}
	}
	b3Array_Push( fw->materials, *m );
	return fw->materials.count - 1;
}

// Grain id of a cell. Regular grains (jitter 0) are blocks with every other row offset by half a block,
// like brick courses. Otherwise the grain is the nearest feature point of a jittered grid (Voronoi).
static uint32_t b3F_grainOf( const b3FractureMaterial* m, b3Vec3i c, uint32_t seed )
{
	float gx = b3MaxFloat( m->grainSize.x, 0.5f );
	float gy = b3MaxFloat( m->grainSize.y, 0.5f );
	float gz = b3MaxFloat( m->grainSize.z, 0.5f );
	float px = ( c.x + 0.5f ) / gx, py = ( c.y + 0.5f ) / gy, pz = ( c.z + 0.5f ) / gz;
	int by = (int)floorf( py );

	if ( m->grainJitter <= 0.0f )
	{
		float stagger = ( by & 1 ) ? 0.5f : 0.0f;
		int bx = (int)floorf( px + stagger );
		int bz = (int)floorf( pz + stagger );
		return b3F_hash3( bx, by, bz, seed ) | 1u;
	}

	float jitter = b3MinFloat( m->grainJitter, 1.0f );
	int bx = (int)floorf( px ), bz = (int)floorf( pz );
	float best = FLT_MAX;
	uint32_t id = 1u;
	for ( int dz = -1; dz <= 1; ++dz )
	{
		for ( int dy = -1; dy <= 1; ++dy )
		{
			for ( int dx = -1; dx <= 1; ++dx )
			{
				int ix = bx + dx, iy = by + dy, iz = bz + dz;
				uint32_t h = b3F_hash3( ix, iy, iz, seed );
				float fx = ix + 0.5f + jitter * ( b3F_unit( h ) - 0.5f );
				float fy = iy + 0.5f + jitter * ( b3F_unit( b3F_mix32( h ^ 0x68bc21ebu ) ) - 0.5f );
				float fz = iz + 0.5f + jitter * ( b3F_unit( b3F_mix32( h ^ 0x02e5be93u ) ) - 0.5f );
				float d2 = ( px - fx ) * ( px - fx ) + ( py - fy ) * ( py - fy ) + ( pz - fz ) * ( pz - fz );
				if ( d2 < best )
				{
					best = d2;
					id = h;
				}
			}
		}
	}
	return id | 1u;
}


static b3FractureWorld* b3F_get( b3World* world )
{
	return (b3FractureWorld*)world->fractureWorld;
}

static b3FractureWorld* b3F_getOrCreate( b3World* world, b3WorldId worldId )
{
	b3FractureWorld* fw = b3F_get( world );
	if ( fw == NULL )
	{
		fw = (b3FractureWorld*)b3AllocZeroed( sizeof( b3FractureWorld ) );
		fw->worldId = worldId;
		fw->voxel = 1.0f;
		fw->tuning = b3DefaultFractureTuning();
		fw->colorMode = b3_fractureColorMaterial;
		world->fractureWorld = fw;
	}
	return fw;
}

static int b3F_allocVoxel( b3FractureWorld* fw )
{
	int v;
	if ( fw->freeVoxels.count > 0 )
	{
		v = b3Array_Pop( fw->freeVoxels );
	}
	else
	{
		b3F_Voxel zero = { 0 };
		b3Array_Push( fw->voxels, zero );
		v = fw->voxels.count - 1;
	}
	b3F_Voxel* vx = fw->voxels.data + v;
	uint8_t listed = vx->listed; // a stale entry may still sit in fw->damaged
	memset( vx, 0, sizeof( b3F_Voxel ) );
	vx->listed = listed;
	vx->piece = -1;
	fw->liveVoxels += 1;
	return v;
}

static void b3F_freeVoxel( b3FractureWorld* fw, int v )
{
	b3F_Voxel* vx = fw->voxels.data + v;
	B3_ASSERT( vx->piece != -2 );
	vx->piece = -2; // freed; distinct from -1 (allocated but unassigned) to catch double frees
	vx->damage = 0.0f;
	fw->liveVoxels -= 1;
	b3Array_Push( fw->freeVoxels, v );
}

static void b3F_setBodyPiece( b3FractureWorld* fw, b3BodyId body, int p )
{
	int index = body.index1 - 1;
	if ( index < 0 )
	{
		return;
	}
	while ( fw->bodyPiece.count <= index )
	{
		b3Array_Push( fw->bodyPiece, -1 );
	}
	fw->bodyPiece.data[index] = p;
}

static int b3F_pieceOfBody( const b3FractureWorld* fw, b3BodyId body )
{
	int index = body.index1 - 1;
	if ( index < 0 || index >= fw->bodyPiece.count )
	{
		return -1;
	}
	int p = fw->bodyPiece.data[index];
	if ( p < 0 )
	{
		return -1;
	}
	const b3F_Piece* P = fw->pieces.data + p;
	if ( P->active == 0 || B3_ID_EQUALS( P->body, body ) == false )
	{
		return -1;
	}
	return p;
}

// family 0 starts a new family (a new user body); splits pass the parent's family.
static int b3F_allocPiece( b3FractureWorld* fw, int kind, int mat, uint32_t family )
{
	int p;
	if ( fw->freePieces.count > 0 )
	{
		p = b3Array_Pop( fw->freePieces );
	}
	else
	{
		b3F_Piece zero = { 0 };
		b3Array_Push( fw->pieces, zero );
		p = fw->pieces.count - 1;
	}
	b3F_Piece* P = fw->pieces.data + p;
	b3Array_Clear( P->members ); // keeps the storage of a recycled slot
	P->body = b3_nullBodyId;
	P->shape = b3_nullShapeId;
	P->voxelData = NULL;
	P->grid = NULL;
	P->gmin = ( b3Vec3i ){ 0, 0, 0 };
	P->gdim = ( b3Vec3i ){ 0, 0, 0 };
	P->origin = ( b3Vec3i ){ 0, 0, 0 };
	P->serial = ++fw->serialCounter;
	P->family = family != 0 ? family : ++fw->familyCounter;
	P->born = fw->frame;
	P->mat = mat;
	P->anchorCount = 0;
	P->kind = (uint8_t)kind;
	P->active = 1;
	P->isStatic = 0;
	P->debris = 0;
	P->frozen = 0;
	P->drillPass = 0;
	P->drillCount = 0;
	fw->livePieces += 1;
	return p;
}

static void b3F_freeGrid( b3F_Piece* P )
{
	if ( P->grid != NULL )
	{
		size_t n = (size_t)P->gdim.x * (size_t)P->gdim.y * (size_t)P->gdim.z;
		b3Free( P->grid, n * sizeof( int ) );
		P->grid = NULL;
	}
}

// Destroys the body and the piece's own allocations. Members must have been freed or handed to other
// pieces by the caller.
static void b3F_releasePiece( b3FractureWorld* fw, int p )
{
	b3F_Piece* P = fw->pieces.data + p;
	if ( P->active == 0 )
	{
		return;
	}
	if ( P->debris )
	{
		fw->liveDebris -= 1;
	}
	int index = P->body.index1 - 1;
	if ( index >= 0 && index < fw->bodyPiece.count && fw->bodyPiece.data[index] == p )
	{
		fw->bodyPiece.data[index] = -1;
	}
	if ( b3Body_IsValid( P->body ) )
	{
		b3DestroyBody( P->body );
	}
	if ( P->voxelData != NULL )
	{
		b3DestroyVoxelData( P->voxelData ); // after the shape that references it is gone
		P->voxelData = NULL;
	}
	b3F_freeGrid( P );
	b3Array_Clear( P->members );
	P->body = b3_nullBodyId;
	P->shape = b3_nullShapeId;
	P->active = 0;
	P->debris = 0;
	fw->livePieces -= 1;
	b3Array_Push( fw->freePieces, p );
}

static void b3F_killChunk( b3FractureWorld* fw, int c )
{
	b3F_Chunk* ch = fw->chunks.data + c;
	ch->piece = -1;
	if ( ch->hull != NULL )
	{
		b3DestroyHull( ch->hull ); // the world keeps its own copy for live shapes
		ch->hull = NULL;
	}
}

// Free a piece's members and destroy it.
static void b3F_destroyPiece( b3FractureWorld* fw, int p )
{
	b3F_Piece* P = fw->pieces.data + p;
	if ( P->active == 0 )
	{
		return;
	}
	for ( int i = 0; i < P->members.count; ++i )
	{
		if ( P->kind == b3F_kindVoxel )
		{
			b3F_freeVoxel( fw, P->members.data[i] );
		}
		else
		{
			b3F_killChunk( fw, P->members.data[i] );
		}
	}
	b3Array_Clear( P->members );
	b3F_releasePiece( fw, p );
}


static int b3F_gridGet( const b3F_Piece* P, int x, int y, int z )
{
	unsigned ix = (unsigned)( x - P->gmin.x );
	unsigned iy = (unsigned)( y - P->gmin.y );
	unsigned iz = (unsigned)( z - P->gmin.z );
	if ( ix >= (unsigned)P->gdim.x || iy >= (unsigned)P->gdim.y || iz >= (unsigned)P->gdim.z )
	{
		return -1;
	}
	return P->grid[( (size_t)iz * (size_t)P->gdim.y + iy ) * (size_t)P->gdim.x + ix];
}

static void b3F_gridSet( b3F_Piece* P, b3Vec3i c, int v )
{
	size_t ix = (size_t)( c.x - P->gmin.x ), iy = (size_t)( c.y - P->gmin.y ), iz = (size_t)( c.z - P->gmin.z );
	B3_ASSERT( ix < (size_t)P->gdim.x && iy < (size_t)P->gdim.y && iz < (size_t)P->gdim.z );
	P->grid[( iz * (size_t)P->gdim.y + iy ) * (size_t)P->gdim.x + ix] = v;
}

static void b3F_buildGrid( b3FractureWorld* fw, b3F_Piece* P )
{
	b3F_freeGrid( P );
	int n = P->members.count;
	B3_ASSERT( n > 0 );
	b3Vec3i lo = fw->voxels.data[P->members.data[0]].cell, hi = lo;
	for ( int i = 1; i < n; ++i )
	{
		b3Vec3i c = fw->voxels.data[P->members.data[i]].cell;
		lo.x = c.x < lo.x ? c.x : lo.x;
		lo.y = c.y < lo.y ? c.y : lo.y;
		lo.z = c.z < lo.z ? c.z : lo.z;
		hi.x = c.x > hi.x ? c.x : hi.x;
		hi.y = c.y > hi.y ? c.y : hi.y;
		hi.z = c.z > hi.z ? c.z : hi.z;
	}
	P->gmin = lo;
	P->gdim = ( b3Vec3i ){ hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1 };
	size_t total = (size_t)P->gdim.x * (size_t)P->gdim.y * (size_t)P->gdim.z;
	P->grid = (int*)b3Alloc( total * sizeof( int ) );
	memset( P->grid, 0xff, total * sizeof( int ) ); // -1
	for ( int i = 0; i < n; ++i )
	{
		int v = P->members.data[i];
		b3F_gridSet( P, fw->voxels.data[v].cell, v );
	}
}

// Neighbour across face f if the bond is intact, else -1.
static int b3F_bonded( const b3F_Piece* P, const b3F_Voxel* vx, int f )
{
	if ( ( vx->broken >> f ) & 1u )
	{
		return -1;
	}
	return b3F_gridGet( P, vx->cell.x + b3F_face[f][0], vx->cell.y + b3F_face[f][1], vx->cell.z + b3F_face[f][2] );
}

// Convert a tick duration to milliseconds.
static float b3F_ticksToMs( uint64_t duration )
{
	return b3GetMilliseconds( b3GetTicks() - duration );
}

static void b3F_sever( b3FractureWorld* fw, int v, int f, int nv )
{
	fw->voxels.data[v].broken |= (uint8_t)( 1u << f );
	fw->voxels.data[nv].broken |= (uint8_t)( 1u << ( f ^ 1 ) );
}

static void b3F_removeMember( b3FractureWorld* fw, b3F_Piece* P, int v )
{
	b3F_Voxel* vx = fw->voxels.data + v;
	int index = vx->slot;
	B3_ASSERT( 0 <= index && index < P->members.count && P->members.data[index] == v );
	int last = P->members.data[P->members.count - 1];
	P->members.data[index] = last;
	fw->voxels.data[last].slot = index;
	P->members.count -= 1;
	b3F_gridSet( P, vx->cell, -1 );
	if ( vx->anchor )
	{
		P->anchorCount -= 1;
	}
}


static b3F_Motion b3F_captureMotion( b3BodyId body )
{
	b3F_Motion m;
	m.xf = b3Body_GetTransform( body );
	m.center = b3Body_GetWorldCenter( body );
	m.isStatic = b3Body_GetType( body ) == b3_staticBody;
	m.v = m.isStatic ? b3Vec3_zero : b3Body_GetLinearVelocity( body );
	m.w = m.isStatic ? b3Vec3_zero : b3Body_GetAngularVelocity( body );
	m.gravityScale = b3Body_GetGravityScale( body );
	m.linearDamping = b3Body_GetLinearDamping( body );
	m.angularDamping = b3Body_GetAngularDamping( body );
	return m;
}

static b3Vec3 b3F_pointVelocity( const b3F_Motion* m, b3Pos p )
{
	return b3Add( m->v, b3Cross( m->w, b3SubPos( p, m->center ) ) );
}

static uint32_t b3F_pieceColor( const b3FractureWorld* fw, const b3F_Piece* P )
{
	uint32_t c = fw->colorMode == b3_fractureColorFragment ? b3F_fragmentColor( P->serial ) : fw->materials.data[P->mat].color;
	return c != 0 ? c : 1u;
}

static b3ShapeDef b3F_shapeDef( const b3FractureWorld* fw, const b3F_Piece* P )
{
	const b3FractureMaterial* m = fw->materials.data + P->mat;
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = m->density;
	sd.baseMaterial.friction = m->friction;
	sd.baseMaterial.restitution = m->restitution;
	sd.baseMaterial.customColor = b3F_pieceColor( fw, P );
	sd.enableHitEvents = true; // impacts are read from the solver's hit-event flags
	return sd;
}

static void b3F_classifyDebris( b3FractureWorld* fw, int p )
{
	b3F_Piece* P = fw->pieces.data + p;
	if ( P->isStatic == 0 && P->members.count <= fw->tuning.debrisVoxels )
	{
		P->debris = 1;
		fw->liveDebris += 1;
		b3F_DebrisRef ref = { p, P->serial };
		b3Array_Push( fw->debrisQueue, ref );
	}
}

// Create the body for a voxel piece whose members are already assigned. The body origin is placed at the
// centre of the first member's cell, at world position originPos.
static void b3F_createVoxelBody( b3FractureWorld* fw, int p, b3Quat q, b3Pos originPos, b3Vec3 originVelocity,
								 b3Vec3 angularVelocity, const b3F_Motion* parent )
{
	b3F_Piece* P = fw->pieces.data + p;
	int n = P->members.count;
	B3_ASSERT( n > 0 );
	P->origin = fw->voxels.data[P->members.data[0]].cell;
	P->isStatic = P->anchorCount > 0 ? 1 : 0;

	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = P->isStatic ? b3_staticBody : b3_dynamicBody;
	bd.position = originPos;
	bd.rotation = q;
	if ( P->isStatic == 0 )
	{
		bd.linearVelocity = originVelocity;
		bd.angularVelocity = angularVelocity;
	}
	if ( parent != NULL )
	{
		bd.gravityScale = parent->gravityScale;
		bd.linearDamping = parent->linearDamping;
		bd.angularDamping = parent->angularDamping;
	}
	b3BodyId body = b3CreateBody( fw->worldId, &bd );
	b3ShapeDef sd = b3F_shapeDef( fw, P );

	if ( n == 1 )
	{
		// A lone voxel collides as a plain box: cheaper than a one-cell voxel shape.
		float h = 0.5f * fw->voxel;
		b3BoxHull box = b3MakeBoxHull( h, h, h );
		P->shape = b3CreateHullShape( body, &sd, &box.base );
		P->voxelData = NULL;
	}
	else
	{
		b3Array_Resize( fw->cells, n );
		for ( int i = 0; i < n; ++i )
		{
			b3Vec3i c = fw->voxels.data[P->members.data[i]].cell;
			fw->cells.data[i] = ( b3Vec3i ){ c.x - P->origin.x, c.y - P->origin.y, c.z - P->origin.z };
		}
		P->voxelData = b3CreateVoxelData( fw->cells.data, n, fw->voxel );
		P->shape = b3CreateVoxelShape( body, &sd, P->voxelData );
	}

	P->body = body;
	b3F_setBodyPiece( fw, body, p );
	b3F_buildGrid( fw, P );
	b3F_classifyDebris( fw, p );
}

// World position of a cell centre in a body whose origin cell is origin.
static b3Pos b3F_cellWorld( const b3FractureWorld* fw, b3WorldTransform xf, b3Vec3i origin, b3Vec3i c )
{
	b3Vec3 local = { ( c.x - origin.x ) * fw->voxel, ( c.y - origin.y ) * fw->voxel, ( c.z - origin.z ) * fw->voxel };
	return b3TransformWorldPoint( xf, local );
}

// Move voxels (already removed from their old piece) into a new body. kick is added to the velocity, shift to
// the position.
static int b3F_spawnVoxelsShifted( b3FractureWorld* fw, const int* vox, int n, int mat, uint32_t family,
								   const b3F_Motion* parent, b3Vec3i parentOrigin, b3Vec3 kick, b3Vec3 shift )
{
	int p = b3F_allocPiece( fw, b3F_kindVoxel, mat, family );
	b3F_Piece* P = fw->pieces.data + p;
	b3Array_Append( P->members, vox, n );
	for ( int i = 0; i < n; ++i )
	{
		b3F_Voxel* vx = fw->voxels.data + vox[i];
		vx->piece = p;
		vx->slot = i;
		P->anchorCount += vx->anchor;
	}
	b3Pos originPos = b3F_cellWorld( fw, parent->xf, parentOrigin, fw->voxels.data[vox[0]].cell );
	b3Vec3 v = b3Add( b3F_pointVelocity( parent, originPos ), kick );
	b3F_createVoxelBody( fw, p, parent->xf.q, b3OffsetPos( originPos, shift ), v, parent->w, parent );
	fw->stats.splitCount += 1;
	return p;
}

static int b3F_spawnVoxels( b3FractureWorld* fw, const int* vox, int n, int mat, uint32_t family,
							const b3F_Motion* parent, b3Vec3i parentOrigin, b3Vec3 kick )
{
	return b3F_spawnVoxelsShifted( fw, vox, n, mat, family, parent, parentOrigin, kick, b3Vec3_zero );
}

// Chip velocity: chips spray sideways out of the crater and a little back out of the struck surface, never
// into the body they came from. pushDir is the impulse direction on the struck body (into it).
static b3Vec3 b3F_kick( const b3FractureWorld* fw, b3Pos from, b3Pos to, b3Vec3 pushDir, float speed, uint32_t seed )
{
	b3Vec3 d = b3SubPos( to, from );
	b3Vec3 side = b3MulSub( d, b3Dot( d, pushDir ), pushDir );
	float len = b3Length( side );
	side = len > 1e-4f ? b3MulSV( 1.0f / len, side ) : b3Vec3_zero;
	b3Vec3 dir = b3Normalize( b3MulSub( side, 0.5f, pushDir ) );
	float jitter = 0.5f + 0.5f * b3F_unit( b3F_mix32( seed ) );
	float s = b3MinFloat( fw->tuning.ejectScale * speed, fw->tuning.maxEjectSpeed ) * jitter;
	return b3MulSV( s, dir );
}


// Add cells as voxel bodies, one per connected group. The centre of cell c is at xf * ((c + shift) * voxel):
// shift is 0.5 for the public lattice (cell c spans [c, c + 1] * voxel) and 0 for b3_voxelShape cells.
static int b3F_addVoxels( b3FractureWorld* fw, const b3Vec3i* cells, int count, const b3FractureMaterial* material,
						  const b3FractureDef* def, b3WorldTransform xf, float shift, const b3F_Motion* motion )
{
	if ( count <= 0 )
	{
		return 0;
	}
	int mat = b3F_internMaterial( fw, material );
	uint32_t grainSeed = b3F_mix32( (uint32_t)mat * 0x27d4eb2du + 17u );
	uint32_t family = ++fw->familyCounter;

	// Dense scratch lattice over the input bounds: dedupes cells and finds connected groups.
	b3Vec3i lo = cells[0], hi = cells[0];
	for ( int i = 1; i < count; ++i )
	{
		lo.x = cells[i].x < lo.x ? cells[i].x : lo.x;
		lo.y = cells[i].y < lo.y ? cells[i].y : lo.y;
		lo.z = cells[i].z < lo.z ? cells[i].z : lo.z;
		hi.x = cells[i].x > hi.x ? cells[i].x : hi.x;
		hi.y = cells[i].y > hi.y ? cells[i].y : hi.y;
		hi.z = cells[i].z > hi.z ? cells[i].z : hi.z;
	}
	b3F_Piece scratch = { 0 };
	scratch.gmin = lo;
	scratch.gdim = ( b3Vec3i ){ hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1 };
	size_t total = (size_t)scratch.gdim.x * (size_t)scratch.gdim.y * (size_t)scratch.gdim.z;
	scratch.grid = (int*)b3Alloc( total * sizeof( int ) );
	memset( scratch.grid, 0xff, total * sizeof( int ) );

	b3Array_Clear( fw->tmp );
	for ( int i = 0; i < count; ++i )
	{
		if ( b3F_gridGet( &scratch, cells[i].x, cells[i].y, cells[i].z ) >= 0 )
		{
			continue; // duplicate
		}
		int v = b3F_allocVoxel( fw );
		b3F_Voxel* vx = fw->voxels.data + v;
		vx->cell = cells[i];
		vx->mat = mat;
		vx->grain = b3F_grainOf( material, cells[i], grainSeed );
		bool anchored = def->anchor != NULL ? def->anchor( cells[i], def->anchorContext ) : def->isStatic;
		vx->anchor = anchored ? 1 : 0;
		b3F_gridSet( &scratch, cells[i], v );
		b3Array_Push( fw->tmp, v );
	}

	// Connected groups
	uint32_t stamp = ++fw->stamp;
	int bodies = 0;
	int unique = fw->tmp.count;
	for ( int s = 0; s < unique; ++s )
	{
		int seed = fw->tmp.data[s];
		if ( fw->voxels.data[seed].mark == stamp )
		{
			continue;
		}
		b3Array_Clear( fw->queue );
		b3Array_Push( fw->queue, seed );
		fw->voxels.data[seed].mark = stamp;
		for ( int head = 0; head < fw->queue.count; ++head )
		{
			b3F_Voxel* vx = fw->voxels.data + fw->queue.data[head];
			for ( int f = 0; f < 6; ++f )
			{
				int nv = b3F_gridGet( &scratch, vx->cell.x + b3F_face[f][0], vx->cell.y + b3F_face[f][1],
									  vx->cell.z + b3F_face[f][2] );
				if ( nv >= 0 && fw->voxels.data[nv].mark != stamp )
				{
					fw->voxels.data[nv].mark = stamp;
					b3Array_Push( fw->queue, nv );
				}
			}
		}

		int p = b3F_allocPiece( fw, b3F_kindVoxel, mat, family );
		b3F_Piece* P = fw->pieces.data + p;
		b3Array_Append( P->members, fw->queue.data, fw->queue.count );
		for ( int i = 0; i < P->members.count; ++i )
		{
			b3F_Voxel* vx = fw->voxels.data + P->members.data[i];
			vx->piece = p;
			vx->slot = i;
			P->anchorCount += vx->anchor;
		}
		b3Vec3i c0 = fw->voxels.data[P->members.data[0]].cell;
		b3Vec3 local0 = { ( c0.x + shift ) * fw->voxel, ( c0.y + shift ) * fw->voxel, ( c0.z + shift ) * fw->voxel };
		b3Pos originPos = b3TransformWorldPoint( xf, local0 );
		b3Vec3 v = motion != NULL ? b3F_pointVelocity( motion, originPos ) : def->velocity;
		b3Vec3 w = motion != NULL ? motion->w : b3Vec3_zero;
		b3F_createVoxelBody( fw, p, xf.q, originPos, v, w, motion );
		bodies += 1;
	}

	b3Free( scratch.grid, total * sizeof( int ) );
	return bodies;
}

#define B3F_MAX_CLUSTERS 16

// How easily a piece absorbs impact energy: 1 / toughness, 0 if it cannot break.
static float b3F_compliance( const b3FractureWorld* fw, int p )
{
	float toughness = fw->materials.data[fw->pieces.data[p].mat].toughness;
	return toughness > 0.0f ? 1.0f / toughness : 0.0f;
}

typedef struct b3F_Cluster
{
	b3Vec3 first;	  // first point, relative to the contact's mid centre
	b3Vec3 offsetSum; // energy-weighted sum of points
	b3Vec3 normalSum; // impulse-weighted sum of normals (A toward B)
	float energy;
	float weight; // energy before any scaling, for the weighted point
	float impulse;
	float speed;
} b3F_Cluster;

static void b3F_gatherImpacts( b3World* world, b3FractureWorld* fw )
{
	b3Array_Clear( fw->impacts );
	float minSpeed = b3MaxFloat( fw->tuning.impactSpeed, 0.0f );
	float mergeRadius = 2.5f * fw->voxel;
	float mergeRadius2 = mergeRadius * mergeRadius;
	int eventCount = world->contactHitEvents.count;
	for ( int e = 0; e < eventCount; ++e )
	{
		const b3ContactHitEvent* ev = world->contactHitEvents.data + e;
		int contactIndex = ev->contactId.index1 - 1;
		if ( contactIndex < 0 || contactIndex >= world->contacts.count )
		{
			continue;
		}
		b3Contact* contact = world->contacts.data + contactIndex;
		if ( contact->setIndex == B3_NULL_INDEX || contact->generation != ev->contactId.generation )
		{
			continue;
		}

		b3Shape* shapeA = world->shapes.data + contact->shapeIdA;
		b3Shape* shapeB = world->shapes.data + contact->shapeIdB;
		b3Body* bodyA = world->bodies.data + shapeA->bodyId;
		b3Body* bodyB = world->bodies.data + shapeB->bodyId;
		b3BodyId idA = { bodyA->id + 1, world->worldId, bodyA->generation };
		b3BodyId idB = { bodyB->id + 1, world->worldId, bodyB->generation };
		int pA = b3F_pieceOfBody( fw, idA );
		int pB = b3F_pieceOfBody( fw, idB );
		if ( pA >= 0 && pB >= 0 )
		{
			// Pieces that just split apart are still touching along the crack. Hits between them in the
			// first few steps are separation, not impacts, and would otherwise set off chain reactions.
			const b3F_Piece* PA = fw->pieces.data + pA;
			const b3F_Piece* PB = fw->pieces.data + pB;
			uint32_t grace = fw->tuning.graceSteps > 0 ? (uint32_t)fw->tuning.graceSteps : 0u;
			if ( PA->family == PB->family && ( fw->frame - PA->born < grace || fw->frame - PB->born < grace ) )
			{
				continue;
			}
		}
		if ( pA >= 0 && fw->pieces.data[pA].frozen )
		{
			pA = -1;
		}
		if ( pB >= 0 && fw->pieces.data[pB].frozen )
		{
			pB = -1;
		}
		if ( pA < 0 && pB < 0 )
		{
			continue;
		}

		b3BodySim* simA = b3GetBodySim( world, bodyA );
		b3BodySim* simB = b3GetBodySim( world, bodyB );
		b3Pos midCenter = b3LerpPosition( simA->center, simB->center, 0.5f );

		// Gather the contact's points into clusters a couple of voxels across. A face hitting a face
		// produces many manifold points; splitting the energy over all of them would give many tiny dents
		// instead of one real impact. Points far apart (a long edge landing flat) stay separate impacts.
		b3F_Cluster clusters[B3F_MAX_CLUSTERS];
		int clusterCount = 0;
		for ( int m = 0; m < contact->manifoldCount; ++m )
		{
			const b3Manifold* manifold = contact->manifolds + m;
			for ( int k = 0; k < manifold->pointCount; ++k )
			{
				const b3ManifoldPoint* mp = manifold->points + k;
				float speed = -mp->normalVelocity;
				float impulse = mp->totalNormalImpulse;
				if ( speed < minSpeed || impulse <= 0.0f )
				{
					continue;
				}
				float energy = 0.5f * impulse * speed;
				b3Vec3 offset = b3Lerp( mp->anchorA, mp->anchorB, 0.5f ); // relative to midCenter

				int target = -1;
				float bestDist = mergeRadius2;
				for ( int c = 0; c < clusterCount; ++c )
				{
					float d2 = b3DistanceSquared( clusters[c].first, offset );
					if ( d2 < bestDist )
					{
						bestDist = d2;
						target = c;
					}
				}
				if ( target < 0 && clusterCount < B3F_MAX_CLUSTERS )
				{
					target = clusterCount++;
					clusters[target] = ( b3F_Cluster ){ 0 };
					clusters[target].first = offset;
				}
				else if ( target < 0 )
				{
					// out of slots: join the nearest cluster
					float nearest = FLT_MAX;
					for ( int c = 0; c < clusterCount; ++c )
					{
						float d2 = b3DistanceSquared( clusters[c].first, offset );
						if ( d2 < nearest )
						{
							nearest = d2;
							target = c;
						}
					}
				}
				b3F_Cluster* cl = clusters + target;
				cl->offsetSum = b3MulAdd( cl->offsetSum, energy, offset );
				cl->normalSum = b3MulAdd( cl->normalSum, impulse, manifold->normal );
				cl->energy += energy;
				cl->weight += energy;
				cl->impulse += impulse;
				cl->speed = b3MaxFloat( cl->speed, speed );
			}
		}

		// A collision cannot release more than its kinetic energy, 0.5 * reduced mass * v^2. The solver's
		// accumulated impulse overshoots that for fast, deep contacts (push-out and relax iterations), so
		// the clusters are scaled down to it.
		float invMassSum = simA->invMass + simB->invMass;
		if ( invMassSum > 0.0f && clusterCount > 0 )
		{
			float vmax = 0.0f, total = 0.0f;
			for ( int c = 0; c < clusterCount; ++c )
			{
				vmax = b3MaxFloat( vmax, clusters[c].speed );
				total += clusters[c].energy;
			}
			float available = 0.5f * vmax * vmax / invMassSum;
			if ( total > available )
			{
				float scale = available / total;
				for ( int c = 0; c < clusterCount; ++c )
				{
					clusters[c].energy *= scale;
				}
			}
		}

		// The energy lost in a collision is absorbed by both bodies, the weaker one taking more: shares go
		// with compliance (1 / toughness). A body that cannot break (not destructible, frozen, toughness <= 0)
		// is rigid and takes none, so a destructible body hitting it absorbs everything.
		float shareA = 1.0f, shareB = 1.0f;
		{
			float complianceA = pA >= 0 ? b3F_compliance( fw, pA ) : 0.0f;
			float complianceB = pB >= 0 ? b3F_compliance( fw, pB ) : 0.0f;
			float sum = complianceA + complianceB;
			if ( sum > 0.0f )
			{
				shareA = complianceA / sum;
				shareB = complianceB / sum;
			}
		}

		for ( int c = 0; c < clusterCount; ++c )
		{
			const b3F_Cluster* cl = clusters + c;
			b3F_Impact im = { 0 };
			im.point = b3OffsetPos( midCenter, b3MulSV( 1.0f / cl->weight, cl->offsetSum ) );
			im.impulse = cl->impulse;
			im.speed = cl->speed;
			b3Vec3 normal = b3Normalize( cl->normalSum ); // from A toward B

			if ( pA >= 0 && shareA > 0.0f )
			{
				// shape A receives -impulse * normal
				im.piece = pA;
				im.serial = fw->pieces.data[pA].serial;
				im.energy = shareA * cl->energy;
				im.pushDir = b3Neg( normal );
				im.other = idB;
				im.otherIsFracture = pB >= 0 || b3F_pieceOfBody( fw, idB ) >= 0;
				im.order = fw->impacts.count;
				b3Array_Push( fw->impacts, im );
			}
			if ( pB >= 0 && shareB > 0.0f )
			{
				im.piece = pB;
				im.serial = fw->pieces.data[pB].serial;
				im.energy = shareB * cl->energy;
				im.pushDir = normal;
				im.other = idA;
				im.otherIsFracture = pA >= 0 || b3F_pieceOfBody( fw, idA ) >= 0;
				im.order = fw->impacts.count;
				b3Array_Push( fw->impacts, im );
			}
		}
	}
}

// Contact points on crushed voxels get this separation. The solver then treats them as far apart: no push, no
// friction, no hit event.
#define B3F_DISABLED_SEPARATION 1.0e5f

// Most voxels one contact crushes in one step.
#define B3F_MAX_DRILL_VOXELS 512

// Largest block of cells searched for one impactor's path.
#define B3F_MAX_DRILL_REGION 65536

// Most shape points used for an impactor's outline. Shapes with more are left to the damage pass.
#define B3F_MAX_OUTLINE_POINTS 128

// A voxel is in the path when the impactor's outline overlaps it by more than this share of the impactor's
// rounding radius (at most B3F_DRILL_OVERLAP_MAX voxels). Cells it only grazes are tunnel walls: the contact normals
// there are nearly square to the path (see B3F_GRAZING), and the impactor slides past them.
#define B3F_DRILL_OVERLAP_SHARE 0.04f
#define B3F_DRILL_OVERLAP_MAX 0.02f
#define B3F_DRILL_OVERLAP_MIN 0.002f

// A contact normal this close to square to the impactor's path (cosine to the path below this) belongs to a tunnel
// wall it slides along.
#define B3F_GRAZING 0.3f

typedef struct b3F_Outline
{
	b3Vec3 points[B3F_MAX_OUTLINE_POINTS]; // relative to the impactor's centre of mass, in voxels
	int count;
	float radius; // in voxels
} b3F_Outline;

// Furthest extent of the impactor in direction u, from its centre.
static float b3F_outlineSupport( const b3F_Outline* outline, b3Vec3 u )
{
	float best = -FLT_MAX;
	for ( int i = 0; i < outline->count; ++i )
	{
		best = b3MaxFloat( best, b3Dot( outline->points[i], u ) );
	}
	return best + outline->radius;
}

static int b3F_compareDrill( const void* a, const void* b )
{
	const b3F_DrillCandidate* x = (const b3F_DrillCandidate*)a;
	const b3F_DrillCandidate* y = (const b3F_DrillCandidate*)b;
	if ( x->key != y->key )
	{
		return x->key < y->key ? -1 : 1;
	}
	return x->voxel - y->voxel;
}

static b3BodyState* b3F_awakeState( b3World* world, const b3Body* body )
{
	if ( body->setIndex != b3_awakeSet )
	{
		return NULL;
	}
	b3SolverSet* set = b3Array_Get( world->solverSets, b3_awakeSet );
	return set->bodyStates.data + body->localIndex;
}

// Crush what the impactor (body impactorIndex) can afford along its path into voxel piece p, through one contact.
static bool b3F_drillContact( b3World* world, b3FractureWorld* fw, b3Contact* contact, int p, int impactorIndex, float dt )
{
	b3F_Piece* P = fw->pieces.data + p;
	int struckIndex = P->body.index1 - 1;
	b3Shape* shapeA = world->shapes.data + contact->shapeIdA;
	b3Shape* shapeB = world->shapes.data + contact->shapeIdB;
	bool struckIsA = shapeA->bodyId == struckIndex;
	b3Shape* struckShape = struckIsA ? shapeA : shapeB;
	b3Shape* hitShape = struckIsA ? shapeB : shapeA;
	if ( struckShape->id != P->shape.index1 - 1 || struckShape->type != b3_voxelShape )
	{
		return false;
	}
	if ( hitShape->type != b3_sphereShape && hitShape->type != b3_capsuleShape && hitShape->type != b3_hullShape )
	{
		return false; // other impactor shapes are left to the damage pass
	}

	const b3FractureMaterial* mat = fw->materials.data + P->mat;
	float voxel = fw->voxel;
	float invVoxel = 1.0f / voxel;
	float voxelEnergy = mat->toughness * fw->tuning.strengthScale * voxel * voxel * voxel;
	if ( voxelEnergy <= 0.0f )
	{
		return false; // unbreakable
	}

	// A loose body shares the step's crush budget (maxCrushFraction of it) with the damage pass after the step:
	// once that is used up, the rest of the hit cracks it apart instead. Anchored bodies (walls, terrain) have no
	// such limit, so an impactor tunnels through them as far as its energy takes it.
	if ( P->drillPass != fw->drillPass )
	{
		P->drillPass = fw->drillPass;
		P->drillCount = 0;
	}
	int budget = P->members.count;
	if ( P->isStatic == 0 )
	{
		float fraction = b3MaxFloat( fw->tuning.maxCrushFraction, 0.0f );
		budget = (int)( fraction * (float)( P->members.count + P->drillCount ) ) - P->drillCount;
		budget = b3MinInt( budget, P->members.count - 1 );
	}
	budget = b3MinInt( budget, B3F_MAX_DRILL_VOXELS );
	if ( budget <= 0 )
	{
		return false;
	}

	b3Body* struck = world->bodies.data + struckIndex;
	b3Body* hitter = world->bodies.data + impactorIndex;
	b3BodySim* simW = b3GetBodySim( world, struck );
	b3BodySim* simI = b3GetBodySim( world, hitter );
	b3BodyState* stateW = b3F_awakeState( world, struck );
	b3BodyState* stateI = b3F_awakeState( world, hitter );
	if ( stateI == NULL || simI->invMass <= 0.0f )
	{
		return false;
	}
	float invMassW = stateW != NULL ? simW->invMass : 0.0f;
	float invMassSum = simI->invMass + invMassW;
	b3Vec3 vI = stateI->linearVelocity, wI = stateI->angularVelocity;
	b3Vec3 vW = stateW != NULL ? stateW->linearVelocity : b3Vec3_zero;
	b3Vec3 wW = stateW != NULL ? stateW->angularVelocity : b3Vec3_zero;

	// Contact points that close fast enough and are reached this step, and the direction they push into the
	// struck body.
	float minSpeed = b3MaxFloat( fw->tuning.impactSpeed, 0.0f );
	b3Vec3 normalSum = b3Vec3_zero, pointSum = b3Vec3_zero;
	float weightSum = 0.0f;
	for ( int m = 0; m < contact->manifoldCount; ++m )
	{
		const b3Manifold* manifold = contact->manifolds + m;
		b3Vec3 into = struckIsA ? b3Neg( manifold->normal ) : manifold->normal;
		for ( int k = 0; k < manifold->pointCount; ++k )
		{
			const b3ManifoldPoint* mp = manifold->points + k;
			b3Vec3 rW = struckIsA ? mp->anchorA : mp->anchorB;
			b3Vec3 rI = struckIsA ? mp->anchorB : mp->anchorA;
			b3Vec3 relative = b3Sub( b3Add( vI, b3Cross( wI, rI ) ), b3Add( vW, b3Cross( wW, rW ) ) );
			float approach = b3Dot( relative, into );
			if ( approach < minSpeed || mp->separation > approach * dt )
			{
				continue;
			}
			normalSum = b3MulAdd( normalSum, approach, into );
			pointSum = b3MulAdd( pointSum, approach, rW );
			weightSum += approach;
		}
	}
	if ( weightSum <= 0.0f )
	{
		return false;
	}
	// A roughly head-on hit crushes along the path of travel, so the hole runs straight and the impactor only
	// slows down. A glancing hit only spends its speed into the surface; the solver deflects the rest.
	b3Vec3 n = b3Normalize( normalSum );
	b3Vec3 relative = b3Sub( vI, vW );
	float speed = b3Length( relative );
	bool headOn = speed >= minSpeed && b3Dot( relative, n ) >= 0.7071f * speed;
	if ( headOn )
	{
		n = b3MulSV( 1.0f / speed, relative );
	}
	float vn = b3Dot( relative, n );
	if ( vn < minSpeed )
	{
		return headOn;
	}
	float energy = 0.5f * vn * vn / invMassSum;
	if ( energy < 0.05f * voxelEnergy )
	{
		return headOn; // cannot crush even a badly damaged voxel
	}

	// The impactor's outline in the struck body's lattice frame.
	b3ShapeProxy proxy = b3MakeShapeProxy( hitShape );
	if ( proxy.count <= 0 || proxy.count > B3F_MAX_OUTLINE_POINTS )
	{
		return headOn;
	}
	b3WorldTransform xfW = simW->transform;
	b3WorldTransform xfI = simI->transform;
	b3Vec3 originF = { (float)P->origin.x, (float)P->origin.y, (float)P->origin.z };
	b3Vec3 center = b3MulAdd( originF, invVoxel, b3InvTransformWorldPoint( xfW, simI->center ) );
	b3F_Outline outline;
	outline.count = proxy.count;
	outline.radius = proxy.radius * invVoxel;
	for ( int i = 0; i < proxy.count; ++i )
	{
		b3Pos onShape = b3TransformWorldPoint( xfI, proxy.points[i] );
		b3Vec3 lattice = b3MulAdd( originF, invVoxel, b3InvTransformWorldPoint( xfW, onShape ) );
		outline.points[i] = b3Sub( lattice, center );
	}
	float overlap = b3ClampFloat( B3F_DRILL_OVERLAP_SHARE * outline.radius, B3F_DRILL_OVERLAP_MIN, B3F_DRILL_OVERLAP_MAX );
	b3Vec3 nl = b3InvRotateVector( xfW.q, n );
	float front = b3F_outlineSupport( &outline, nl );
	float back = -b3F_outlineSupport( &outline, b3Neg( nl ) );
	float lateralBound = 0.0f;
	for ( int i = 0; i < outline.count; ++i )
	{
		b3Vec3 q = outline.points[i];
		lateralBound = b3MaxFloat( lateralBound, b3Length( b3MulSub( q, b3Dot( q, nl ), nl ) ) );
	}
	lateralBound += outline.radius;

	// Cells the impactor overlaps or sweeps into this step. Along the path, a cell spans halfN either side of
	// its centre; across it, a cell is in the way when the outline covers it by more than `overlap`.
	float reachMax = b3MinFloat( vn * dt * invVoxel, 16.0f ) + 0.5f;
	float halfN = 0.5f * ( fabsf( nl.x ) + fabsf( nl.y ) + fabsf( nl.z ) );
	b3Vec3 p0 = b3MulAdd( center, back - halfN, nl );
	b3Vec3 p1 = b3MulAdd( center, front + reachMax + halfN, nl );
	float pad = lateralBound + 1.0f;
	int x0 = b3MaxInt( (int)floorf( b3MinFloat( p0.x, p1.x ) - pad ), P->gmin.x );
	int y0 = b3MaxInt( (int)floorf( b3MinFloat( p0.y, p1.y ) - pad ), P->gmin.y );
	int z0 = b3MaxInt( (int)floorf( b3MinFloat( p0.z, p1.z ) - pad ), P->gmin.z );
	int x1 = b3MinInt( (int)ceilf( b3MaxFloat( p0.x, p1.x ) + pad ), P->gmin.x + P->gdim.x - 1 );
	int y1 = b3MinInt( (int)ceilf( b3MaxFloat( p0.y, p1.y ) + pad ), P->gmin.y + P->gdim.y - 1 );
	int z1 = b3MinInt( (int)ceilf( b3MaxFloat( p0.z, p1.z ) + pad ), P->gmin.z + P->gdim.z - 1 );
	if ( x1 < x0 || y1 < y0 || z1 < z0 )
	{
		return headOn;
	}
	if ( (int64_t)( x1 - x0 + 1 ) * ( y1 - y0 + 1 ) * ( z1 - z0 + 1 ) > B3F_MAX_DRILL_REGION )
	{
		return headOn; // a huge impactor: left to the damage pass
	}

	b3Array_Clear( fw->drillCandidates );
	for ( int z = z0; z <= z1; ++z )
	{
		for ( int y = y0; y <= y1; ++y )
		{
			for ( int x = x0; x <= x1; ++x )
			{
				int v = b3F_gridGet( P, x, y, z );
				if ( v < 0 )
				{
					continue;
				}
				b3Vec3 rel = { (float)x - center.x, (float)y - center.y, (float)z - center.z };
				float along = b3Dot( rel, nl );
				if ( along + halfN <= back || along - halfN >= front + reachMax )
				{
					continue; // behind the impactor, or out of reach this step
				}
				b3Vec3 lateral = b3MulSub( rel, along, nl );
				float off = b3Length( lateral );
				if ( off > 1.0e-4f )
				{
					b3Vec3 u = b3MulSV( 1.0f / off, lateral );
					float cellHalf = 0.5f * ( fabsf( u.x ) + fabsf( u.y ) + fabsf( u.z ) );
					if ( off - cellHalf > b3F_outlineSupport( &outline, u ) - overlap )
					{
						continue; // beside the path
					}
				}
				const b3F_Voxel* vx = fw->voxels.data + v;
				b3F_DrillCandidate c;
				c.voxel = v;
				c.reach = along - halfN - front;
				c.key = c.reach + 0.05f * off;
				c.cost = voxelEnergy * b3MaxFloat( b3F_cellStrength( vx->cell ) - vx->damage, 0.05f );
				b3Array_Push( fw->drillCandidates, c );
			}
		}
	}
	int candidateCount = fw->drillCandidates.count;
	if ( candidateCount == 0 )
	{
		return headOn;
	}
	qsort( fw->drillCandidates.data, (size_t)candidateCount, sizeof( b3F_DrillCandidate ), b3F_compareDrill );

	// Crush in order while the impactor can reach the next voxel and pay for it.
	float left = energy;
	int crushed = 0;
	for ( int i = 0; i < candidateCount && crushed < budget; ++i )
	{
		const b3F_DrillCandidate* c = fw->drillCandidates.data + i;
		float speedLeft = sqrtf( 2.0f * left * invMassSum );
		if ( c->reach > speedLeft * dt * invVoxel || c->cost > left )
		{
			break;
		}
		left -= c->cost;
		crushed += 1;
	}
	if ( crushed == 0 )
	{
		return headOn;
	}

	// Take the voxels out of the piece and its collision shape. The voxel records stay allocated until the damage
	// pass turns them into chips or dust.
	int drillStart = fw->drilled.count;
	b3Array_Clear( fw->drillCells );
	for ( int i = 0; i < crushed; ++i )
	{
		int v = fw->drillCandidates.data[i].voxel;
		b3F_Voxel* vx = fw->voxels.data + v;
		b3F_removeMember( fw, P, v );
		vx->piece = -1;
		b3Array_Push( fw->drilled, v );
		b3Vec3i rel = { vx->cell.x - P->origin.x, vx->cell.y - P->origin.y, vx->cell.z - P->origin.z };
		b3Array_Push( fw->drillCells, rel );
	}
	// A shape is never emptied during the step (collision code expects at least one cell). A piece crushed
	// completely keeps its last cell until the damage pass removes the body.
	int geometryCount = P->members.count == 0 ? crushed - 1 : crushed;
	b3Voxel_RemoveCells( (b3VoxelData*)struckShape->voxel, fw->drillCells.data, geometryCount );
	P->drillCount += crushed;

	// The impactor keeps the energy crushing did not use (scaled by tuning.penetration). The impulse acts on both
	// bodies, so momentum is conserved.
	float keep = b3ClampFloat( fw->tuning.penetration, 0.0f, 1.0f ) * left;
	float vnAfter = sqrtf( 2.0f * keep * invMassSum );
	float impulse = ( vn - vnAfter ) / invMassSum;
	stateI->linearVelocity = b3MulSub( stateI->linearVelocity, impulse * simI->invMass, n );
	if ( stateW != NULL && invMassW > 0.0f )
	{
		stateW->linearVelocity = b3MulAdd( stateW->linearVelocity, impulse * invMassW, n );
	}

	// Switch off the contact points on crushed voxels for this step.
	for ( int m = 0; m < contact->manifoldCount; ++m )
	{
		b3Manifold* manifold = contact->manifolds + m;
		b3Vec3 into = struckIsA ? b3Neg( manifold->normal ) : manifold->normal;
		int disabled = 0;
		for ( int k = 0; k < manifold->pointCount; ++k )
		{
			b3ManifoldPoint* mp = manifold->points + k;
			b3Vec3 rW = struckIsA ? mp->anchorA : mp->anchorB;
			b3Pos at = b3OffsetPos( simW->center, b3MulAdd( rW, 0.3f * voxel, into ) );
			b3Vec3 q = b3MulAdd( originF, invVoxel, b3InvTransformWorldPoint( xfW, at ) );
			b3Vec3i cell = { (int)floorf( q.x + 0.5f ) - P->origin.x, (int)floorf( q.y + 0.5f ) - P->origin.y,
							 (int)floorf( q.z + 0.5f ) - P->origin.z };
			bool gone = false;
			for ( int i = 0; i < crushed && gone == false; ++i )
			{
				b3Vec3i c = fw->drillCells.data[i];
				gone = c.x == cell.x && c.y == cell.y && c.z == cell.z;
			}
			if ( gone )
			{
				mp->separation = B3F_DISABLED_SEPARATION;
				mp->baseSeparation = B3F_DISABLED_SEPARATION;
				mp->normalImpulse = 0.0f;
				disabled += 1;
			}
		}
		if ( disabled == manifold->pointCount )
		{
			manifold->frictionImpulse = b3Vec3_zero;
			manifold->rollingImpulse = b3Vec3_zero;
			manifold->twistImpulse = 0.0f;
		}
	}

	b3F_Impact im = { 0 };
	im.point = b3OffsetPos( simW->center, b3MulSV( 1.0f / weightSum, pointSum ) );
	im.pushDir = n;
	im.other = ( b3BodyId ){ hitter->id + 1, world->worldId, hitter->generation };
	im.otherShape = ( b3ShapeId ){ hitShape->id + 1, world->worldId, hitShape->generation };
	im.energy = energy - left;
	im.impulse = impulse;
	im.speed = vn;
	im.exitSpeed = vnAfter;
	im.piece = p;
	im.serial = P->serial;
	im.crushed = crushed;
	im.drillStart = drillStart;
	im.drillCount = crushed;
	b3Array_Push( fw->drills, im );
	return headOn;
}

// An impactor drilling through a body slides along the walls of its hole. Where a wall only grazes it, the
// speculative contact (normal nearly square to the path, tilted a little at cell edges) would read the forward
// travel as closing in on the wall; around the whole hole those contacts wedge the impactor to a stop. Give these
// points room for the forward travel this step. Motion sideways into the wall is still resisted, and points
// already overlapping are left to the solver.
static void b3F_slideAlongWalls( b3World* world, b3Contact* contact, int impactorIndex, float dt )
{
	b3Shape* shapeA = world->shapes.data + contact->shapeIdA;
	bool impactorIsA = shapeA->bodyId == impactorIndex;
	int struckIndex = contact->edges[impactorIsA ? 1 : 0].bodyId;
	b3Body* hitter = world->bodies.data + impactorIndex;
	b3Body* struck = world->bodies.data + struckIndex;
	b3BodyState* stateI = b3F_awakeState( world, hitter );
	b3BodyState* stateW = b3F_awakeState( world, struck );
	if ( stateI == NULL )
	{
		return;
	}
	b3Vec3 vW = stateW != NULL ? stateW->linearVelocity : b3Vec3_zero;
	b3Vec3 wW = stateW != NULL ? stateW->angularVelocity : b3Vec3_zero;
	b3Vec3 travel = b3Sub( stateI->linearVelocity, vW );
	float speed = b3Length( travel );
	if ( speed <= 0.0f )
	{
		return;
	}
	b3Vec3 path = b3MulSV( 1.0f / speed, travel );
	for ( int m = 0; m < contact->manifoldCount; ++m )
	{
		b3Manifold* manifold = contact->manifolds + m;
		// into the struck body
		b3Vec3 into = impactorIsA ? manifold->normal : b3Neg( manifold->normal );
		float along = b3Dot( into, path );
		if ( along <= 0.0f || along >= B3F_GRAZING )
		{
			continue;
		}
		for ( int k = 0; k < manifold->pointCount; ++k )
		{
			b3ManifoldPoint* mp = manifold->points + k;
			if ( mp->separation < -B3_LINEAR_SLOP || mp->separation >= 0.5f * B3F_DISABLED_SEPARATION )
			{
				continue;
			}
			b3Vec3 rW = impactorIsA ? mp->anchorB : mp->anchorA;
			b3Vec3 wallVelocity = b3Add( vW, b3Cross( wW, rW ) );
			// only the closing speed that comes from travelling along the path
			float closing = b3Dot( b3Sub( b3Add( vW, b3MulSV( speed, path ) ), wallVelocity ), into );
			if ( closing > 0.0f )
			{
				// twice the travel: the solver re-measures separation every substep and must not run out of room
				// before the end of the step
				mp->separation += 2.0f * closing * dt + B3_LINEAR_SLOP;
			}
		}
	}
}

void b3FractureWorld_PreSolve( b3World* world, float dt )
{
	b3FractureWorld* fw = b3F_get( world );
	if ( fw == NULL )
	{
		return;
	}
	uint64_t ticks = b3GetTicks();
	fw->drillPass += 1;
	if ( fw->tuning.fractureEnabled == false || dt <= 0.0f )
	{
		fw->drillTicks = 0;
		return;
	}

	float minSpeed = b3MaxFloat( fw->tuning.impactSpeed, 0.0f );
	b3SolverSet* awakeSet = b3Array_Get( world->solverSets, b3_awakeSet );
	int awakeCount = awakeSet->bodySims.count; // fixed: no bodies are created during the step
	for ( int s = 0; s < awakeCount; ++s )
	{
		const b3BodySim* sim = awakeSet->bodySims.data + s;
		if ( sim->invMass <= 0.0f || b3LengthSquared( awakeSet->bodyStates.data[s].linearVelocity ) < minSpeed * minSpeed )
		{
			continue;
		}
		int bodyIndex = sim->bodyId;
		if ( bodyIndex < fw->bodyPiece.count && fw->bodyPiece.data[bodyIndex] >= 0 )
		{
			const b3F_Piece* self = fw->pieces.data + fw->bodyPiece.data[bodyIndex];
			if ( self->active && self->frozen == 0 && self->body.index1 - 1 == bodyIndex )
			{
				continue; // destructible impactors break too: left to the damage pass
			}
		}
		b3Body* body = world->bodies.data + bodyIndex;
		if ( body->type != b3_dynamicBody )
		{
			continue;
		}

		bool drilling = false;
		int key = body->headContactKey;
		while ( key != B3_NULL_INDEX )
		{
			int contactId = key >> 1;
			int edge = key & 1;
			b3Contact* contact = world->contacts.data + contactId;
			key = contact->edges[edge].nextKey;
			if ( ( contact->flags & b3_contactTouchingFlag ) == 0 || contact->setIndex != b3_awakeSet ||
				 contact->colorIndex == B3_NULL_INDEX || contact->manifoldCount == 0 )
			{
				continue;
			}
			int otherIndex = contact->edges[edge ^ 1].bodyId;
			int p = otherIndex < fw->bodyPiece.count ? fw->bodyPiece.data[otherIndex] : -1;
			if ( p < 0 )
			{
				continue;
			}
			const b3F_Piece* P = fw->pieces.data + p;
			if ( P->active == 0 || P->frozen || P->kind != b3F_kindVoxel || P->voxelData == NULL ||
				 P->body.index1 - 1 != otherIndex )
			{
				continue;
			}
			drilling = b3F_drillContact( world, fw, contact, p, bodyIndex, dt ) || drilling;
		}

		if ( drilling == false )
		{
			continue;
		}
		key = body->headContactKey;
		while ( key != B3_NULL_INDEX )
		{
			int contactId = key >> 1;
			int edge = key & 1;
			b3Contact* contact = world->contacts.data + contactId;
			key = contact->edges[edge].nextKey;
			if ( ( contact->flags & b3_contactTouchingFlag ) == 0 || contact->setIndex != b3_awakeSet ||
				 contact->colorIndex == B3_NULL_INDEX || contact->manifoldCount == 0 )
			{
				continue;
			}
			int otherIndex = contact->edges[edge ^ 1].bodyId;
			int p = otherIndex < fw->bodyPiece.count ? fw->bodyPiece.data[otherIndex] : -1;
			if ( p >= 0 && fw->pieces.data[p].active && fw->pieces.data[p].kind == b3F_kindVoxel )
			{
				b3F_slideAlongWalls( world, contact, bodyIndex, dt );
			}
		}
	}
	fw->drillTicks = b3GetTicks() - ticks;
}

static int b3F_compareEnergy( const void* a, const void* b )
{
	const b3F_Impact* x = (const b3F_Impact*)a;
	const b3F_Impact* y = (const b3F_Impact*)b;
	if ( ( x->drillCount > 0 ) != ( y->drillCount > 0 ) )
	{
		return x->drillCount > 0 ? -1 : 1; // in-step crushes always go through: their voxels wait for the damage pass
	}
	if ( x->energy != y->energy )
	{
		return x->energy > y->energy ? -1 : 1;
	}
	return x->order - y->order;
}

static int b3F_comparePiece( const void* a, const void* b )
{
	const b3F_Impact* x = (const b3F_Impact*)a;
	const b3F_Impact* y = (const b3F_Impact*)b;
	if ( x->piece != y->piece )
	{
		return x->piece - y->piece;
	}
	return b3F_compareEnergy( a, b );
}

static int b3F_find( int* uf, int i )
{
	while ( uf[i] != i )
	{
		uf[i] = uf[uf[i]];
		i = uf[i];
	}
	return i;
}

// Lockstep flood fill from all seeds at once (one FIFO, so every fill advances one layer at a time).
// Fills that meet are merged. A group whose fill runs dry while others are still growing is a detached
// island and has been fully enumerated. The search stops once a single group is still growing: that is
// the main part, which stays in the original body, and it is never walked in full.
// Results: fw->islandStart / fw->islandVox (island i owns islandVox[islandStart[i] .. islandStart[i+1])).
static int b3F_findIslands( b3FractureWorld* fw, b3F_Piece* P, const int* seeds, int seedCount )
{
	b3Array_Clear( fw->islandStart );
	b3Array_Clear( fw->islandVox );
	if ( seedCount < 2 )
	{
		return 0;
	}

	uint32_t stamp = ++fw->stamp;
	b3Array_Resize( fw->uf, seedCount );
	b3Array_Resize( fw->pending, seedCount );
	b3Array_Resize( fw->rootIsland, seedCount );
	int* uf = fw->uf.data;
	int* pending = fw->pending.data;
	int* rootIsland = fw->rootIsland.data;
	b3Array_Clear( fw->queue );

	for ( int i = 0; i < seedCount; ++i )
	{
		b3F_Voxel* vx = fw->voxels.data + seeds[i];
		vx->mark = stamp;
		vx->scratch = i;
		uf[i] = i;
		pending[i] = 1;
		rootIsland[i] = -1;
		b3Array_Push( fw->queue, seeds[i] );
	}

	int open = seedCount;
	int islandCount = 0;
	for ( int head = 0; head < fw->queue.count && open > 1; ++head )
	{
		int v = fw->queue.data[head];
		b3F_Voxel* vx = fw->voxels.data + v;
		int r = b3F_find( uf, vx->scratch );
		B3_ASSERT( rootIsland[r] < 0 );
		pending[r] -= 1;

		for ( int f = 0; f < 6; ++f )
		{
			int nv = b3F_bonded( P, vx, f );
			if ( nv < 0 )
			{
				continue;
			}
			b3F_Voxel* nvx = fw->voxels.data + nv;
			if ( nvx->mark != stamp )
			{
				nvx->mark = stamp;
				nvx->scratch = r;
				pending[r] += 1;
				b3Array_Push( fw->queue, nv );
			}
			else
			{
				int r2 = b3F_find( uf, nvx->scratch );
				if ( r2 != r )
				{
					// A finished island cannot touch an open fill: it would have reached it first.
					B3_ASSERT( rootIsland[r2] < 0 );
					uf[r2] = r;
					pending[r] += pending[r2];
					open -= 1;
				}
			}
		}

		if ( pending[r] == 0 && open > 1 )
		{
			rootIsland[r] = islandCount++;
			open -= 1;
		}
	}

	if ( islandCount == 0 )
	{
		return 0;
	}

	// Bucket every visited voxel of a finished island.
	b3Array_Resize( fw->islandStart, islandCount + 1 );
	int* start = fw->islandStart.data;
	memset( start, 0, (size_t)( islandCount + 1 ) * sizeof( int ) );
	int visited = fw->queue.count;
	for ( int i = 0; i < visited; ++i )
	{
		int island = rootIsland[b3F_find( uf, fw->voxels.data[fw->queue.data[i]].scratch )];
		if ( island >= 0 )
		{
			start[island + 1] += 1;
		}
	}
	for ( int i = 0; i < islandCount; ++i )
	{
		start[i + 1] += start[i];
	}
	b3Array_Resize( fw->islandVox, start[islandCount] );
	b3Array_Resize( fw->tmp, islandCount );
	for ( int i = 0; i < islandCount; ++i )
	{
		fw->tmp.data[i] = start[i];
	}
	for ( int i = 0; i < visited; ++i )
	{
		int v = fw->queue.data[i];
		int island = rootIsland[b3F_find( uf, fw->voxels.data[v].scratch )];
		if ( island >= 0 )
		{
			fw->islandVox.data[fw->tmp.data[island]++] = v;
		}
	}
	return islandCount;
}

// Islands smaller than minFragment that only cracked loose are glued back, across one crack, onto their
// biggest neighbour: another island or the main part that keeps the body. They enlarge a fragment instead of
// vanishing. Islands cut out by crushing alone have no neighbour left and stay small (and are destroyed).
// Results: fw->fragStart / fw->fragVox list the final fragments. Voxels glued to the main part are not listed
// and simply stay in the piece.
static int b3F_mergeSmallIslands( b3FractureWorld* fw, b3F_Piece* P, int islandCount, int minFragment )
{
	const int mainIndex = islandCount;
	const int* start = fw->islandStart.data;
	const int* vox = fw->islandVox.data;
	b3Array_Resize( fw->uf, islandCount + 1 );
	b3Array_Resize( fw->pending, islandCount + 1 );
	b3Array_Resize( fw->rootIsland, islandCount + 1 );
	int* parent = fw->uf.data;
	int* size = fw->pending.data;
	int* fragOf = fw->rootIsland.data;

	uint32_t stamp = ++fw->stamp;
	for ( int i = 0; i < islandCount; ++i )
	{
		parent[i] = i;
		size[i] = start[i + 1] - start[i];
		for ( int k = start[i]; k < start[i + 1]; ++k )
		{
			fw->voxels.data[vox[k]].mark = stamp;
			fw->voxels.data[vox[k]].scratch = i;
		}
	}
	parent[mainIndex] = mainIndex;
	size[mainIndex] = 1 << 28;

	for ( int pass = 0; pass < 4; ++pass )
	{
		bool changed = false;
		for ( int i = 0; i < islandCount; ++i )
		{
			if ( parent[i] != i || size[i] >= minFragment )
			{
				continue; // only small groups that are still their own root
			}
			int best = -1, bestSize = -1, bestVoxel = -1, bestFace = -1, bestNeighbor = -1;
			for ( int j = 0; j < islandCount; ++j )
			{
				if ( b3F_find( parent, j ) != i )
				{
					continue;
				}
				for ( int k = start[j]; k < start[j + 1]; ++k )
				{
					const b3F_Voxel* vx = fw->voxels.data + vox[k];
					for ( int f = 0; f < 6; ++f )
					{
						// raw adjacency: the bond across this face is broken, the neighbour is still there
						int nv = b3F_gridGet( P, vx->cell.x + b3F_face[f][0], vx->cell.y + b3F_face[f][1],
											  vx->cell.z + b3F_face[f][2] );
						if ( nv < 0 )
						{
							continue;
						}
						const b3F_Voxel* nvx = fw->voxels.data + nv;
						int target = nvx->mark == stamp ? b3F_find( parent, nvx->scratch ) : mainIndex;
						if ( target != i && size[target] > bestSize )
						{
							best = target;
							bestSize = size[target];
							bestVoxel = vox[k];
							bestFace = f;
							bestNeighbor = nv;
						}
					}
				}
			}
			if ( best >= 0 )
			{
				fw->voxels.data[bestVoxel].broken &= (uint8_t)~( 1u << bestFace );
				fw->voxels.data[bestNeighbor].broken &= (uint8_t)~( 1u << ( bestFace ^ 1 ) );
				parent[i] = best;
				size[best] += size[i];
				changed = true;
			}
		}
		if ( changed == false )
		{
			break;
		}
	}

	// Emit one fragment per remaining root, skipping everything glued to the main part.
	int fragCount = 0;
	for ( int i = 0; i < islandCount; ++i )
	{
		fragOf[i] = -1;
	}
	for ( int i = 0; i < islandCount; ++i )
	{
		int r = b3F_find( parent, i );
		if ( r != mainIndex && fragOf[r] < 0 )
		{
			fragOf[r] = fragCount++;
		}
	}
	b3Array_Resize( fw->fragStart, fragCount + 1 );
	int* fragStart = fw->fragStart.data;
	memset( fragStart, 0, (size_t)( fragCount + 1 ) * sizeof( int ) );
	for ( int i = 0; i < islandCount; ++i )
	{
		int r = b3F_find( parent, i );
		if ( r != mainIndex )
		{
			fragStart[fragOf[r] + 1] += start[i + 1] - start[i];
		}
	}
	for ( int f = 0; f < fragCount; ++f )
	{
		fragStart[f + 1] += fragStart[f];
	}
	b3Array_Resize( fw->fragVox, fragStart[fragCount] );
	int cursorCount = fragCount > 0 ? fragCount : 1;
	b3Array_Resize( fw->tmp, cursorCount );
	for ( int f = 0; f < fragCount; ++f )
	{
		fw->tmp.data[f] = fragStart[f];
	}
	for ( int i = 0; i < islandCount; ++i )
	{
		int r = b3F_find( parent, i );
		if ( r == mainIndex )
		{
			continue;
		}
		int f = fragOf[r];
		for ( int k = start[i]; k < start[i + 1]; ++k )
		{
			fw->fragVox.data[fw->tmp.data[f]++] = vox[k];
		}
	}
	return fragCount;
}

static void b3F_pushEvent( b3FractureWorld* fw, const b3F_Impact* im, b3BodyId body, int crushed, int fragments )
{
	b3FractureEvent ev;
	ev.bodyId = body;
	ev.point = im->point;
	ev.normal = im->pushDir;
	ev.energy = im->energy;
	ev.speed = im->speed;
	ev.crushedCount = crushed;
	ev.fragmentCount = fragments;
	b3Array_Push( fw->events, ev );
}

// Convex chunk bodies have no in-step pass: an impactor that breaks chunks gets back the speed of the energy it did
// not spend crushing (scaled by tuning.penetration), so it carries on through. Only the impactor is pushed, and it
// never leaves faster than it arrived.
static void b3F_chunkRefund( b3FractureWorld* fw, const b3F_Impact* im, float crushEnergy )
{
	if ( im->crushed <= 0 || im->otherIsFracture || fw->tuning.penetration <= 0.0f || im->energy <= 0.0f )
	{
		return;
	}
	if ( b3Body_IsValid( im->other ) == false || b3Body_GetType( im->other ) != b3_dynamicBody )
	{
		return;
	}
	float mass = b3Body_GetMass( im->other );
	if ( mass <= 0.0f )
	{
		return;
	}
	float spent = b3MinFloat( 1.0f, crushEnergy / im->energy );
	float keep = sqrtf( 1.0f - spent ) * b3MinFloat( fw->tuning.penetration, 1.0f );
	float along = b3Dot( b3Body_GetLinearVelocity( im->other ), im->pushDir );
	float dv = b3MinFloat( keep * im->impulse / mass, keep * im->speed - along );
	if ( dv > 0.0f )
	{
		b3Body_ApplyLinearImpulseToCenter( im->other, b3MulSV( mass * dv, im->pushDir ), true );
	}
}

// How far back, along im->pushDir from im->point, the impactor of an in-step crush now reaches (its rear).
// Voxels crushed in front of that are still inside it. FLT_MAX when the impactor is gone.
static float b3F_impactorRear( b3World* world, const b3F_Impact* im )
{
	if ( b3Shape_IsValid( im->otherShape ) == false )
	{
		return FLT_MAX;
	}
	b3Shape* shape = world->shapes.data + ( im->otherShape.index1 - 1 );
	b3ShapeProxy proxy = b3MakeShapeProxy( shape );
	b3WorldTransform xf = b3Body_GetTransform( im->other );
	float rear = FLT_MAX;
	for ( int i = 0; i < proxy.count; ++i )
	{
		b3Pos p = b3TransformWorldPoint( xf, proxy.points[i] );
		rear = b3MinFloat( rear, b3Dot( b3SubPos( p, im->point ), im->pushDir ) );
	}
	return rear - proxy.radius;
}

static void b3F_damageVoxelPiece( b3FractureWorld* fw, int p, b3F_Impact* impacts, int impactCount )
{
	b3F_Piece* P = fw->pieces.data + p;
	const b3FractureMaterial mat = fw->materials.data[P->mat];
	float voxelEnergy = mat.toughness * fw->tuning.strengthScale * fw->voxel * fw->voxel * fw->voxel;
	if ( voxelEnergy <= 0.0f )
	{
		return; // unbreakable
	}
	float brittle = b3MaxFloat( mat.brittleness, 1.0f );
	float crackLevel = 1.0f / ( brittle * brittle * brittle );
	float maxRadius = b3MaxFloat( fw->tuning.maxDamageRadius, 1.0f );
	float invVoxel = 1.0f / fw->voxel;

	b3F_Motion motion = b3F_captureMotion( P->body );
	uint32_t stamp = ++fw->stamp;
	b3Array_Clear( fw->touches );

	// Voxels already crushed during the step (b3FractureWorld_PreSolve). They are out of the piece and its shape;
	// here they become chips or dust, and loosen what they held.
	int drilledTotal = 0;
	for ( int i = 0; i < impactCount; ++i )
	{
		drilledTotal += impacts[i].drillCount;
	}

	// One step's impacts may crush at most maxCrushFraction of the body. Energy beyond that cracks the body
	// into fragments instead: a small body slamming into something hard breaks apart, it does not vanish.
	// Large bodies (walls, terrain) have a budget far above any crater, so nothing changes for them.
	float crushBudget =
		b3MaxFloat( fw->tuning.maxCrushFraction, 0.0f ) * (float)( P->members.count + drilledTotal ) - (float)drilledTotal;
	crushBudget = b3MaxFloat( crushBudget, 0.0f );

	// 1. Accumulate damage
	for ( int i = 0; i < impactCount; ++i )
	{
		b3F_Impact* im = impacts + i;
		bool drilled = im->drillCount > 0;
		float units = im->energy / voxelEnergy;
		if ( drilled )
		{
			fw->stats.impactCount += 1;
		}
		if ( units < B3F_MIN_DAMAGE_UNITS )
		{
			continue;
		}
		if ( drilled == false )
		{
			fw->stats.impactCount += 1;
		}

		// An in-step crush already spent its energy crushing; around the hole it only cracks.
		float crushUnits = drilled ? 0.0f : b3MinFloat( units, crushBudget );
		crushBudget -= crushUnits;
		float rcCrush = B3F_CRATER_SCALE * cbrtf( crushUnits );
		float rc3 = rcCrush * rcCrush * rcCrush;
		float rc = B3F_CRATER_SCALE * cbrtf( units );
		float extra3 = rc * rc * rc - rc3;
		float reach = b3MinFloat( rc * brittle + 1.0f, maxRadius );
		float reach2 = reach * reach;
		b3Vec3 local = b3InvTransformWorldPoint( motion.xf, im->point );
		b3Vec3 q = { local.x * invVoxel + P->origin.x, local.y * invVoxel + P->origin.y, local.z * invVoxel + P->origin.z };

		int x0 = (int)floorf( q.x - reach ), x1 = (int)ceilf( q.x + reach );
		int y0 = (int)floorf( q.y - reach ), y1 = (int)ceilf( q.y + reach );
		int z0 = (int)floorf( q.z - reach ), z1 = (int)ceilf( q.z + reach );
		x0 = x0 > P->gmin.x ? x0 : P->gmin.x;
		y0 = y0 > P->gmin.y ? y0 : P->gmin.y;
		z0 = z0 > P->gmin.z ? z0 : P->gmin.z;
		x1 = x1 < P->gmin.x + P->gdim.x - 1 ? x1 : P->gmin.x + P->gdim.x - 1;
		y1 = y1 < P->gmin.y + P->gdim.y - 1 ? y1 : P->gmin.y + P->gdim.y - 1;
		z1 = z1 < P->gmin.z + P->gdim.z - 1 ? z1 : P->gmin.z + P->gdim.z - 1;

		for ( int z = z0; z <= z1; ++z )
		{
			float dz = z - q.z;
			for ( int y = y0; y <= y1; ++y )
			{
				float dy = y - q.y;
				float dyz2 = dy * dy + dz * dz;
				if ( dyz2 > reach2 )
				{
					continue;
				}
				for ( int x = x0; x <= x1; ++x )
				{
					float dx = x - q.x;
					float d2 = dx * dx + dyz2;
					if ( d2 > reach2 )
					{
						continue;
					}
					int v = b3F_gridGet( P, x, y, z );
					if ( v < 0 )
					{
						continue;
					}
					// The nearest voxel gets exactly `units` damage, so a hit with one voxel's worth of energy
					// crushes about one voxel, the same price the in-step pass charges.
					float d = b3MaxFloat( sqrtf( d2 ), B3F_CRATER_SCALE );
					float invD3 = 1.0f / ( d * d * d );
					float add = rc3 * invD3;
					float extra = extra3 * invD3;
					b3F_Voxel* vx = fw->voxels.data + v;
					vx->damage += add;
					if ( vx->listed == 0 )
					{
						vx->listed = 1;
						b3Array_Push( fw->damaged, v );
					}
					if ( vx->mark != stamp )
					{
						vx->mark = stamp;
						vx->scratch = fw->touches.count;
						b3F_Touch t = { v, i, add + extra, extra, 0 };
						b3Array_Push( fw->touches, t );
					}
					else
					{
						b3F_Touch* t = fw->touches.data + vx->scratch;
						t->extra += extra;
						if ( add + extra > t->best )
						{
							t->best = add + extra;
							t->impact = i;
						}
					}
				}
			}
		}
	}

	int touchCount = fw->touches.count;
	if ( touchCount == 0 && drilledTotal == 0 )
	{
		return;
	}

	// 2. Crush
	int crushedCount = 0;
	for ( int t = 0; t < touchCount; ++t )
	{
		b3F_Touch* touch = fw->touches.data + t;
		b3F_Voxel* vx = fw->voxels.data + touch->voxel;
		if ( vx->damage >= b3F_cellStrength( vx->cell ) )
		{
			touch->state = 1;
			crushedCount += 1;
			impacts[touch->impact].crushed += 1;
		}
	}

	// 3. Crack: damaged neighbours in different grains separate
	uint32_t seedStamp = ++fw->stamp;
	b3Array_Clear( fw->seeds );
	int severed = 0;
	if ( crackLevel < 1.0f )
	{
		for ( int t = 0; t < touchCount; ++t )
		{
			b3F_Touch* touch = fw->touches.data + t;
			if ( touch->state != 0 )
			{
				continue;
			}
			int v = touch->voxel;
			b3F_Voxel* vx = fw->voxels.data + v;
			float crackA = vx->damage + touch->extra;
			if ( crackA < crackLevel )
			{
				continue;
			}
			for ( int f = 0; f < 6; ++f )
			{
				int nv = b3F_bonded( P, vx, f );
				if ( nv < 0 )
				{
					continue;
				}
				b3F_Voxel* nvx = fw->voxels.data + nv;
				if ( nvx->grain == vx->grain )
				{
					continue;
				}
				float crackB = nvx->damage;
				if ( nvx->mark == stamp )
				{
					const b3F_Touch* nt = fw->touches.data + nvx->scratch;
					if ( nt->state != 0 )
					{
						continue; // neighbour is crushed and goes anyway
					}
					crackB += nt->extra;
				}
				if ( 0.5f * ( crackA + crackB ) < crackLevel )
				{
					continue;
				}
				b3F_sever( fw, v, f, nv );
				severed += 1;
				if ( vx->seedMark != seedStamp )
				{
					vx->seedMark = seedStamp;
					b3Array_Push( fw->seeds, v );
				}
				if ( nvx->seedMark != seedStamp )
				{
					nvx->seedMark = seedStamp;
					b3Array_Push( fw->seeds, nv );
				}
			}
		}
	}

	if ( crushedCount == 0 && severed == 0 && drilledTotal == 0 )
	{
		return; // damage accumulated, nothing broke yet
	}

	uint64_t splitTicks = b3GetTicks();
	fw->stats.crushedCount += crushedCount + drilledTotal;
	b3Vec3i parentOrigin = P->origin;
	int parentMat = P->mat;
	uint32_t parentFamily = P->family;
	int minFragment = fw->tuning.minFragment > 1 ? fw->tuning.minFragment : 1;
	int strongest = 0; // impacts are sorted strongest first

	// 4. Chips: debrisFraction of the crushed volume flies off as small clumps; the rest of the crater is
	// destroyed. Each impact throws at most maxChipsPerImpact chips, so a big crater does not turn into a cloud
	// of bodies.
	float keepFraction = b3ClampFloat( fw->tuning.debrisFraction, 0.0f, 1.0f );
	int maxChips = fw->tuning.maxChipsPerImpact;
	b3Array_Clear( fw->dust );
	b3Array_Clear( fw->clumpStart );
	b3Array_Clear( fw->clumpImpact );
	b3Array_Clear( fw->clumpVox );
	b3Array_Clear( fw->clumpShift );
	for ( int t = 0; t < touchCount; ++t )
	{
		b3F_Touch* touch = fw->touches.data + t;
		if ( touch->state != 1 )
		{
			continue;
		}
		b3F_Impact* source = impacts + touch->impact;
		b3F_Voxel* vx = fw->voxels.data + touch->voxel;
		int voxelBudget = (int)( keepFraction * (float)source->crushed + 0.5f ) - source->chipVoxels;
		if ( voxelBudget <= 0 || ( maxChips >= 0 && source->chips >= maxChips ) )
		{
			continue;
		}
		if ( b3F_unit( b3F_hash3( vx->cell.x, vx->cell.y, vx->cell.z, fw->frame ) ) >= 0.5f )
		{
			continue; // spread the chips over the crater
		}
		int clumpMax = voxelBudget < B3F_MAX_CHIP_VOXELS ? voxelBudget : B3F_MAX_CHIP_VOXELS;
		source->chips += 1;
		touch->state = 3;
		int first = fw->clumpVox.count;
		b3Array_Push( fw->clumpStart, first );
		b3Array_Push( fw->clumpImpact, touch->impact );
		b3Array_Push( fw->clumpShift, b3Vec3_zero );
		b3Array_Push( fw->clumpVox, touch->voxel );
		for ( int head = first; head < fw->clumpVox.count && fw->clumpVox.count - first < clumpMax; ++head )
		{
			const b3F_Voxel* cv = fw->voxels.data + fw->clumpVox.data[head];
			for ( int f = 0; f < 6 && fw->clumpVox.count - first < clumpMax; ++f )
			{
				int nv = b3F_gridGet( P, cv->cell.x + b3F_face[f][0], cv->cell.y + b3F_face[f][1], cv->cell.z + b3F_face[f][2] );
				if ( nv < 0 || fw->voxels.data[nv].mark != stamp )
				{
					continue;
				}
				b3F_Touch* nt = fw->touches.data + fw->voxels.data[nv].scratch;
				if ( nt->state == 1 )
				{
					nt->state = 3;
					b3Array_Push( fw->clumpVox, nv );
				}
			}
		}
		source->chipVoxels += fw->clumpVox.count - first;
		// the chip is solid: clear the bonds between its voxels
		for ( int k = first; k < fw->clumpVox.count; ++k )
		{
			fw->voxels.data[fw->clumpVox.data[k]].broken = 0;
		}
	}

	// Voxels crushed during the step: debrisFraction of them fly as chips of adjacent voxels, the rest are dust.
	// A chip the impactor still overlaps is moved back behind it, so it does not spawn inside the impactor.
	if ( drilledTotal > 0 )
	{
		b3World* world = b3GetWorldFromId( fw->worldId );
		uint32_t chipStamp = ++fw->stamp;
		float cellHalf = 0.87f * fw->voxel; // half diagonal: a cell's reach in any direction
		for ( int i = 0; i < impactCount; ++i )
		{
			b3F_Impact* source = impacts + i;
			if ( source->drillCount == 0 )
			{
				continue;
			}
			const int* drilled = fw->drilled.data + source->drillStart;
			float rear = b3F_impactorRear( world, source );

			// stochastic rounding, so a single crushed voxel can still throw a chip
			float exact = keepFraction * (float)source->drillCount;
			int voxelBudget = (int)exact;
			if ( b3F_unit( b3F_mix32( (uint32_t)drilled[0] * 0x9E3779B9u ^ fw->frame ) ) < exact - (float)voxelBudget )
			{
				voxelBudget += 1;
			}

			for ( int k = 0; k < source->drillCount; ++k )
			{
				if ( voxelBudget <= 0 || ( maxChips >= 0 && source->chips >= maxChips ) )
				{
					break;
				}
				int v = drilled[k];
				if ( fw->voxels.data[v].mark == chipStamp )
				{
					continue;
				}
				int clumpMax = voxelBudget < B3F_MAX_CHIP_VOXELS ? voxelBudget : B3F_MAX_CHIP_VOXELS;
				int first = fw->clumpVox.count;
				fw->voxels.data[v].mark = chipStamp;
				b3Array_Push( fw->clumpVox, v );
				// grow along the crushed path: later voxels that share a face with the clump
				for ( int j = k + 1; j < source->drillCount && fw->clumpVox.count - first < clumpMax; ++j )
				{
					int w = drilled[j];
					b3F_Voxel* wx = fw->voxels.data + w;
					if ( wx->mark == chipStamp )
					{
						continue;
					}
					for ( int c = first; c < fw->clumpVox.count; ++c )
					{
						b3Vec3i a = fw->voxels.data[fw->clumpVox.data[c]].cell;
						int dist = abs( a.x - wx->cell.x ) + abs( a.y - wx->cell.y ) + abs( a.z - wx->cell.z );
						if ( dist == 1 )
						{
							wx->mark = chipStamp;
							b3Array_Push( fw->clumpVox, w );
							break;
						}
					}
				}

				// move the chip back out of the impactor if it still overlaps it
				float deepest = -FLT_MAX;
				for ( int c = first; c < fw->clumpVox.count; ++c )
				{
					b3F_Voxel* cx = fw->voxels.data + fw->clumpVox.data[c];
					cx->broken = 0; // the chip is solid
					b3Pos at = b3F_cellWorld( fw, motion.xf, parentOrigin, cx->cell );
					deepest = b3MaxFloat( deepest, b3Dot( b3SubPos( at, source->point ), source->pushDir ) + cellHalf );
				}
				b3Vec3 shift = b3Vec3_zero;
				if ( rear < FLT_MAX && deepest > rear )
				{
					shift = b3MulSV( -( deepest - rear + 0.05f * fw->voxel ), source->pushDir );
				}

				b3Array_Push( fw->clumpStart, first );
				b3Array_Push( fw->clumpImpact, i );
				b3Array_Push( fw->clumpShift, shift );
				int size = fw->clumpVox.count - first;
				voxelBudget -= size;
				source->chips += 1;
				source->chipVoxels += size;
			}
			for ( int k = 0; k < source->drillCount; ++k )
			{
				if ( fw->voxels.data[drilled[k]].mark != chipStamp )
				{
					b3Array_Push( fw->dust, drilled[k] );
				}
			}
		}
	}
	b3Array_Push( fw->clumpStart, fw->clumpVox.count );
	for ( int t = 0; t < touchCount; ++t )
	{
		if ( fw->touches.data[t].state == 1 )
		{
			b3Array_Push( fw->dust, fw->touches.data[t].voxel );
		}
	}

	// 5. Seeds next to crushed voxels, then take the crushed voxels out of the piece
	b3Array_Clear( fw->cells ); // cells to remove from the collision shape, relative to the origin
	for ( int t = 0; t < touchCount; ++t )
	{
		b3F_Touch* touch = fw->touches.data + t;
		if ( touch->state == 0 )
		{
			continue;
		}
		b3F_Voxel* vx = fw->voxels.data + touch->voxel;
		for ( int f = 0; f < 6; ++f )
		{
			int nv = b3F_gridGet( P, vx->cell.x + b3F_face[f][0], vx->cell.y + b3F_face[f][1], vx->cell.z + b3F_face[f][2] );
			if ( nv < 0 )
			{
				continue;
			}
			b3F_Voxel* nvx = fw->voxels.data + nv;
			if ( nvx->mark == stamp && fw->touches.data[nvx->scratch].state != 0 )
			{
				continue;
			}
			if ( nvx->seedMark != seedStamp )
			{
				nvx->seedMark = seedStamp;
				b3Array_Push( fw->seeds, nv );
			}
		}
	}
	for ( int i = 0; i < impactCount; ++i )
	{
		// what the voxels crushed during the step were holding on to
		for ( int k = 0; k < impacts[i].drillCount; ++k )
		{
			const b3F_Voxel* vx = fw->voxels.data + fw->drilled.data[impacts[i].drillStart + k];
			for ( int f = 0; f < 6; ++f )
			{
				int nv = b3F_gridGet( P, vx->cell.x + b3F_face[f][0], vx->cell.y + b3F_face[f][1], vx->cell.z + b3F_face[f][2] );
				if ( nv < 0 )
				{
					continue;
				}
				b3F_Voxel* nvx = fw->voxels.data + nv;
				if ( nvx->mark == stamp && fw->touches.data[nvx->scratch].state != 0 )
				{
					continue;
				}
				if ( nvx->seedMark != seedStamp )
				{
					nvx->seedMark = seedStamp;
					b3Array_Push( fw->seeds, nv );
				}
			}
		}
	}
	for ( int t = 0; t < touchCount; ++t )
	{
		b3F_Touch* touch = fw->touches.data + t;
		if ( touch->state == 0 )
		{
			continue;
		}
		b3F_Voxel* vx = fw->voxels.data + touch->voxel;
		b3Vec3i rel = { vx->cell.x - parentOrigin.x, vx->cell.y - parentOrigin.y, vx->cell.z - parentOrigin.z };
		b3Array_Push( fw->cells, rel );
		b3F_removeMember( fw, P, touch->voxel );
	}

	// 6. Islands that lost their connection. Small cracked-off bits are glued onto a neighbour first, so
	// fragments come out large. Bits cut out by crushing alone, with nothing left to glue to, are crater
	// debris: like crushed voxels, debrisFraction of them fly off as chips and the rest are destroyed.
	int islandCount = P->members.count > 0 ? b3F_findIslands( fw, P, fw->seeds.data, fw->seeds.count ) : 0;
	int fragCount = islandCount > 0 ? b3F_mergeSmallIslands( fw, P, islandCount, minFragment ) : 0;
	b3Array_Resize( fw->fragKeep, fragCount > 0 ? fragCount : 1 );
	for ( int i = 0; i < fragCount; ++i )
	{
		int s0 = fw->fragStart.data[i], s1 = fw->fragStart.data[i + 1];
		bool keep = true;
		if ( s1 - s0 < minFragment )
		{
			b3F_Impact* source = impacts + strongest;
			keep = ( maxChips < 0 || source->chips < maxChips ) &&
				   b3F_unit( b3F_mix32( (uint32_t)fw->fragVox.data[s0] * 0x9E3779B9u ^ fw->frame ) ) < keepFraction;
			source->chips += keep ? 1 : 0;
		}
		fw->fragKeep.data[i] = keep ? 1 : 0;
		for ( int k = s0; k < s1; ++k )
		{
			int v = fw->fragVox.data[k];
			b3F_Voxel* vx = fw->voxels.data + v;
			b3Vec3i rel = { vx->cell.x - parentOrigin.x, vx->cell.y - parentOrigin.y, vx->cell.z - parentOrigin.z };
			b3Array_Push( fw->cells, rel );
			b3F_removeMember( fw, P, v );
			if ( keep == false )
			{
				b3Array_Push( fw->dust, v );
			}
		}
	}

	// 7. Update the original body: carve its shape in place, or drop it if nothing is left.
	b3BodyId parentBody = P->body;
	if ( P->members.count == 0 )
	{
		b3F_releasePiece( fw, p );
		parentBody = b3_nullBodyId;
	}
	else
	{
		// Cells crushed during the step already left the shape's cell data; finish that edit here (bounds,
		// mass, contacts, waking) together with this pass's own cells.
		int ownCells = fw->cells.count;
		for ( int i = 0; i < impactCount; ++i )
		{
			for ( int k = 0; k < impacts[i].drillCount; ++k )
			{
				const b3F_Voxel* vx = fw->voxels.data + fw->drilled.data[impacts[i].drillStart + k];
				b3Vec3i rel = { vx->cell.x - parentOrigin.x, vx->cell.y - parentOrigin.y, vx->cell.z - parentOrigin.z };
				b3Array_Push( fw->cells, rel );
			}
		}
		if ( P->voxelData != NULL && ownCells > 0 )
		{
			b3VoxelShape_RemoveCells( P->shape, fw->cells.data, fw->cells.count );
		}
		else if ( P->voxelData != NULL && fw->cells.count > 0 )
		{
			b3World* world = b3GetWorldFromId( fw->worldId );
			b3FinishVoxelShapeEdit( world, world->shapes.data + ( P->shape.index1 - 1 ), fw->cells.data, fw->cells.count );
		}
		if ( P->isStatic && P->anchorCount == 0 )
		{
			b3Body_SetType( P->body, b3_dynamicBody );
			P->isStatic = 0;
		}
	}
	P = NULL; // spawning below may grow the piece array

	// 8. Spawn detached fragments and rubble. Fragments keep the parent's motion: kicking them would
	// slam them back into the structure and set off a chain of secondary breaks.
	const b3F_Impact* top = impacts + strongest;
	int fragments = 0;
	for ( int i = 0; i < fragCount; ++i )
	{
		if ( fw->fragKeep.data[i] == 0 )
		{
			continue;
		}
		int s0 = fw->fragStart.data[i], s1 = fw->fragStart.data[i + 1];
		b3Vec3 kick = b3Vec3_zero;
		if ( s1 - s0 < minFragment )
		{
			// a loose chip: spray it out like crater rubble
			int v0 = fw->fragVox.data[s0];
			b3Pos at = b3F_cellWorld( fw, motion.xf, parentOrigin, fw->voxels.data[v0].cell );
			kick = b3F_kick( fw, top->point, at, top->pushDir, top->speed, (uint32_t)v0 ^ fw->frame );
		}
		b3F_spawnVoxels( fw, fw->fragVox.data + s0, s1 - s0, parentMat, parentFamily, &motion, parentOrigin, kick );
		fragments += 1;
	}
	int clumpCount = fw->clumpStart.count - 1;
	for ( int i = 0; i < clumpCount; ++i )
	{
		int s0 = fw->clumpStart.data[i], s1 = fw->clumpStart.data[i + 1];
		int v0 = fw->clumpVox.data[s0];
		const b3F_Impact* source = impacts + fw->clumpImpact.data[i];
		b3Pos at = b3F_cellWorld( fw, motion.xf, parentOrigin, fw->voxels.data[v0].cell );
		b3Vec3 kick = b3F_kick( fw, source->point, at, source->pushDir, source->speed, (uint32_t)v0 ^ fw->frame );
		// Chips from an impactor's path trail it at half its remaining speed, behind it, so they do not block it.
		kick = b3MulAdd( kick, 0.5f * source->exitSpeed, source->pushDir );
		b3F_spawnVoxelsShifted( fw, fw->clumpVox.data + s0, s1 - s0, parentMat, parentFamily, &motion, parentOrigin, kick,
								fw->clumpShift.data[i] );
		fragments += 1;
	}
	for ( int i = 0; i < fw->dust.count; ++i )
	{
		b3F_freeVoxel( fw, fw->dust.data[i] );
	}

	// 9. Events
	for ( int i = 0; i < impactCount; ++i )
	{
		b3F_Impact* im = impacts + i;
		bool isTop = i == strongest;
		if ( im->crushed > 0 || ( isTop && ( fragments > 0 || severed > 0 ) ) )
		{
			b3F_pushEvent( fw, im, parentBody, im->crushed, isTop ? fragments : 0 );
		}
	}

	fw->splitTicks += b3GetTicks() - splitTicks;
}

#define B3F_MAX_SEEDS 64
#define B3F_MAX_CELL_PLANES 96
#define B3F_MAX_CELL_VERTS 64
#define B3F_NEIGHBOR_SEEDS 24 // bisector planes kept per cell (nearest seeds)

static float b3F_rand01( unsigned* state )
{
	unsigned x = *state ? *state : 0x9e3779b9u;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return ( x & 0xffffff ) / (float)0x1000000;
}

static b3Plane b3F_bisector( b3Vec3 si, b3Vec3 sj )
{
	b3Vec3 n = b3Sub( sj, si );
	float len = b3Length( n );
	b3Plane p;
	if ( len < 1e-9f )
	{
		p.normal = ( b3Vec3 ){ 1, 0, 0 };
		p.offset = 1e30f;
		return p;
	}
	n = b3MulSV( 1.0f / len, n );
	p.normal = n;
	p.offset = b3Dot( n, b3MulSV( 0.5f, b3Add( si, sj ) ) );
	return p;
}

static bool b3F_triSolve( b3Plane a, b3Plane b, b3Plane c, b3Vec3* out )
{
	b3Vec3 nbc = b3Cross( b.normal, c.normal );
	float det = b3Dot( a.normal, nbc );
	if ( fabsf( det ) < 1e-8f )
	{
		return false;
	}
	b3Vec3 nca = b3Cross( c.normal, a.normal );
	b3Vec3 nab = b3Cross( a.normal, b.normal );
	b3Vec3 num = b3Add( b3Add( b3MulSV( a.offset, nbc ), b3MulSV( b.offset, nca ) ), b3MulSV( c.offset, nab ) );
	*out = b3MulSV( 1.0f / det, num );
	return true;
}

// Area of the convex polygon formed by points lying in a plane.
static float b3F_polyArea( const b3Vec3* pts, int n, b3Vec3 normal )
{
	if ( n < 3 )
	{
		return 0.0f;
	}
	b3Vec3 ref = fabsf( normal.x ) < 0.9f ? ( b3Vec3 ){ 1, 0, 0 } : ( b3Vec3 ){ 0, 1, 0 };
	b3Vec3 u = b3Normalize( b3MulSub( ref, b3Dot( ref, normal ), normal ) );
	b3Vec3 v = b3Cross( normal, u );
	b3Vec3 c = b3Vec3_zero;
	for ( int i = 0; i < n; ++i )
	{
		c = b3Add( c, pts[i] );
	}
	c = b3MulSV( 1.0f / n, c );
	float px[B3F_MAX_CELL_VERTS], py[B3F_MAX_CELL_VERTS], ang[B3F_MAX_CELL_VERTS];
	int idx[B3F_MAX_CELL_VERTS];
	for ( int i = 0; i < n; ++i )
	{
		b3Vec3 d = b3Sub( pts[i], c );
		px[i] = b3Dot( d, u );
		py[i] = b3Dot( d, v );
		ang[i] = atan2f( py[i], px[i] );
		idx[i] = i;
	}
	for ( int a = 1; a < n; ++a )
	{
		int key = idx[a];
		float ka = ang[key];
		int j = a - 1;
		while ( j >= 0 && ang[idx[j]] > ka )
		{
			idx[j + 1] = idx[j];
			j--;
		}
		idx[j + 1] = key;
	}
	float area2 = 0.0f;
	for ( int i = 0; i < n; ++i )
	{
		int i0 = idx[i], i1 = idx[( i + 1 ) % n];
		area2 += px[i0] * py[i1] - px[i1] * py[i0];
	}
	return 0.5f * fabsf( area2 );
}

static int b3F_pushChunk( b3FractureWorld* fw, b3HullData* hull, int mat )
{
	float density = fw->materials.data[mat].density;
	b3MassData md = b3ComputeHullMass( hull, density > 0.0f ? density : 1.0f );
	b3F_Chunk chunk = { 0 };
	chunk.hull = hull;
	chunk.centroid = md.center;
	chunk.volume = md.mass / ( density > 0.0f ? density : 1.0f );
	chunk.radius = cbrtf( 3.0f * b3MaxFloat( chunk.volume, 1e-9f ) / ( 4.0f * B3_PI ) );
	chunk.mat = mat;
	chunk.piece = -1;
	b3Array_Push( fw->chunks, chunk );
	return fw->chunks.count - 1;
}

static int b3F_voronoiSlice( b3FractureWorld* fw, const b3HullData* srcHull, int seedCount, int mat, unsigned rngSeed,
							 int* outChunkIds )
{
	if ( seedCount > B3F_MAX_SEEDS )
	{
		seedCount = B3F_MAX_SEEDS;
	}
	const b3Vec3* hpoints = b3GetHullPoints( srcHull );
	int hpc = srcHull->vertexCount;
	const b3Plane* hplanes = b3GetHullPlanes( srcHull );
	int hfc = srcHull->faceCount;
	if ( hpc == 0 || hfc == 0 )
	{
		return 0;
	}

	b3Vec3 lo = hpoints[0], hi = hpoints[0];
	for ( int i = 1; i < hpc; ++i )
	{
		lo = b3Min( lo, hpoints[i] );
		hi = b3Max( hi, hpoints[i] );
	}
	float diag = b3Length( b3Sub( hi, lo ) );
	float eps = 1e-4f * ( diag > 1.0f ? diag : 1.0f );

	b3Vec3 seeds[B3F_MAX_SEEDS];
	int ns = 0;
	unsigned st = rngSeed;
	for ( int attempt = 0; attempt < seedCount * 60 && ns < seedCount; ++attempt )
	{
		b3Vec3 p = { lo.x + ( hi.x - lo.x ) * b3F_rand01( &st ), lo.y + ( hi.y - lo.y ) * b3F_rand01( &st ),
					 lo.z + ( hi.z - lo.z ) * b3F_rand01( &st ) };
		bool inside = true;
		for ( int f = 0; f < hfc; ++f )
		{
			if ( b3Dot( hplanes[f].normal, p ) > hplanes[f].offset - 0.01f * diag )
			{
				inside = false;
				break;
			}
		}
		if ( inside )
		{
			seeds[ns++] = p;
		}
	}
	if ( ns < 2 )
	{
		outChunkIds[0] = b3F_pushChunk( fw, b3CloneHull( srcHull ), mat );
		return 1;
	}

	b3Vec3* allVerts = (b3Vec3*)b3Alloc( (size_t)ns * B3F_MAX_CELL_VERTS * sizeof( b3Vec3 ) );
	int vcount[B3F_MAX_SEEDS];
	int cellChunk[B3F_MAX_SEEDS];
	int outCount = 0;

	for ( int i = 0; i < ns; ++i )
	{
		b3Plane cp[B3F_MAX_CELL_PLANES];
		int np = 0;
		for ( int f = 0; f < hfc && np < B3F_MAX_CELL_PLANES; ++f )
		{
			cp[np++] = hplanes[f];
		}
		int near[B3F_NEIGHBOR_SEEDS];
		float nearD[B3F_NEIGHBOR_SEEDS];
		int nn = 0;
		for ( int j = 0; j < ns; ++j )
		{
			if ( j == i )
			{
				continue;
			}
			float d = b3LengthSquared( b3Sub( seeds[j], seeds[i] ) );
			if ( nn < B3F_NEIGHBOR_SEEDS )
			{
				near[nn] = j;
				nearD[nn] = d;
				nn++;
			}
			else
			{
				int worst = 0;
				for ( int k = 1; k < nn; ++k )
				{
					if ( nearD[k] > nearD[worst] )
					{
						worst = k;
					}
				}
				if ( d < nearD[worst] )
				{
					near[worst] = j;
					nearD[worst] = d;
				}
			}
		}
		for ( int k = 0; k < nn && np < B3F_MAX_CELL_PLANES; ++k )
		{
			cp[np++] = b3F_bisector( seeds[i], seeds[near[k]] );
		}

		b3Vec3 verts[B3F_MAX_CELL_VERTS];
		int nv = 0;
		for ( int a = 0; a < np && nv < B3F_MAX_CELL_VERTS; ++a )
		{
			for ( int b = a + 1; b < np && nv < B3F_MAX_CELL_VERTS; ++b )
			{
				for ( int c = b + 1; c < np && nv < B3F_MAX_CELL_VERTS; ++c )
				{
					b3Vec3 x;
					if ( !b3F_triSolve( cp[a], cp[b], cp[c], &x ) )
					{
						continue;
					}
					bool ok = true;
					for ( int k = 0; k < np; ++k )
					{
						if ( b3Dot( cp[k].normal, x ) > cp[k].offset + eps )
						{
							ok = false;
							break;
						}
					}
					if ( !ok )
					{
						continue;
					}
					bool dup = false;
					for ( int k = 0; k < nv; ++k )
					{
						if ( b3LengthSquared( b3Sub( verts[k], x ) ) < eps * eps )
						{
							dup = true;
							break;
						}
					}
					if ( !dup )
					{
						verts[nv++] = x;
					}
				}
			}
		}

		cellChunk[i] = -1;
		vcount[i] = 0;
		if ( nv >= 4 )
		{
			b3HullData* hull = b3CreateHull( verts, nv, 64 );
			if ( hull != NULL )
			{
				cellChunk[i] = b3F_pushChunk( fw, hull, mat );
				outChunkIds[outCount++] = cellChunk[i];
				memcpy( allVerts + i * B3F_MAX_CELL_VERTS, verts, (size_t)nv * sizeof( b3Vec3 ) );
				vcount[i] = nv;
			}
		}
	}

	// Interfaces between cells that share a face
	for ( int i = 0; i < ns; ++i )
	{
		if ( cellChunk[i] < 0 )
		{
			continue;
		}
		for ( int j = i + 1; j < ns; ++j )
		{
			if ( cellChunk[j] < 0 )
			{
				continue;
			}
			b3Plane bij = b3F_bisector( seeds[i], seeds[j] );
			b3Vec3 fv[B3F_MAX_CELL_VERTS];
			int fn = 0;
			for ( int q = 0; q < vcount[i]; ++q )
			{
				b3Vec3 vv = allVerts[i * B3F_MAX_CELL_VERTS + q];
				if ( fabsf( b3Dot( bij.normal, vv ) - bij.offset ) < 4.0f * eps )
				{
					fv[fn++] = vv;
				}
			}
			if ( fn < 3 || b3F_polyArea( fv, fn, bij.normal ) <= eps * eps )
			{
				continue;
			}
			b3F_Interface iface = { cellChunk[i], cellChunk[j], 0 };
			b3Array_Push( fw->interfaces, iface );
		}
	}

	b3Free( allVerts, (size_t)ns * B3F_MAX_CELL_VERTS * sizeof( b3Vec3 ) );
	return outCount;
}

// Build adjacency lists for chunks [chunkBase, end) from interfaces [ifaceBase, end).
static void b3F_buildChunkAdjacency( b3FractureWorld* fw, int chunkBase, int ifaceBase )
{
	int nNew = fw->chunks.count - chunkBase;
	if ( nNew <= 0 )
	{
		return;
	}
	for ( int c = chunkBase; c < fw->chunks.count; ++c )
	{
		fw->chunks.data[c].ifCount = 0;
	}
	for ( int k = ifaceBase; k < fw->interfaces.count; ++k )
	{
		fw->chunks.data[fw->interfaces.data[k].a].ifCount += 1;
		fw->chunks.data[fw->interfaces.data[k].b].ifCount += 1;
	}
	int run = fw->chunkIfList.count;
	for ( int c = chunkBase; c < fw->chunks.count; ++c )
	{
		fw->chunks.data[c].ifStart = run;
		run += fw->chunks.data[c].ifCount;
		fw->chunks.data[c].ifCount = 0;
	}
	b3Array_Resize( fw->chunkIfList, run );
	for ( int k = ifaceBase; k < fw->interfaces.count; ++k )
	{
		b3F_Chunk* a = fw->chunks.data + fw->interfaces.data[k].a;
		fw->chunkIfList.data[a->ifStart + a->ifCount++] = k;
		b3F_Chunk* b = fw->chunks.data + fw->interfaces.data[k].b;
		fw->chunkIfList.data[b->ifStart + b->ifCount++] = k;
	}
}

static void b3F_addChunkShapes( b3FractureWorld* fw, int p, b3BodyId body )
{
	b3F_Piece* P = fw->pieces.data + p;
	b3ShapeDef sd = b3F_shapeDef( fw, P );
	sd.updateBodyMass = false;
	for ( int i = 0; i < P->members.count; ++i )
	{
		b3F_Chunk* ch = fw->chunks.data + P->members.data[i];
		ch->shape = b3CreateHullShape( body, &sd, ch->hull );
	}
	b3Body_ApplyMassFromShapes( body );
}

// Create the body of a chunk piece whose members are assigned. intactHull, when given, is one smooth hull
// used for collision until the first split.
static void b3F_createChunkBody( b3FractureWorld* fw, int p, b3WorldTransform xf, b3Vec3 originVelocity,
								 b3Vec3 angularVelocity, const b3F_Motion* parent, const b3HullData* intactHull )
{
	b3F_Piece* P = fw->pieces.data + p;
	P->isStatic = P->anchorCount > 0 ? 1 : 0;
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = P->isStatic ? b3_staticBody : b3_dynamicBody;
	bd.position = xf.p;
	bd.rotation = xf.q;
	if ( P->isStatic == 0 )
	{
		bd.linearVelocity = originVelocity;
		bd.angularVelocity = angularVelocity;
	}
	if ( parent != NULL )
	{
		bd.gravityScale = parent->gravityScale;
		bd.linearDamping = parent->linearDamping;
		bd.angularDamping = parent->angularDamping;
	}
	b3BodyId body = b3CreateBody( fw->worldId, &bd );
	P->body = body;
	b3F_setBodyPiece( fw, body, p );

	if ( intactHull != NULL )
	{
		b3ShapeDef sd = b3F_shapeDef( fw, P );
		P->shape = b3CreateHullShape( body, &sd, intactHull );
		for ( int i = 0; i < P->members.count; ++i )
		{
			fw->chunks.data[P->members.data[i]].shape = P->shape;
		}
	}
	else
	{
		P->shape = b3_nullShapeId;
		b3F_addChunkShapes( fw, p, body );
	}
	b3F_classifyDebris( fw, p );
}

static void b3F_assignChunks( b3FractureWorld* fw, int p, const int* ids, int n )
{
	b3F_Piece* P = fw->pieces.data + p;
	b3Array_Clear( P->members );
	b3Array_Append( P->members, ids, n );
	P->anchorCount = 0;
	for ( int i = 0; i < n; ++i )
	{
		b3F_Chunk* ch = fw->chunks.data + ids[i];
		ch->piece = p;
		P->anchorCount += ch->anchor;
	}
}

static void b3F_anchorChunks( b3FractureWorld* fw, const int* ids, int n, const b3FractureDef* def )
{
	for ( int i = 0; i < n; ++i )
	{
		b3F_Chunk* ch = fw->chunks.data + ids[i];
		bool a = def->isStatic;
		if ( def->anchor != NULL )
		{
			b3Vec3i cell = { (int)lroundf( ch->centroid.x ), (int)lroundf( ch->centroid.y ), (int)lroundf( ch->centroid.z ) };
			a = def->anchor( cell, def->anchorContext );
		}
		ch->anchor = a ? 1 : 0;
	}
}

static int b3F_addChunkBody( b3FractureWorld* fw, const b3HullData* srcHull, b3WorldTransform xf, int seedCount,
							 const b3FractureMaterial* material, const b3FractureDef* def, const b3F_Motion* motion )
{
	int mat = b3F_internMaterial( fw, material );
	int chunkBase = fw->chunks.count;
	int ifaceBase = fw->interfaces.count;
	int ids[B3F_MAX_SEEDS];
	unsigned rngSeed = (unsigned)( fw->chunks.count * 2654435761u ) ^ 0x1234567u;
	int n = b3F_voronoiSlice( fw, srcHull, seedCount, mat, rngSeed, ids );
	if ( n == 0 )
	{
		return -1;
	}
	b3F_buildChunkAdjacency( fw, chunkBase, ifaceBase );
	b3F_anchorChunks( fw, ids, n, def );

	int p = b3F_allocPiece( fw, b3F_kindChunk, mat, 0 );
	b3F_assignChunks( fw, p, ids, n );
	b3Vec3 v = motion != NULL ? motion->v : def->velocity;
	b3Vec3 w = motion != NULL ? motion->w : b3Vec3_zero;
	b3F_createChunkBody( fw, p, xf, v, w, motion, srcHull );
	return p;
}

static int b3F_addCompoundBody( b3FractureWorld* fw, const b3HullData* const* hulls, int hullCount, b3WorldTransform xf,
								const b3FractureMaterial* material, const b3FractureDef* def, const b3F_Motion* motion )
{
	if ( hullCount < 1 || hullCount > B3F_MAX_SEEDS )
	{
		return -1;
	}
	int mat = b3F_internMaterial( fw, material );
	int chunkBase = fw->chunks.count;
	int ifaceBase = fw->interfaces.count;
	int ids[B3F_MAX_SEEDS];
	int n = 0;
	for ( int i = 0; i < hullCount; ++i )
	{
		b3HullData* clone = b3CloneHull( hulls[i] );
		if ( clone != NULL )
		{
			ids[n++] = b3F_pushChunk( fw, clone, mat );
		}
	}
	if ( n == 0 )
	{
		return -1;
	}

	// Shapes whose bounds touch are bonded, so a hard hit can crack them apart like any other chunk boundary.
	b3AABB bounds[B3F_MAX_SEEDS];
	for ( int i = 0; i < n; ++i )
	{
		const b3HullData* hull = fw->chunks.data[ids[i]].hull;
		const b3Vec3* points = b3GetHullPoints( hull );
		b3AABB box = { points[0], points[0] };
		for ( int k = 1; k < hull->vertexCount; ++k )
		{
			box.lowerBound = b3Min( box.lowerBound, points[k] );
			box.upperBound = b3Max( box.upperBound, points[k] );
		}
		b3Vec3 margin = b3MulSV( 0.02f, b3Sub( box.upperBound, box.lowerBound ) );
		margin = b3Max( margin, ( b3Vec3 ){ 0.01f, 0.01f, 0.01f } );
		bounds[i] = ( b3AABB ){ b3Sub( box.lowerBound, margin ), b3Add( box.upperBound, margin ) };
	}
	for ( int i = 0; i < n; ++i )
	{
		for ( int j = i + 1; j < n; ++j )
		{
			if ( b3AABB_Overlaps( bounds[i], bounds[j] ) )
			{
				b3F_Interface iface = { ids[i], ids[j], 0 };
				b3Array_Push( fw->interfaces, iface );
			}
		}
	}
	b3F_buildChunkAdjacency( fw, chunkBase, ifaceBase );
	b3F_anchorChunks( fw, ids, n, def );

	int p = b3F_allocPiece( fw, b3F_kindChunk, mat, 0 );
	b3F_assignChunks( fw, p, ids, n );
	b3Vec3 v = motion != NULL ? motion->v : def->velocity;
	b3Vec3 w = motion != NULL ? motion->w : b3Vec3_zero;
	b3F_createChunkBody( fw, p, xf, v, w, motion, NULL );
	return p;
}

static void b3F_damageChunkPiece( b3FractureWorld* fw, int p, b3F_Impact* impacts, int impactCount )
{
	b3F_Piece* P = fw->pieces.data + p;
	const b3FractureMaterial mat = fw->materials.data[P->mat];
	float toughness = mat.toughness * fw->tuning.strengthScale;
	if ( toughness <= 0.0f )
	{
		return;
	}
	float brittle = b3MaxFloat( mat.brittleness, 1.0f );
	float crackLevel = 1.0f / ( brittle * brittle * brittle );
	b3F_Motion motion = b3F_captureMotion( P->body );
	int n = P->members.count;

	// Per member: impact that added the most damage, and that amount (negative once crushed), plus this step's
	// crack-only damage from energy beyond the crush budget.
	b3Array_Resize( fw->tmp, n );
	b3Array_Resize( fw->fscratch, n );
	b3Array_Resize( fw->fextra, n );
	float totalVolume = 0.0f;
	for ( int k = 0; k < n; ++k )
	{
		b3F_Chunk* ch = fw->chunks.data + P->members.data[k];
		ch->scratch = k;
		totalVolume += ch->volume;
		fw->tmp.data[k] = -1;
		fw->fscratch.data[k] = 0.0f;
		fw->fextra.data[k] = 0.0f;
	}

	// See b3F_damageVoxelPiece: one step crushes at most maxCrushFraction of the body; the rest cracks it.
	float crushBudget = b3MaxFloat( fw->tuning.maxCrushFraction, 0.0f ) * totalVolume;
	for ( int i = 0; i < impactCount; ++i )
	{
		b3F_Impact* im = impacts + i;
		float volume = im->energy / toughness;
		if ( volume < B3F_MIN_DAMAGE_UNITS * totalVolume / (float)n )
		{
			continue; // too weak to crush a tenth of an average chunk
		}
		float crushVolume = b3MinFloat( volume, crushBudget );
		crushBudget -= crushVolume;
		float rc3 = 3.0f * crushVolume / ( 2.0f * B3_PI ); // cubed crater radius, world units
		float extra3 = 3.0f * ( volume - crushVolume ) / ( 2.0f * B3_PI );
		b3Vec3 local = b3InvTransformWorldPoint( motion.xf, im->point );
		bool any = false;
		for ( int k = 0; k < n; ++k )
		{
			b3F_Chunk* ch = fw->chunks.data + P->members.data[k];
			float d = b3MaxFloat( b3Length( b3Sub( ch->centroid, local ) ), ch->radius );
			float invD3 = 1.0f / ( d * d * d );
			float add = rc3 * invD3;
			float extra = extra3 * invD3;
			if ( add + extra < 1e-4f )
			{
				continue;
			}
			any = true;
			ch->damage += add;
			fw->fextra.data[k] += extra;
			if ( add + extra > fw->fscratch.data[k] )
			{
				fw->fscratch.data[k] = add + extra;
				fw->tmp.data[k] = i;
			}
		}
		fw->stats.impactCount += any ? 1 : 0;
	}

	// Crush
	int crushedCount = 0;
	bool changed = false;
	for ( int k = 0; k < n; ++k )
	{
		int c = P->members.data[k];
		b3F_Chunk* ch = fw->chunks.data + c;
		float strength = 0.8f + 0.4f * b3F_unit( b3F_mix32( (uint32_t)c * 0x9E3779B9u + 7u ) );
		if ( ch->damage >= strength )
		{
			fw->fscratch.data[k] = -1.0f;
			crushedCount += 1;
			changed = true;
			if ( fw->tmp.data[k] >= 0 )
			{
				impacts[fw->tmp.data[k]].crushed += 1;
			}
		}
	}

	// Crack: a crushed chunk loses every interface; damaged neighbours separate
	for ( int k = 0; k < n; ++k )
	{
		int c = P->members.data[k];
		b3F_Chunk* ch = fw->chunks.data + c;
		for ( int t = 0; t < ch->ifCount; ++t )
		{
			b3F_Interface* I = fw->interfaces.data + fw->chunkIfList.data[ch->ifStart + t];
			if ( I->broken || I->a != c )
			{
				continue;
			}
			b3F_Chunk* other = fw->chunks.data + I->b;
			if ( other->piece != p )
			{
				continue;
			}
			bool crushed = fw->fscratch.data[k] < 0.0f || fw->fscratch.data[other->scratch] < 0.0f;
			float crack = 0.5f * ( ch->damage + fw->fextra.data[k] + other->damage + fw->fextra.data[other->scratch] );
			if ( crushed || crack >= crackLevel )
			{
				I->broken = 1;
				changed = true;
			}
		}
	}

	if ( changed == false )
	{
		return;
	}

	uint64_t splitTicks = b3GetTicks();
	fw->stats.crushedCount += crushedCount;

	// Components over intact interfaces, by local index
	b3Array_Resize( fw->uf, n );
	b3Array_Resize( fw->queue, n );
	int* label = fw->uf.data;
	for ( int k = 0; k < n; ++k )
	{
		label[k] = -1;
	}
	int compCount = 0;
	for ( int s = 0; s < n; ++s )
	{
		if ( label[s] >= 0 )
		{
			continue;
		}
		int sp = 0;
		fw->queue.data[sp++] = s;
		label[s] = compCount;
		while ( sp > 0 )
		{
			int k = fw->queue.data[--sp];
			int c = P->members.data[k];
			b3F_Chunk* ch = fw->chunks.data + c;
			for ( int t = 0; t < ch->ifCount; ++t )
			{
				b3F_Interface* I = fw->interfaces.data + fw->chunkIfList.data[ch->ifStart + t];
				if ( I->broken )
				{
					continue;
				}
				b3F_Chunk* other = fw->chunks.data + ( I->a == c ? I->b : I->a );
				if ( other->piece == p && label[other->scratch] < 0 )
				{
					label[other->scratch] = compCount;
					fw->queue.data[sp++] = other->scratch;
				}
			}
		}
		compCount += 1;
	}

	if ( compCount <= 1 )
	{
		fw->splitTicks += b3GetTicks() - splitTicks;
		return;
	}

	// The largest intact component keeps the body; an anchored one wins so a static base stays static.
	// A crushed chunk is always a component of its own (it lost every interface).
	b3Array_Resize( fw->pending, compCount );
	b3Array_Resize( fw->rootIsland, compCount );
	b3Array_Resize( fw->clumpStart, compCount );
	int* size = fw->pending.data;
	int* anchored = fw->rootIsland.data;
	int* crushedComp = fw->clumpStart.data;
	for ( int c = 0; c < compCount; ++c )
	{
		size[c] = 0;
		anchored[c] = 0;
		crushedComp[c] = 0;
	}
	for ( int k = 0; k < n; ++k )
	{
		size[label[k]] += 1;
		anchored[label[k]] += fw->chunks.data[P->members.data[k]].anchor;
		crushedComp[label[k]] |= fw->fscratch.data[k] < 0.0f ? 1 : 0;
	}
	int keep = -1;
	for ( int c = 0; c < compCount; ++c )
	{
		if ( crushedComp[c] )
		{
			continue;
		}
		bool better = keep < 0 || ( ( anchored[c] > 0 ) != ( anchored[keep] > 0 ) ? anchored[c] > 0 : size[c] > size[keep] );
		if ( better )
		{
			keep = c;
		}
	}
	uint32_t family = P->family;
	uint32_t parentSerial = P->serial;
	float keepFraction = b3ClampFloat( fw->tuning.debrisFraction, 0.0f, 1.0f );

	if ( keep < 0 )
	{
		// Everything was crushed: the body is pulverised.
		for ( int i = 0; i < impactCount; ++i )
		{
			if ( impacts[i].crushed > 0 || i == 0 )
			{
				b3F_pushEvent( fw, impacts + i, b3_nullBodyId, impacts[i].crushed, 0 );
			}
		}
		b3F_destroyPiece( fw, p );
		fw->splitTicks += b3GetTicks() - splitTicks;
		return;
	}

	// Snapshot ids and labels: the member list is rewritten below.
	b3Array_Resize( fw->islandVox, n );
	b3Array_Resize( fw->islandStart, n );
	memcpy( fw->islandVox.data, P->members.data, (size_t)n * sizeof( int ) );
	memcpy( fw->islandStart.data, label, (size_t)n * sizeof( int ) );
	const int* ids = fw->islandVox.data;
	const int* comp = fw->islandStart.data;

	// Update the original body: swap the intact hull for per-chunk hulls, or drop the departing hulls.
	b3BodyId body = P->body;
	bool wasIntact = B3_IS_NON_NULL( P->shape );
	if ( wasIntact )
	{
		b3DestroyShape( P->shape, false );
		P->shape = b3_nullShapeId;
	}
	else
	{
		for ( int k = 0; k < n; ++k )
		{
			if ( comp[k] != keep )
			{
				b3DestroyShape( fw->chunks.data[ids[k]].shape, false );
			}
		}
	}
	b3Array_Clear( fw->tmp );
	for ( int k = 0; k < n; ++k )
	{
		if ( comp[k] == keep )
		{
			b3Array_Push( fw->tmp, ids[k] );
		}
	}
	b3F_assignChunks( fw, p, fw->tmp.data, fw->tmp.count );
	if ( wasIntact )
	{
		b3F_addChunkShapes( fw, p, body );
	}
	else
	{
		b3Body_ApplyMassFromShapes( body );
	}
	P = fw->pieces.data + p;
	if ( P->isStatic && P->anchorCount == 0 )
	{
		b3Body_SetType( body, b3_dynamicBody );
		P->isStatic = 0;
	}
	P = NULL; // spawning below may grow the piece array

	// New bodies for the other components, sharing the original frame. Crushed chunks are pulverised
	// unless kept as rubble; fragments that cracked off keep the parent's motion, with no kick back
	// into the structure.
	const b3F_Impact* top = impacts;
	b3Vec3 originVelocity = b3F_pointVelocity( &motion, motion.xf.p );
	int fragments = 0;
	for ( int c = 0; c < compCount; ++c )
	{
		if ( c == keep )
		{
			continue;
		}
		b3Array_Clear( fw->tmp );
		b3Vec3 centroid = b3Vec3_zero;
		for ( int k = 0; k < n; ++k )
		{
			if ( comp[k] == c )
			{
				b3Array_Push( fw->tmp, ids[k] );
				centroid = b3Add( centroid, fw->chunks.data[ids[k]].centroid );
			}
		}
		b3Vec3 kick = b3Vec3_zero;
		if ( crushedComp[c] )
		{
			uint32_t h = b3F_mix32( (uint32_t)fw->tmp.data[0] * 0x9E3779B9u ^ parentSerial ^ fw->frame );
			if ( b3F_unit( h ) >= keepFraction )
			{
				for ( int k = 0; k < fw->tmp.count; ++k )
				{
					b3F_killChunk( fw, fw->tmp.data[k] );
				}
				continue;
			}
			centroid = b3MulSV( 1.0f / (float)fw->tmp.count, centroid );
			b3Pos at = b3TransformWorldPoint( motion.xf, centroid );
			kick = b3F_kick( fw, top->point, at, top->pushDir, top->speed, (uint32_t)fw->tmp.data[0] ^ fw->frame );
		}
		int q = b3F_allocPiece( fw, b3F_kindChunk, fw->chunks.data[fw->tmp.data[0]].mat, family );
		b3F_assignChunks( fw, q, fw->tmp.data, fw->tmp.count );
		b3F_createChunkBody( fw, q, motion.xf, b3Add( originVelocity, kick ), motion.w, &motion, NULL );
		fw->stats.splitCount += 1;
		fragments += 1;
	}

	float chunkEnergy = toughness * totalVolume / (float)n; // energy of an average crushed chunk
	for ( int i = 0; i < impactCount; ++i )
	{
		b3F_Impact* im = impacts + i;
		b3F_chunkRefund( fw, im, im->crushed * chunkEnergy );
		if ( im->crushed > 0 || i == 0 )
		{
			b3F_pushEvent( fw, im, body, im->crushed, i == 0 ? fragments : 0 );
		}
	}

	fw->splitTicks += b3GetTicks() - splitTicks;
}


static void b3F_cullDebris( b3FractureWorld* fw )
{
	int cap = fw->tuning.maxDebris;
	if ( cap > 0 )
	{
		int burst = 128; // spread big clean-ups over a few steps
		while ( fw->liveDebris > cap && fw->debrisHead < fw->debrisQueue.count && burst > 0 )
		{
			b3F_DebrisRef ref = fw->debrisQueue.data[fw->debrisHead++];
			b3F_Piece* P = fw->pieces.data + ref.piece;
			if ( P->active == 0 || P->serial != ref.serial || P->debris == 0 )
			{
				continue; // stale
			}
			b3F_destroyPiece( fw, ref.piece );
			burst -= 1;
		}
	}

	// Compact the queue: drop the consumed prefix and stale entries.
	if ( fw->debrisHead > 256 && 2 * fw->debrisHead > fw->debrisQueue.count )
	{
		int w = 0;
		for ( int r = fw->debrisHead; r < fw->debrisQueue.count; ++r )
		{
			b3F_DebrisRef ref = fw->debrisQueue.data[r];
			b3F_Piece* P = fw->pieces.data + ref.piece;
			if ( P->active && P->serial == ref.serial && P->debris )
			{
				fw->debrisQueue.data[w++] = ref;
			}
		}
		fw->debrisQueue.count = w;
		fw->debrisHead = 0;
	}
}

static void b3F_pruneDamaged( b3FractureWorld* fw )
{
	int w = 0;
	for ( int r = 0; r < fw->damaged.count; ++r )
	{
		int v = fw->damaged.data[r];
		b3F_Voxel* vx = fw->voxels.data + v;
		if ( vx->piece < 0 || vx->damage <= 0.0f )
		{
			vx->listed = 0;
			continue;
		}
		fw->damaged.data[w++] = v;
	}
	fw->damaged.count = w;
}

void b3FractureWorld_Step( b3World* world, float dt )
{
	B3_UNUSED( dt );
	b3FractureWorld* fw = b3F_get( world );
	if ( fw == NULL )
	{
		return;
	}
	uint64_t t0 = b3GetTicks();
	fw->frame += 1;
	b3Array_Clear( fw->events );
	b3FractureStats stats = { 0 };
	fw->stats = stats;
	fw->splitTicks = 0;

	if ( fw->tuning.fractureEnabled )
	{
		b3F_gatherImpacts( world, fw );
	}
	else
	{
		b3Array_Clear( fw->impacts );
	}

	// Voxels crushed during the step wait for the damage pass (chips, cracks, splitting), so their impacts
	// always go through.
	for ( int i = 0; i < fw->drills.count; ++i )
	{
		b3F_Impact im = fw->drills.data[i];
		im.order = fw->impacts.count;
		b3Array_Push( fw->impacts, im );
	}
	int drillImpacts = fw->drills.count;
	b3Array_Clear( fw->drills );
	world->profile.fractureGather = b3GetMilliseconds( t0 );
	uint64_t t1 = b3GetTicks();

	int impactCount = fw->impacts.count;
	if ( impactCount > 0 )
	{
		b3F_Impact* impacts = fw->impacts.data;
		int cap = fw->tuning.maxImpactsPerStep;
		cap = cap > 0 ? b3MaxInt( cap, drillImpacts ) : cap; // in-step crushes are never dropped
		if ( cap > 0 && impactCount > cap )
		{
			qsort( impacts, (size_t)impactCount, sizeof( b3F_Impact ), b3F_compareEnergy );
			impactCount = cap;
		}
		qsort( impacts, (size_t)impactCount, sizeof( b3F_Impact ), b3F_comparePiece );

		for ( int begin = 0; begin < impactCount; )
		{
			int p = impacts[begin].piece;
			int end = begin + 1;
			while ( end < impactCount && impacts[end].piece == p )
			{
				end += 1;
			}
			b3F_Piece* P = fw->pieces.data + p;
			if ( P->active && P->serial == impacts[begin].serial && P->frozen == 0 && b3Body_IsValid( P->body ) )
			{
				if ( P->kind == b3F_kindVoxel )
				{
					b3F_damageVoxelPiece( fw, p, impacts + begin, end - begin );
				}
				else
				{
					b3F_damageChunkPiece( fw, p, impacts + begin, end - begin );
				}
			}
			begin = end;
		}
	}

	// Safety net: voxels crushed during the step that no damage pass took (chips or dust) are destroyed.
	for ( int i = 0; i < fw->drilled.count; ++i )
	{
		int v = fw->drilled.data[i];
		if ( fw->voxels.data[v].piece == -1 )
		{
			b3F_freeVoxel( fw, v );
		}
	}
	b3Array_Clear( fw->drilled );

	// The in-step pass ran inside the solver step; it is reported as part of the damage time.
	float drillMs = b3F_ticksToMs( fw->drillTicks );
	fw->drillTicks = 0;
	float damageMs = b3GetMilliseconds( t1 );
	float splitMs = b3F_ticksToMs( fw->splitTicks );
	world->profile.fractureSplit = splitMs;
	world->profile.fractureDamage = b3MaxFloat( damageMs - splitMs, 0.0f ) + drillMs;

	uint64_t t2 = b3GetTicks();
	b3F_cullDebris( fw );
	if ( fw->damaged.count > 64 && ( fw->frame & 63 ) == 0 )
	{
		b3F_pruneDamaged( fw );
	}
	world->profile.fractureDebris = b3GetMilliseconds( t2 );
	world->profile.fracture = b3GetMilliseconds( t0 ) + drillMs;

	fw->stats.bodyCount = fw->livePieces;
	fw->stats.voxelCount = fw->liveVoxels;
	fw->stats.debrisCount = fw->liveDebris;
}

void b3FractureWorld_Destroy( b3World* world )
{
	b3FractureWorld* fw = b3F_get( world );
	if ( fw == NULL )
	{
		return;
	}
	// Bodies are destroyed with the world; only our own allocations are freed here.
	for ( int p = 0; p < fw->pieces.count; ++p )
	{
		b3F_Piece* P = fw->pieces.data + p;
		if ( P->voxelData != NULL )
		{
			b3DestroyVoxelData( P->voxelData );
		}
		b3F_freeGrid( P );
		b3Array_Destroy( P->members );
	}
	for ( int c = 0; c < fw->chunks.count; ++c )
	{
		if ( fw->chunks.data[c].hull != NULL )
		{
			b3DestroyHull( fw->chunks.data[c].hull );
		}
	}
	b3Array_Destroy( fw->voxels );
	b3Array_Destroy( fw->freeVoxels );
	b3Array_Destroy( fw->pieces );
	b3Array_Destroy( fw->freePieces );
	b3Array_Destroy( fw->materials );
	b3Array_Destroy( fw->chunks );
	b3Array_Destroy( fw->interfaces );
	b3Array_Destroy( fw->chunkIfList );
	b3Array_Destroy( fw->bodyPiece );
	b3Array_Destroy( fw->debrisQueue );
	b3Array_Destroy( fw->damaged );
	b3Array_Destroy( fw->impacts );
	b3Array_Destroy( fw->events );
	b3Array_Destroy( fw->drills );
	b3Array_Destroy( fw->drilled );
	b3Array_Destroy( fw->drillCandidates );
	b3Array_Destroy( fw->drillCells );
	b3Array_Destroy( fw->touches );
	b3Array_Destroy( fw->seeds );
	b3Array_Destroy( fw->queue );
	b3Array_Destroy( fw->uf );
	b3Array_Destroy( fw->pending );
	b3Array_Destroy( fw->rootIsland );
	b3Array_Destroy( fw->islandStart );
	b3Array_Destroy( fw->islandVox );
	b3Array_Destroy( fw->fragStart );
	b3Array_Destroy( fw->fragVox );
	b3Array_Destroy( fw->fragKeep );
	b3Array_Destroy( fw->clumpStart );
	b3Array_Destroy( fw->clumpImpact );
	b3Array_Destroy( fw->clumpVox );
	b3Array_Destroy( fw->clumpShift );
	b3Array_Destroy( fw->dust );
	b3Array_Destroy( fw->tmp );
	b3Array_Destroy( fw->cells );
	b3Array_Destroy( fw->fscratch );
	b3Array_Destroy( fw->fextra );
	b3Free( fw, sizeof( b3FractureWorld ) );
	world->fractureWorld = NULL;
}

void b3World_EnableFracture( b3WorldId worldId, float voxelSize )
{
	b3World* world = b3GetWorldFromId( worldId );
	B3_ASSERT( world != NULL );
	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	fw->voxel = voxelSize > 0.0f ? voxelSize : 1.0f;
}

bool b3World_IsFractureEnabled( b3WorldId worldId )
{
	b3World* world = b3GetWorldFromId( worldId );
	return world != NULL && world->fractureWorld != NULL;
}

void b3World_SetFractureTuning( b3WorldId worldId, b3FractureTuning tuning )
{
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return;
	}
	b3F_get( world )->tuning = tuning;
}

b3FractureTuning b3World_GetFractureTuning( b3WorldId worldId )
{
	b3World* world = b3GetWorldFromId( worldId );
	if ( world != NULL && world->fractureWorld != NULL )
	{
		return b3F_get( world )->tuning;
	}
	return b3DefaultFractureTuning();
}

int b3World_CreateFractureVoxels( b3WorldId worldId, const b3Vec3i* cells, int count, b3FractureMaterial material,
								  const b3FractureDef* def )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || cells == NULL || count <= 0 )
	{
		return 0;
	}
	b3FractureDef local = def != NULL ? *def : b3DefaultFractureDef();
	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	b3WorldTransform xf = { b3Pos_zero, b3Quat_identity };
	return b3F_addVoxels( fw, cells, count, &material, &local, xf, 0.5f, NULL );
}

int b3World_CreateFractureBox( b3WorldId worldId, b3Vec3 center, b3Vec3 halfExtents, b3FractureMaterial material,
							   const b3FractureDef* def )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return 0;
	}
	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	float voxel = fw->voxel;

	int nx = (int)lroundf( 2.0f * halfExtents.x / voxel );
	int ny = (int)lroundf( 2.0f * halfExtents.y / voxel );
	int nz = (int)lroundf( 2.0f * halfExtents.z / voxel );
	nx = nx < 1 ? 1 : nx;
	ny = ny < 1 ? 1 : ny;
	nz = nz < 1 ? 1 : nz;
	// cell c spans [c, c + 1] * voxel
	int ox = (int)lroundf( ( center.x - halfExtents.x ) / voxel );
	int oy = (int)lroundf( ( center.y - halfExtents.y ) / voxel );
	int oz = (int)lroundf( ( center.z - halfExtents.z ) / voxel );

	int count = nx * ny * nz;
	b3Vec3i* cells = (b3Vec3i*)b3Alloc( (size_t)count * sizeof( b3Vec3i ) );
	int i = 0;
	for ( int x = 0; x < nx; ++x )
	{
		for ( int y = 0; y < ny; ++y )
		{
			for ( int z = 0; z < nz; ++z )
			{
				cells[i++] = ( b3Vec3i ){ ox + x, oy + y, oz + z };
			}
		}
	}
	int result = b3World_CreateFractureVoxels( worldId, cells, count, material, def );
	b3Free( cells, (size_t)count * sizeof( b3Vec3i ) );
	return result;
}

int b3World_CreateFractureConvex( b3WorldId worldId, const b3HullData* hull, b3WorldTransform transform, int chunkCount,
								  b3FractureMaterial material, const b3FractureDef* def )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || hull == NULL || chunkCount < 1 )
	{
		return 0;
	}
	b3FractureDef local = def != NULL ? *def : b3DefaultFractureDef();
	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	return b3F_addChunkBody( fw, hull, transform, chunkCount, &material, &local, NULL ) >= 0 ? 1 : 0;
}

static void b3F_copyBodySettings( b3BodyId from, b3BodyId to )
{
	b3Body_SetMotionLocks( to, b3Body_GetMotionLocks( from ) );
	b3Body_SetSleepThreshold( to, b3Body_GetSleepThreshold( from ) );
	b3Body_EnableSleep( to, b3Body_IsSleepEnabled( from ) );
	b3Body_SetBullet( to, b3Body_IsBullet( from ) );
}

int b3World_MakeBodyFracture( b3WorldId worldId, b3BodyId bodyId, b3FractureMaterial material, const b3FractureDef* def )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || b3Body_IsValid( bodyId ) == false || b3Body_GetType( bodyId ) != b3_dynamicBody )
	{
		return 0;
	}
	if ( b3Body_GetJointCount( bodyId ) > 0 )
	{
		return 0; // converting a jointed body would orphan the joint
	}
	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	if ( b3F_pieceOfBody( fw, bodyId ) >= 0 )
	{
		return 0;
	}

	int shapeCount = b3Body_GetShapeCount( bodyId );
	if ( shapeCount < 1 || shapeCount > 16 )
	{
		return 0;
	}
	b3ShapeId shapes[16];
	int got = b3Body_GetShapes( bodyId, shapes, shapeCount );
	const b3HullData* hulls[16];
	for ( int i = 0; i < got; ++i )
	{
		if ( b3Shape_GetType( shapes[i] ) != b3_hullShape )
		{
			return 0;
		}
		hulls[i] = b3Shape_GetHull( shapes[i] );
	}
	if ( got < 1 )
	{
		return 0;
	}

	b3F_Motion motion = b3F_captureMotion( bodyId );
	motion.v = b3F_pointVelocity( &motion, motion.xf.p ); // chunk bodies keep the original origin

	float totalVolume = 0.0f;
	for ( int i = 0; i < got; ++i )
	{
		totalVolume += b3ComputeHullMass( hulls[i], 1.0f ).mass;
	}
	// Few chunks: a converted body breaks into a handful of large pieces.
	int chunks = (int)( totalVolume * 0.5f ) + 6;
	chunks = chunks < 6 ? 6 : ( chunks > 16 ? 16 : chunks );

	// Keep the body's mass: rescale density, and toughness with it so it breaks the same way.
	float originalMass = b3Body_GetMass( bodyId );
	if ( totalVolume > 1e-9f && originalMass > 0.0f && material.density > 0.0f )
	{
		float newDensity = originalMass / totalVolume;
		material.toughness *= newDensity / material.density;
		material.density = newDensity;
	}

	b3FractureDef local = def != NULL ? *def : b3DefaultFractureDef();
	local.velocity = motion.v;
	int p = got == 1 ? b3F_addChunkBody( fw, hulls[0], motion.xf, chunks, &material, &local, &motion )
					 : b3F_addCompoundBody( fw, hulls, got, motion.xf, &material, &local, &motion );
	if ( p < 0 )
	{
		return 0;
	}
	b3F_copyBodySettings( bodyId, fw->pieces.data[p].body );
	b3DestroyBody( bodyId );
	return 1;
}

int b3World_MakeVoxelBodyFracture( b3WorldId worldId, b3BodyId bodyId, b3FractureMaterial material,
								   const b3FractureDef* def )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || b3Body_IsValid( bodyId ) == false || b3Body_GetJointCount( bodyId ) > 0 )
	{
		return 0;
	}
	if ( b3Body_GetShapeCount( bodyId ) != 1 )
	{
		return b3World_MakeBodyFracture( worldId, bodyId, material, def );
	}
	b3ShapeId shape;
	b3Body_GetShapes( bodyId, &shape, 1 );
	if ( b3Shape_GetType( shape ) != b3_voxelShape )
	{
		return b3World_MakeBodyFracture( worldId, bodyId, material, def );
	}

	b3FractureWorld* fw = b3F_getOrCreate( world, worldId );
	if ( b3F_pieceOfBody( fw, bodyId ) >= 0 )
	{
		return 0;
	}
	const b3VoxelData* vd = world->shapes.data[shape.index1 - 1].voxel;
	if ( fabsf( b3VoxelData_GetVoxelSize( vd ) - fw->voxel ) > 1e-4f * fw->voxel )
	{
		return 0; // lattice size must match the fracture world
	}
	int count = b3VoxelData_GetCellCount( vd );
	if ( count <= 0 )
	{
		return 0;
	}
	b3Vec3i* cells = (b3Vec3i*)b3Alloc( (size_t)count * sizeof( b3Vec3i ) );
	count = b3VoxelData_GetCells( vd, cells, count );

	b3F_Motion motion = b3F_captureMotion( bodyId );
	b3FractureDef local = def != NULL ? *def : b3DefaultFractureDef();
	if ( motion.isStatic && local.anchor == NULL )
	{
		local.isStatic = true;
	}
	int bodies = b3F_addVoxels( fw, cells, count, &material, &local, motion.xf, 0.0f, &motion );
	b3Free( cells, (size_t)count * sizeof( b3Vec3i ) );
	b3DestroyBody( bodyId );
	return bodies;
}

void b3World_RemoveVoxelBodyFracture( b3WorldId worldId, b3BodyId bodyId )
{
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return;
	}
	b3FractureWorld* fw = b3F_get( world );
	int p = b3F_pieceOfBody( fw, bodyId );
	if ( p >= 0 )
	{
		fw->pieces.data[p].frozen = 1;
	}
}

bool b3World_IsFractureBody( b3WorldId worldId, b3BodyId bodyId )
{
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return false;
	}
	return b3F_pieceOfBody( b3F_get( world ), bodyId ) >= 0;
}

b3FractureEvents b3World_GetFractureEvents( b3WorldId worldId )
{
	b3FractureEvents result = { NULL, 0 };
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return result;
	}
	b3FractureWorld* fw = b3F_get( world );
	result.events = fw->events.data;
	result.count = fw->events.count;
	return result;
}

void b3World_ApplyFractureColors( b3WorldId worldId, b3FractureColorMode mode )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return;
	}
	b3FractureWorld* fw = b3F_get( world );
	fw->colorMode = mode;
	for ( int p = 0; p < fw->pieces.count; ++p )
	{
		b3F_Piece* P = fw->pieces.data + p;
		if ( P->active == 0 || b3Body_IsValid( P->body ) == false )
		{
			continue;
		}
		uint32_t color = b3F_pieceColor( fw, P );
		if ( P->kind == b3F_kindVoxel || B3_IS_NON_NULL( P->shape ) )
		{
			if ( b3Shape_IsValid( P->shape ) )
			{
				b3SurfaceMaterial sm = b3Shape_GetSurfaceMaterial( P->shape );
				sm.customColor = color;
				b3Shape_SetSurfaceMaterial( P->shape, sm );
			}
			continue;
		}
		for ( int i = 0; i < P->members.count; ++i )
		{
			b3ShapeId shape = fw->chunks.data[P->members.data[i]].shape;
			if ( b3Shape_IsValid( shape ) )
			{
				b3SurfaceMaterial sm = b3Shape_GetSurfaceMaterial( shape );
				sm.customColor = color;
				b3Shape_SetSurfaceMaterial( shape, sm );
			}
		}
	}
}

int b3World_GetFractureDamage( b3WorldId worldId, float minDamage, b3FractureVoxelDamage* out, int capacity )
{
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL || out == NULL || capacity <= 0 )
	{
		return 0;
	}
	b3FractureWorld* fw = b3F_get( world );
	int n = 0;
	// Newest damage first: when there is more damage than fits, the latest craters are the ones returned.
	for ( int i = fw->damaged.count - 1; i >= 0 && n < capacity; --i )
	{
		const b3F_Voxel* vx = fw->voxels.data + fw->damaged.data[i];
		if ( vx->piece < 0 || vx->damage < minDamage || vx->damage <= 0.0f )
		{
			continue;
		}
		const b3F_Piece* P = fw->pieces.data + vx->piece;
		if ( P->active == 0 || P->kind != b3F_kindVoxel || b3Body_IsValid( P->body ) == false )
		{
			continue;
		}
		b3WorldTransform xf = b3Body_GetTransform( P->body );
		out[n].center = b3F_cellWorld( fw, xf, P->origin, vx->cell );
		out[n].rotation = xf.q;
		out[n].damage = vx->damage;
		n += 1;
	}
	return n;
}

b3FractureStats b3World_GetFractureStats( b3WorldId worldId )
{
	b3FractureStats stats = { 0 };
	b3World* world = b3GetWorldFromId( worldId );
	if ( world == NULL || world->fractureWorld == NULL )
	{
		return stats;
	}
	b3FractureWorld* fw = b3F_get( world );
	stats = fw->stats;
	stats.bodyCount = fw->livePieces;
	stats.voxelCount = fw->liveVoxels;
	stats.debrisCount = fw->liveDebris;
	return stats;
}

int b3World_GetFractureBodyCount( b3WorldId worldId )
{
	return b3World_GetFractureStats( worldId ).bodyCount;
}

int b3World_GetFractureVoxelCount( b3WorldId worldId )
{
	return b3World_GetFractureStats( worldId ).voxelCount;
}
