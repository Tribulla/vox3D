#include "box3d/box3d.h"

#include "test_macros.h"

#include <math.h>
#include <stdio.h>

static b3WorldId FractureMakeWorld( int workerCount )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = ( b3Vec3 ){ 0.0f, -9.81f, 0.0f };
	if ( workerCount > 1 )
	{
		wd.workerCount = workerCount;
	}
	b3WorldId worldId = b3CreateWorld( &wd );
	b3World_EnableFracture( worldId, 1.0f );
	return worldId;
}

static void FractureMakeGround( b3WorldId worldId )
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position = ( b3Pos ){ 0.0f, -1.0f, 0.0f };
	b3BodyId g = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull hull = b3MakeBoxHull( 200.0f, 1.0f, 200.0f );
	b3CreateHullShape( g, &sd, &hull.base );
}

static b3BodyId FractureFireBall( b3WorldId worldId, b3Vec3 center, b3Vec3 velocity, float radius, float density )
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = b3ToPos( center );
	bd.linearVelocity = velocity;
	bd.isBullet = true;
	b3BodyId body = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = density;
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, radius };
	b3CreateSphereShape( body, &sd, &sphere );
	return body;
}

static int FractureBoxCells( b3Vec3i* out, int nx, int ny, int nz, int ox, int oy, int oz )
{
	int n = 0;
	for ( int x = 0; x < nx; ++x )
	{
		for ( int y = 0; y < ny; ++y )
		{
			for ( int z = 0; z < nz; ++z )
			{
				out[n++] = ( b3Vec3i ){ ox + x, oy + y, oz + z };
			}
		}
	}
	return n;
}

static void FractureStepN( b3WorldId worldId, int n )
{
	for ( int i = 0; i < n; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
}

static bool FractureBounded( b3WorldId worldId )
{
	b3AABB b = b3World_GetBounds( worldId );
	float v[6] = { b.lowerBound.x, b.lowerBound.y, b.lowerBound.z, b.upperBound.x, b.upperBound.y, b.upperBound.z };
	for ( int i = 0; i < 6; ++i )
	{
		if ( !isfinite( v[i] ) || fabsf( v[i] ) > 1.0e4f )
		{
			return false;
		}
	}
	return true;
}

static bool AnchorLowX( b3Vec3i cell, void* context )
{
	return cell.x < *(int*)context;
}

static bool AnchorEndsX( b3Vec3i cell, void* context )
{
	int* ends = (int*)context;
	return cell.x < ends[0] || cell.x >= ends[1];
}

typedef struct DomCollect
{
	b3BodyId ids[1024];
	int count;
} DomCollect;

static bool CollectBodiesCb( b3ShapeId shapeId, void* ctx )
{
	DomCollect* c = (DomCollect*)ctx;
	b3BodyId b = b3Shape_GetBody( shapeId );
	for ( int i = 0; i < c->count; ++i )
	{
		if ( B3_ID_EQUALS( c->ids[i], b ) )
		{
			return true;
		}
	}
	if ( c->count < 1024 )
	{
		c->ids[c->count++] = b;
	}
	return true;
}

static void CollectAll( b3WorldId worldId, DomCollect* c )
{
	c->count = 0;
	b3AABB huge = { { -1.0e4f, -1.0e4f, -1.0e4f }, { 1.0e4f, 1.0e4f, 1.0e4f } };
	b3World_OverlapAABB( worldId, huge, b3DefaultQueryFilter(), CollectBodiesCb, c );
}

typedef struct FracturePieces
{
	int voxels;	   // live voxels
	int chips;	   // dynamic pieces smaller than minFragment (crater chips)
	int fragments; // dynamic pieces of at least minFragment voxels
	int largest;   // voxels in the largest dynamic piece
} FracturePieces;

// Sort the dynamic destructible bodies into chips and fragments by their voxel count (mass / density).
static FracturePieces FractureCountPieces( b3WorldId worldId, float density )
{
	FracturePieces r = { b3World_GetFractureVoxelCount( worldId ), 0, 0, 0 };
	int minFragment = b3World_GetFractureTuning( worldId ).minFragment;
	DomCollect c;
	CollectAll( worldId, &c );
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3World_IsFractureBody( worldId, c.ids[i] ) && b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			int voxels = (int)( b3Body_GetMass( c.ids[i] ) / density + 0.5f );
			r.chips += voxels < minFragment ? 1 : 0;
			r.fragments += voxels >= minFragment ? 1 : 0;
			r.largest = voxels > r.largest ? voxels : r.largest;
		}
	}
	return r;
}

// A brick wall smashed by a 28 t ball at 40 m/s (about 22 MJ).
static int FractureWallSmash( int workers, FracturePieces* out )
{
	b3WorldId worldId = FractureMakeWorld( workers );
	FractureMakeGround( worldId );
	b3Vec3i cells[22 * 10 * 2];
	int n = FractureBoxCells( cells, 22, 10, 2, -11, 0, -1 );
	int created = b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureBrick ), NULL );
	ENSURE( created == 1 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );

	FractureStepN( worldId, 30 );
	FractureFireBall( worldId, ( b3Vec3 ){ 0.0f, 5.0f, 12.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -40.0f }, 1.5f, 2000.0f );
	FractureStepN( worldId, 120 );
	ENSURE( FractureBounded( worldId ) );
	*out = FractureCountPieces( worldId, b3GetFractureMaterial( b3_fractureBrick ).density );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureSmashesWall( void )
{
	FracturePieces p;
	ENSURE( FractureWallSmash( 1, &p ) == 0 );
	printf( "    wall smash: %d voxels left of 440, %d fragments, %d chips\n", p.voxels, p.fragments, p.chips );
	ENSURE( p.voxels < 440 );		// material was destroyed
	ENSURE( p.fragments >= 2 );		// chunks broke off
	ENSURE( p.fragments <= 20 );	// brick-block sized fragments, not a cloud of bits
	ENSURE( p.chips >= 1 );			// and the crater threw chips
	ENSURE( p.chips <= 40 );
	ENSURE( p.voxels > 300 );		// the wall was breached, not erased
	return 0;
}

// The samples' default Shift+click shot (0.25 m, 4000 kg/m^3, 100 m/s) dents a wall and knocks out a chip or
// two; it does not blow it apart.
static int FractureSmallShotDents( void )
{
	b3FractureMaterialType types[3] = { b3_fractureConcrete, b3_fractureBrick, b3_fractureStone };
	for ( int i = 0; i < 3; ++i )
	{
		b3WorldId worldId = FractureMakeWorld( 1 );
		FractureMakeGround( worldId );
		b3Vec3i cells[16 * 8 * 2];
		int n = FractureBoxCells( cells, 16, 8, 2, -8, 0, -1 );
		b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( types[i] ), NULL );
		FractureStepN( worldId, 20 );
		FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 4.5f, 6.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -100.0f }, 0.25f, 4000.0f );
		FractureStepN( worldId, 90 );
		FracturePieces p = FractureCountPieces( worldId, b3GetFractureMaterial( types[i] ).density );
		printf( "    small shot (material %d): lost %d voxels, %d chips, %d fragments\n", i, n - p.voxels, p.chips,
				p.fragments );
		ENSURE( n - p.voxels <= 8 );
		ENSURE( p.chips <= 4 );
		ENSURE( p.fragments == 1 ); // only the wall itself
		ENSURE( FractureBounded( worldId ) );
		b3DestroyWorld( worldId );
	}
	return 0;
}

// Destructible bodies slamming into each other chip and break, more so the faster they hit.
static int FractureSlamsChip( void )
{
	float speeds[3] = { 10.0f, 20.0f, 35.0f };
	int lost[3], chips[3], fragments[3];
	for ( int i = 0; i < 3; ++i )
	{
		b3WorldId worldId = FractureMakeWorld( 1 );
		FractureMakeGround( worldId );
		b3FractureMaterial concrete = b3GetFractureMaterial( b3_fractureConcrete );
		b3Vec3i wall[16 * 8 * 3];
		int n = FractureBoxCells( wall, 16, 8, 3, -8, 0, -1 );
		b3World_CreateFractureVoxels( worldId, wall, n, concrete, NULL );
		b3Vec3i block[27];
		int m = FractureBoxCells( block, 3, 3, 3, -1, 2, 10 );
		b3FractureDef def = b3DefaultFractureDef();
		def.velocity = ( b3Vec3 ){ 0.0f, 0.0f, -speeds[i] };
		b3World_CreateFractureVoxels( worldId, block, m, concrete, &def );
		FractureStepN( worldId, 150 );
		FracturePieces p = FractureCountPieces( worldId, concrete.density );
		lost[i] = n + m - p.voxels;
		chips[i] = p.chips;
		fragments[i] = p.fragments;
		ENSURE( FractureBounded( worldId ) );
		b3DestroyWorld( worldId );
	}
	printf( "    slams at 10/20/35 m/s: lost %d/%d/%d, chips %d/%d/%d, fragments %d/%d/%d\n", lost[0], lost[1], lost[2],
			chips[0], chips[1], chips[2], fragments[0], fragments[1], fragments[2] );
	ENSURE( lost[1] > lost[0] && lost[2] > lost[1] );
	ENSURE( chips[1] >= 2 );								 // a 20 m/s slam visibly chips
	ENSURE( fragments[2] > 2 || chips[2] > chips[1] );		 // a 35 m/s slam breaks things up more
	return 0;
}

// Same scene, same answer: the damage pipeline is deterministic, also with worker threads.
static int FractureDeterministic( void )
{
	FracturePieces a, b, c;
	ENSURE( FractureWallSmash( 1, &a ) == 0 );
	ENSURE( FractureWallSmash( 1, &b ) == 0 );
	ENSURE( FractureWallSmash( 4, &c ) == 0 );
	ENSURE( a.voxels == b.voxels && a.chips == b.chips && a.fragments == b.fragments && a.largest == b.largest );
	ENSURE( a.voxels == c.voxels && a.chips == c.chips && a.fragments == c.fragments && a.largest == c.largest );
	return 0;
}

// Structures never break under their own weight: there is no stress simulation.
static int FractureRestingNeverBreaks( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );

	// a long anchored concrete cantilever
	b3Vec3i beam[30 * 3 * 3];
	int n = FractureBoxCells( beam, 30, 3, 3, -2, 14, -1 );
	int anchorThresh = 0;
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorLowX;
	def.anchorContext = &anchorThresh;
	b3World_CreateFractureVoxels( worldId, beam, n, b3GetFractureMaterial( b3_fractureConcrete ), &def );

	// a tall glass tower on the ground
	b3Vec3i tower[3 * 30 * 3];
	int m = FractureBoxCells( tower, 3, 30, 3, -20, 0, -1 );
	b3World_CreateFractureVoxels( worldId, tower, m, b3GetFractureMaterial( b3_fractureGlass ), NULL );

	int bodies = b3World_GetFractureBodyCount( worldId );
	int voxels = b3World_GetFractureVoxelCount( worldId );
	ENSURE( bodies == 2 );
	FractureStepN( worldId, 300 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == bodies );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == voxels );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

// Contacts slower than the impact speed do nothing; faster ones break more with more energy.
static int FractureEnergyScales( void )
{
	float speeds[3] = { 1.5f, 25.0f, 60.0f };
	int lost[3] = { 0, 0, 0 };
	for ( int i = 0; i < 3; ++i )
	{
		b3WorldId worldId = FractureMakeWorld( 1 );
		b3Vec3i cells[16 * 8 * 3];
		int n = FractureBoxCells( cells, 16, 8, 3, -8, 0, -1 );
		b3FractureDef def = b3DefaultFractureDef();
		def.isStatic = true;
		b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureConcrete ), &def );
		FractureFireBall( worldId, ( b3Vec3 ){ 0.0f, 4.0f, 6.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -speeds[i] }, 1.0f, 2000.0f );
		FractureStepN( worldId, 90 );
		lost[i] = n - b3World_GetFractureVoxelCount( worldId );
		b3DestroyWorld( worldId );
	}
	printf( "    energy scaling: lost %d / %d / %d voxels\n", lost[0], lost[1], lost[2] );
	ENSURE( lost[0] == 0 );
	ENSURE( lost[1] > 0 );
	ENSURE( lost[2] > lost[1] );
	return 0;
}

// Weak hits leave damage behind; enough of them break through.
static int FractureDamageAccumulates( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[8 * 8 * 2];
	int n = FractureBoxCells( cells, 8, 8, 2, -4, 0, -1 );
	b3FractureDef def = b3DefaultFractureDef();
	def.isStatic = true;
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureStone ), &def );

	b3FractureVoxelDamage damage[256];
	int firstLoss = -1;
	for ( int shot = 0; shot < 12 && firstLoss < 0; ++shot )
	{
		b3BodyId ball =
			FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 4.5f, 4.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -18.0f }, 0.4f, 5000.0f );
		FractureStepN( worldId, 30 );
		b3DestroyBody( ball );
		if ( shot == 0 )
		{
			// the first hit is too weak to crush anything but leaves damage behind
			ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );
			int damaged = b3World_GetFractureDamage( worldId, 0.01f, damage, 256 );
			ENSURE( damaged > 0 );
		}
		if ( b3World_GetFractureVoxelCount( worldId ) < n )
		{
			firstLoss = shot;
		}
	}
	printf( "    damage accumulation: first voxel lost on shot %d\n", firstLoss );
	ENSURE( firstLoss > 0 );
	b3DestroyWorld( worldId );
	return 0;
}

typedef struct FractureShot
{
	float speed;	// final speed along -z (positive = still going)
	float expected; // speed it should have after paying exactly for what it crushed
	float z;		// final position
	int crushed;
} FractureShot;

// Fire a ball along -z at a static slab of `thickness` voxels (z in [0, thickness]) and add up what the fracture
// events say it spent.
static FractureShot FractureShoot( b3FractureMaterialType material, int thickness, float radius, float density, float speed,
								   float penetration, int steps )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3World_SetGravity( worldId, b3Vec3_zero );
	b3FractureTuning t = b3World_GetFractureTuning( worldId );
	t.penetration = penetration;
	b3World_SetFractureTuning( worldId, t );
	b3Vec3i cells[12 * 12 * 8];
	int n = FractureBoxCells( cells, 12, 12, thickness, -6, 0, 0 );
	b3FractureDef def = b3DefaultFractureDef();
	def.isStatic = true;
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( material ), &def );
	b3Vec3 start = { 0.5f, 6.5f, (float)thickness + radius + 3.0f };
	b3BodyId ball = FractureFireBall( worldId, start, ( b3Vec3 ){ 0.0f, 0.0f, -speed }, radius, density );
	float mass = b3Body_GetMass( ball );

	FractureShot shot = { 0 };
	float energy = 0.5f * mass * speed * speed;
	for ( int i = 0; i < steps; ++i )
	{
		FractureStepN( worldId, 1 );
		b3FractureEvents events = b3World_GetFractureEvents( worldId );
		for ( int k = 0; k < events.count; ++k )
		{
			energy -= events.events[k].energy;
			shot.crushed += events.events[k].crushedCount;
		}
	}
	shot.speed = -b3Body_GetLinearVelocity( ball ).z;
	shot.expected = sqrtf( b3MaxFloat( 2.0f * energy / mass, 0.0f ) );
	shot.z = b3Body_GetPosition( ball ).z;
	b3DestroyWorld( worldId );
	return shot;
}

// A projectile pays exactly for the voxels it crushes and keeps the rest of its energy: a 4 t slug at 60 m/s
// (7.4 MJ) through a 1 m glass pane (0.25 MJ per voxel). With penetration 0 it keeps nothing.
static int FracturePenetrates( void )
{
	FractureShot with = FractureShoot( b3_fractureGlass, 1, 0.5f, 7800.0f, 60.0f, 1.0f, 60 );
	FractureShot without = FractureShoot( b3_fractureGlass, 1, 0.5f, 7800.0f, 60.0f, 0.0f, 60 );
	printf( "    penetration: slug leaves at %.2f m/s (energy-exact %.2f), %.2f with penetration 0\n", with.speed,
			with.expected, without.speed );
	ENSURE( with.crushed >= 1 );
	ENSURE( with.z < -2.0f );							// went through
	ENSURE( with.speed > 50.0f && with.speed < 60.0f ); // slower than it arrived, but not by much
	ENSURE( fabsf( with.speed - with.expected ) < 0.05f );
	ENSURE( fabsf( without.speed ) < 1.0f ); // keeps nothing
	return 0;
}

// The energy carries through several layers: the slug drills one voxel after another through 6 m of concrete
// and leaves with exactly what it has not spent.
static int FractureDrillsThrough( void )
{
	FractureShot slug = FractureShoot( b3_fractureConcrete, 6, 0.5f, 7800.0f, 60.0f, 1.0f, 60 );
	printf( "    drill: slug through 6 m concrete, %d crushed, leaves at %.2f m/s (energy-exact %.2f)\n", slug.crushed,
			slug.speed, slug.expected );
	ENSURE( slug.crushed >= 6 );
	ENSURE( slug.z < -2.0f );
	ENSURE( slug.speed > 20.0f && slug.speed < 55.0f );
	ENSURE( fabsf( slug.speed - slug.expected ) < 0.05f );

	// A ball as wide as three voxels tunnels through a 4 m brick wall instead of wedging in its own hole.
	FractureShot ball = FractureShoot( b3_fractureBrick, 4, 1.5f, 7800.0f, 40.0f, 1.0f, 60 );
	printf( "    drill: 3 m ball through 4 m brick, %d crushed, leaves at %.2f m/s (energy-exact %.2f)\n", ball.crushed,
			ball.speed, ball.expected );
	ENSURE( ball.crushed >= 30 );
	ENSURE( ball.z < -3.0f );
	ENSURE( ball.speed > 25.0f && ball.speed < 40.0f );
	ENSURE( fabsf( ball.speed - ball.expected ) < 0.1f );
	return 0;
}

// A projectile that runs out of energy stops inside the wall, having crushed about as many voxels as it could pay
// for.
static int FractureDrillStops( void )
{
	// 262 kg at 100 m/s (1.3 MJ) into wood (0.3 MJ per voxel), 8 m thick
	FractureShot shot = FractureShoot( b3_fractureWood, 8, 0.25f, 4000.0f, 100.0f, 1.0f, 90 );
	printf( "    drill stops: %d crushed, final speed %.2f, z %.2f\n", shot.crushed, shot.speed, shot.z );
	ENSURE( shot.crushed >= 3 && shot.crushed <= 6 );
	ENSURE( fabsf( shot.speed ) < 1.0f );
	ENSURE( shot.z > 0.0f && shot.z < 8.0f ); // inside the wall
	return 0;
}

// A light ball cannot carry more energy through a wall than it had: it is stopped, not flung back out.
static int FractureNoEnergyGain( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3Vec3i cells[8 * 4 * 8];
	int n = FractureBoxCells( cells, 8, 4, 8, -4, 0, -4 );
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureConcrete ), NULL );
	FractureStepN( worldId, 20 );
	b3BodyId ball = FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 12.0f, 0.5f }, ( b3Vec3 ){ 0.0f, -50.0f, 0.0f }, 1.0f, 3000.0f );
	float maxSpeed = 0.0f;
	for ( int i = 0; i < 120; ++i )
	{
		FractureStepN( worldId, 1 );
		DomCollect c;
		CollectAll( worldId, &c );
		for ( int k = 0; k < c.count; ++k )
		{
			if ( B3_ID_EQUALS( c.ids[k], ball ) == false && b3Body_GetType( c.ids[k] ) == b3_dynamicBody )
			{
				float speed = b3Length( b3Body_GetLinearVelocity( c.ids[k] ) );
				maxSpeed = speed > maxSpeed ? speed : maxSpeed;
			}
		}
	}
	printf( "    no energy gain: fastest piece %.1f m/s (ball came in at 50)\n", maxSpeed );
	ENSURE( maxSpeed < 25.0f ); // pieces never outrun what hit them
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static bool AnchorBedrock( b3Vec3i cell, void* context )
{
	(void)context;
	return cell.y < 1;
}

// Voxel ground: a static body anchored by its bottom layer. Hits carve it in place; it stays one static body,
// and pieces cracked loose from it come out as dynamic bodies.
static int FractureTerrain( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3Vec3i cells[24 * 6 * 24];
	int n = FractureBoxCells( cells, 24, 6, 24, -12, 0, -12 );
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorBedrock;
	ENSURE( b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureStone ), &def ) == 1 );

	DomCollect c;
	CollectAll( worldId, &c );
	b3BodyId terrain = b3_nullBodyId;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3World_IsFractureBody( worldId, c.ids[i] ) )
		{
			terrain = c.ids[i];
		}
	}
	ENSURE( b3Body_GetType( terrain ) == b3_staticBody );

	int crushed = 0, pieces = 0;
	for ( int k = 0; k < 4; ++k )
	{
		FractureFireBall( worldId, ( b3Vec3 ){ -6.0f + 4.0f * k, 30.0f, -2.0f + 1.5f * k }, ( b3Vec3 ){ 0.0f, -50.0f, 0.0f },
						  1.5f, 3000.0f );
		for ( int i = 0; i < 45; ++i )
		{
			FractureStepN( worldId, 1 );
			b3FractureEvents events = b3World_GetFractureEvents( worldId );
			for ( int e = 0; e < events.count; ++e )
			{
				if ( B3_ID_EQUALS( events.events[e].bodyId, terrain ) )
				{
					crushed += events.events[e].crushedCount;
					pieces += events.events[e].fragmentCount;
				}
			}
		}
	}

	int dynamicPieces = 0;
	CollectAll( worldId, &c );
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3World_IsFractureBody( worldId, c.ids[i] ) && b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			dynamicPieces += 1;
		}
	}
	printf( "    terrain: %d voxels destroyed, %d pieces broken out, %d dynamic\n", crushed, pieces, dynamicPieces );
	ENSURE( b3Body_IsValid( terrain ) );						   // carved in place, never rebuilt
	ENSURE( b3Body_GetType( terrain ) == b3_staticBody );		   // still held by its bedrock
	ENSURE( crushed > 0 );
	ENSURE( pieces > 0 && dynamicPieces > 0 );					   // loose pieces fall out as dynamic bodies
	ENSURE( b3World_GetFractureVoxelCount( worldId ) > n * 9 / 10 ); // craters, not erasure
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

// A small body thrown hard into a rigid wall breaks apart; most of it survives as fragments.
static int FractureHardHitFragments( void )
{
	float speeds[2] = { 20.0f, 60.0f };
	for ( int s = 0; s < 2; ++s )
	{
		b3WorldId worldId = FractureMakeWorld( 1 );
		FractureMakeGround( worldId );
		b3BodyDef bd = b3DefaultBodyDef();
		bd.position = ( b3Pos ){ 0.0f, 6.0f, -2.0f };
		b3BodyId wall = b3CreateBody( worldId, &bd );
		b3ShapeDef sd = b3DefaultShapeDef();
		b3BoxHull wh = b3MakeBoxHull( 10.0f, 6.0f, 1.0f );
		b3CreateHullShape( wall, &sd, &wh.base );

		b3FractureMaterial concrete = b3GetFractureMaterial( b3_fractureConcrete );
		b3Vec3i cells[64];
		int n = FractureBoxCells( cells, 4, 4, 4, -2, 3, 4 );
		b3FractureDef def = b3DefaultFractureDef();
		def.velocity = ( b3Vec3 ){ 0.0f, 0.0f, -speeds[s] };
		b3World_CreateFractureVoxels( worldId, cells, n, concrete, &def );
		FractureStepN( worldId, 120 );
		FracturePieces p = FractureCountPieces( worldId, concrete.density );
		printf( "    hard hit at %.0f m/s: %d of %d voxels survive, %d fragments, %d chips\n", speeds[s], p.voxels, n,
				p.fragments, p.chips );
		ENSURE( p.voxels >= ( 3 * n ) / 4 ); // at most a quarter destroyed
		ENSURE( p.fragments >= 1 );
		ENSURE( FractureBounded( worldId ) );
		b3DestroyWorld( worldId );
	}
	return 0;
}

// Hitting an anchored panel carves it in place; the struck body survives and keeps its id.
static int FractureCarvesInPlace( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[20 * 12 * 3];
	int n = FractureBoxCells( cells, 20, 12, 3, -10, 0, -1 );
	int ends[2] = { -8, 8 };
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorEndsX;
	def.anchorContext = ends;
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureConcrete ), &def );

	FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 6.0f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -50.0f }, 0.8f, 3000.0f );
	b3BodyId struck = b3_nullBodyId;
	int crushed = 0;
	for ( int i = 0; i < 60; ++i )
	{
		FractureStepN( worldId, 1 );
		b3FractureEvents events = b3World_GetFractureEvents( worldId );
		for ( int k = 0; k < events.count; ++k )
		{
			ENSURE( events.events[k].energy > 0.0f );
			crushed += events.events[k].crushedCount;
			if ( B3_IS_NULL( struck ) )
			{
				struck = events.events[k].bodyId;
			}
		}
	}
	printf( "    carve: %d crushed, %d bodies\n", crushed, b3World_GetFractureBodyCount( worldId ) );
	ENSURE( crushed > 0 );
	ENSURE( b3Body_IsValid( struck ) );						// carved, not rebuilt
	ENSURE( b3Body_GetType( struck ) == b3_staticBody );	// still held by its anchors
	ENSURE( b3World_IsFractureBody( worldId, struck ) );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) < n );
	b3DestroyWorld( worldId );
	return 0;
}

// Two blocks joined by a thin neck: smashing the neck lets the free block fall away.
static int FractureNeckSplits( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3Vec3i cells[512];
	int n = 0;
	n += FractureBoxCells( cells + n, 4, 4, 4, -8, 6, -2 ); // anchored block
	n += FractureBoxCells( cells + n, 4, 1, 1, -4, 8, 0 );	 // neck
	n += FractureBoxCells( cells + n, 4, 4, 4, 0, 6, -2 );	 // free block
	int anchorThresh = -6;
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorLowX;
	def.anchorContext = &anchorThresh;
	ENSURE( b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureStone ), &def ) == 1 );

	FractureStepN( worldId, 30 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 ); // hangs on the neck: no stress model

	FractureFireBall( worldId, ( b3Vec3 ){ -2.0f, 8.5f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -40.0f }, 0.6f, 3000.0f );
	FractureStepN( worldId, 120 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) >= 2 );

	// the free block (bottom at y = 6) is now dynamic and has fallen to the ground
	DomCollect c;
	CollectAll( worldId, &c );
	bool fell = false;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3World_IsFractureBody( worldId, c.ids[i] ) && b3Body_GetType( c.ids[i] ) == b3_dynamicBody &&
			 b3Body_GetMass( c.ids[i] ) > 20.0f && b3Body_GetWorldCenter( c.ids[i] ).y < 4.0f )
		{
			fell = true;
		}
	}
	ENSURE( fell );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

// Disconnected input cells become separate bodies.
static int FractureSeparateInputs( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3Vec3i cells[2 * 27];
	int n = FractureBoxCells( cells, 3, 3, 3, 0, 0, 0 );
	n += FractureBoxCells( cells + n, 3, 3, 3, 6, 0, 0 );
	ENSURE( b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureBrick ), NULL ) == 2 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 2 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );
	// duplicates are ignored
	ENSURE( b3World_CreateFractureVoxels( worldId, cells, 1, b3GetFractureMaterial( b3_fractureBrick ), NULL ) == 1 );
	b3DestroyWorld( worldId );
	return 0;
}

// Glass shatters where metal only dents.
static int FractureMaterialsDiffer( void )
{
	b3FractureMaterialType types[2] = { b3_fractureGlass, b3_fractureMetal };
	int lost[2] = { 0, 0 };
	int bodies[2] = { 0, 0 };
	for ( int i = 0; i < 2; ++i )
	{
		b3WorldId worldId = FractureMakeWorld( 1 );
		b3Vec3i cells[12 * 12 * 2];
		int n = FractureBoxCells( cells, 12, 12, 2, -6, 0, -1 );
		b3FractureDef def = b3DefaultFractureDef();
		def.isStatic = true;
		b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( types[i] ), &def );
		FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 6.5f, 6.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -30.0f }, 1.0f, 2000.0f );
		FractureStepN( worldId, 60 );
		lost[i] = n - b3World_GetFractureVoxelCount( worldId );
		bodies[i] = b3World_GetFractureBodyCount( worldId );
		b3DestroyWorld( worldId );
	}
	printf( "    materials: glass lost %d (%d bodies), metal lost %d (%d bodies)\n", lost[0], bodies[0], lost[1], bodies[1] );
	ENSURE( lost[0] + bodies[0] > lost[1] + bodies[1] );
	ENSURE( bodies[0] > 1 );
	return 0;
}

// Anchors: once every anchored voxel is gone the rest falls.
static int FractureLosesAnchors( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3Vec3i cells[6 * 3 * 3];
	int n = FractureBoxCells( cells, 6, 3, 3, 0, 10, -1 );
	int anchorThresh = 1; // only the x = 0 column
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorLowX;
	def.anchorContext = &anchorThresh;
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureGlass ), &def );

	FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 11.5f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -80.0f }, 1.2f, 5000.0f );
	FractureStepN( worldId, 120 );
	b3AABB bounds = b3World_GetBounds( worldId );
	ENSURE( bounds.lowerBound.y < 5.0f ); // something came down
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureConvexRests( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3HullData* hull = b3CreateCylinder( 6.0f, 2.0f, 0.0f, 12 );
	b3AABB aabb = b3ComputeHullAABB( hull, ( b3Transform ){ b3Vec3_zero, b3Quat_identity } );
	b3WorldTransform xf = { { 0.0f, -aabb.lowerBound.y, 0.0f }, b3Quat_identity };
	ENSURE( b3World_CreateFractureConvex( worldId, hull, xf, 16, b3GetFractureMaterial( b3_fractureStone ), NULL ) == 1 );
	b3DestroyHull( hull );

	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );
	FractureStepN( worldId, 120 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureConvexShatters( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3HullData* hull = b3CreateCylinder( 8.0f, 2.0f, 0.0f, 12 );
	b3AABB aabb = b3ComputeHullAABB( hull, ( b3Transform ){ b3Vec3_zero, b3Quat_identity } );
	b3WorldTransform xf = { { 0.0f, -aabb.lowerBound.y, 0.0f }, b3Quat_identity };
	b3World_CreateFractureConvex( worldId, hull, xf, 24, b3GetFractureMaterial( b3_fractureStone ), NULL );
	b3DestroyHull( hull );

	int p0 = b3World_GetFractureBodyCount( worldId );
	FractureStepN( worldId, 40 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == p0 );

	FractureFireBall( worldId, ( b3Vec3 ){ 0.0f, 4.0f, 18.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -60.0f }, 1.0f, 2000.0f );
	FractureStepN( worldId, 150 );
	printf( "    convex shatter: %d bodies\n", b3World_GetFractureBodyCount( worldId ) );
	ENSURE( b3World_GetFractureBodyCount( worldId ) > p0 );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureConvexCantileverHolds( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3BoxHull beam = b3MakeBoxHull( 8.0f, 0.5f, 0.5f );
	int anchorThresh = -4;
	b3FractureDef def = b3DefaultFractureDef();
	def.anchor = AnchorLowX;
	def.anchorContext = &anchorThresh;
	b3WorldTransform xf = { { 0.0f, 8.0f, 0.0f }, b3Quat_identity };
	b3World_CreateFractureConvex( worldId, &beam.base, xf, 24, b3GetFractureMaterial( b3_fractureStone ), &def );
	FractureStepN( worldId, 200 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureDebrisBudget( void )
{
	int counts[2] = { 0, 0 };
	for ( int pass = 0; pass < 2; ++pass )
	{
		b3WorldId w = FractureMakeWorld( 1 );
		b3FractureTuning t = b3World_GetFractureTuning( w );
		t.maxDebris = pass == 0 ? 0 : 3;
		t.debrisFraction = 1.0f;
		b3World_SetFractureTuning( w, t );
		FractureMakeGround( w );
		b3Vec3i cells[16 * 10 * 2];
		int n = FractureBoxCells( cells, 16, 10, 2, -8, 0, -1 );
		b3World_CreateFractureVoxels( w, cells, n, b3GetFractureMaterial( b3_fractureGlass ), NULL );
		FractureFireBall( w, ( b3Vec3 ){ 0.0f, 5.0f, 10.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -50.0f }, 1.5f, 2000.0f );
		FractureStepN( w, 150 );
		counts[pass] = b3World_GetFractureBodyCount( w );
		b3FractureStats stats = b3World_GetFractureStats( w );
		if ( pass == 1 )
		{
			ENSURE( stats.debrisCount <= 3 );
		}
		ENSURE( FractureBounded( w ) );
		b3DestroyWorld( w );
	}
	printf( "    debris budget: %d bodies uncapped, %d capped\n", counts[0], counts[1] );
	ENSURE( counts[0] > 4 );
	ENSURE( counts[1] < counts[0] );
	return 0;
}

static int FractureConvertBody( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );

	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = ( b3Pos ){ 0.0f, 2.0f, 0.0f };
	b3BodyId body = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull h = b3MakeBoxHull( 2.0f, 2.0f, 2.0f );
	b3CreateHullShape( body, &sd, &h.base );

	ENSURE( b3World_GetFractureBodyCount( worldId ) == 0 );
	ENSURE( b3World_MakeBodyFracture( worldId, body, b3GetFractureMaterial( b3_fractureConcrete ), NULL ) == 1 );
	ENSURE( b3Body_IsValid( body ) == false );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );

	FractureStepN( worldId, 60 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 ); // rests intact
	// The box has the default density (1000); conversion scales toughness with density so the body breaks
	// the same way it would at the material density.
	FractureFireBall( worldId, ( b3Vec3 ){ 0.0f, 2.0f, 18.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -60.0f }, 1.0f, 1000.0f );
	FractureStepN( worldId, 120 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) > 1 ); // breaks on impact
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static int FractureConvertVoxelBody( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );

	b3Vec3i cells[4 * 4 * 4];
	int n = FractureBoxCells( cells, 4, 4, 4, 0, 0, 0 );
	b3VoxelData* vd = b3CreateVoxelData( cells, n, 1.0f );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = ( b3Pos ){ 0.0f, 0.5f, 0.0f };
	b3BodyId body = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateVoxelShape( body, &sd, vd );

	ENSURE( b3World_MakeVoxelBodyFracture( worldId, body, b3GetFractureMaterial( b3_fractureStone ), NULL ) == 1 );
	ENSURE( b3Body_IsValid( body ) == false );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );
	b3DestroyVoxelData( vd );

	FractureStepN( worldId, 60 );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static void DominoBuild( b3WorldId worldId )
{
	b3BoxHull box = b3MakeBoxHull( 0.125f, 0.5f, 0.25f );
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.baseMaterial.friction = 0.6f;
	sd.density = 4.0f;
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	int count = 15;
	float x = -0.5f * count;
	for ( int i = 0; i < count; ++i )
	{
		bd.position = ( b3Pos ){ x, 0.5f, 0.0f };
		b3BodyId body = b3CreateBody( worldId, &bd );
		b3CreateHullShape( body, &sd, &box.base );
		if ( i == 0 )
		{
			b3Body_ApplyLinearImpulse( body, ( b3Vec3 ){ 0.2f, 0.0f, 0.0f }, ( b3Pos ){ x, 1.0f, 0.0f }, true );
		}
		x += 1.01f;
	}
}

static int DominoToppledCount( b3WorldId worldId )
{
	DomCollect c;
	CollectAll( worldId, &c );
	int toppled = 0;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3Body_GetType( c.ids[i] ) != b3_dynamicBody )
		{
			continue;
		}
		b3Quat q = b3Body_GetRotation( c.ids[i] );
		float upY = 1.0f - 2.0f * ( q.v.x * q.v.x + q.v.z * q.v.z );
		if ( upY < 0.5f )
		{
			toppled++;
		}
	}
	return toppled;
}

static int FractureDestructibleDominoesTopple( void )
{
	b3WorldId frac = FractureMakeWorld( 1 );
	FractureMakeGround( frac );
	DominoBuild( frac );
	DomCollect c;
	CollectAll( frac, &c );
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			b3World_MakeBodyFracture( frac, c.ids[i], b3GetFractureMaterial( b3_fractureStone ), NULL );
		}
	}
	FractureStepN( frac, 400 );
	int toppled = DominoToppledCount( frac );
	ENSURE( FractureBounded( frac ) );
	b3DestroyWorld( frac );
	ENSURE( toppled >= 5 );
	return 0;
}

static int FractureConvertPreservesMass( void )
{
	b3WorldId w = FractureMakeWorld( 1 );
	FractureMakeGround( w );

	b3BoxHull block = b3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = ( b3Pos ){ 0.0f, 1.0f, 0.0f };
	b3BodyId body = b3CreateBody( w, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = 200.0f;
	b3CreateHullShape( body, &sd, &block.base );
	float massBefore = b3Body_GetMass( body );

	b3World_MakeBodyFracture( w, body, b3GetFractureMaterial( b3_fractureStone ), NULL );

	DomCollect c;
	CollectAll( w, &c );
	float massAfter = 0.0f;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			massAfter = b3Body_GetMass( c.ids[i] );
		}
	}
	ENSURE( massAfter > 0.9f * massBefore && massAfter < 1.1f * massBefore );

	int p0 = b3World_GetFractureBodyCount( w );
	FractureStepN( w, 90 );
	ENSURE( b3World_GetFractureBodyCount( w ) == p0 );
	ENSURE( FractureBounded( w ) );
	b3DestroyWorld( w );
	return 0;
}

static int FractureConvertPreservesGravityScale( void )
{
	b3WorldId w = FractureMakeWorld( 1 );
	FractureMakeGround( w );

	b3BoxHull box = b3MakeBoxHull( 0.35f, 0.08f, 0.5f );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = ( b3Pos ){ 0.0f, 5.0f, 0.0f };
	bd.gravityScale = 0.0f;
	bd.angularVelocity = ( b3Vec3 ){ 0.01f, 5.0f, 0.01f };
	b3BodyId body = b3CreateBody( w, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateHullShape( body, &sd, &box.base );

	b3World_MakeBodyFracture( w, body, b3GetFractureMaterial( b3_fractureStone ), NULL );
	FractureStepN( w, 120 );

	DomCollect c;
	CollectAll( w, &c );
	int dyn = 0;
	float minY = 1.0e9f, maxAng = 0.0f;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			dyn++;
			float y = b3Body_GetWorldCenter( c.ids[i] ).y;
			minY = y < minY ? y : minY;
			float ang = b3Length( b3Body_GetAngularVelocity( c.ids[i] ) );
			maxAng = ang > maxAng ? ang : maxAng;
		}
	}
	ENSURE( dyn >= 1 );
	ENSURE( minY > 4.0f );
	ENSURE( maxAng > 1.0f );
	b3DestroyWorld( w );
	return 0;
}

static int FractureConvertCompound( void )
{
	b3WorldId w = FractureMakeWorld( 1 );
	FractureMakeGround( w );

	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = ( b3Pos ){ 0.0f, 4.0f, 0.0f };
	bd.gravityScale = 0.0f;
	b3BodyId body = b3CreateBody( w, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3HullData* cyl = b3CreateCylinder( 1.2f, 0.4f, 0.0f, 16 );
	b3BoxHull box = b3MakeBoxHull( 2.0f, 0.1f, 0.2f );
	b3CreateHullShape( body, &sd, cyl );
	b3CreateHullShape( body, &sd, &box.base );
	b3DestroyHull( cyl );

	ENSURE( b3World_MakeBodyFracture( w, body, b3GetFractureMaterial( b3_fractureStone ), NULL ) == 1 );
	ENSURE( b3World_GetFractureBodyCount( w ) == 1 );

	DomCollect c;
	CollectAll( w, &c );
	b3BodyId conv = c.ids[0];
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3Body_GetType( c.ids[i] ) == b3_dynamicBody )
		{
			conv = c.ids[i];
		}
	}
	ENSURE( b3Body_GetShapeCount( conv ) == 2 );

	FractureStepN( w, 60 );
	ENSURE( b3World_GetFractureBodyCount( w ) == 1 );
	ENSURE( b3Body_GetWorldCenter( conv ).y > 3.0f );

	FractureFireBall( w, ( b3Vec3 ){ 0.0f, 4.0f, 12.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -80.0f }, 1.0f, 4000.0f );
	FractureStepN( w, 120 );
	// The hit either knocked the parts apart or pulverised one of them.
	CollectAll( w, &c );
	int fractureShapes = 0;
	for ( int i = 0; i < c.count; ++i )
	{
		if ( b3World_IsFractureBody( w, c.ids[i] ) )
		{
			fractureShapes += b3Body_GetShapeCount( c.ids[i] );
		}
	}
	ENSURE( b3World_GetFractureBodyCount( w ) > 1 || fractureShapes < 2 );
	ENSURE( FractureBounded( w ) );
	b3DestroyWorld( w );
	return 0;
}

// Frozen bodies collide but take no damage.
static int FractureFrozen( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[12 * 12 * 2];
	int n = FractureBoxCells( cells, 12, 12, 2, -6, 0, -1 );
	b3FractureDef def = b3DefaultFractureDef();
	def.isStatic = true;
	b3World_CreateFractureVoxels( worldId, cells, n, b3GetFractureMaterial( b3_fractureGlass ), &def );
	DomCollect c;
	CollectAll( worldId, &c );
	ENSURE( c.count == 1 );
	b3World_RemoveVoxelBodyFracture( worldId, c.ids[0] );
	FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 6.5f, 6.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -40.0f }, 1.0f, 2000.0f );
	FractureStepN( worldId, 60 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );
	b3DestroyWorld( worldId );
	return 0;
}

// A voxel body the test keeps owning (b3FractureDef::keepBody), with its origin at the centre of cell zero.
typedef struct FractureKept
{
	b3BodyId body;
	b3ShapeId shape;
	b3VoxelData* data;
} FractureKept;

static FractureKept FractureMakeKept( b3WorldId worldId, b3BodyType type, b3Pos position, b3Vec3 velocity,
									  const b3Vec3i* cells, int count, b3FractureMaterialType materialType )
{
	b3FractureMaterial material = b3GetFractureMaterial( materialType );
	FractureKept kept;
	kept.data = b3CreateVoxelData( cells, count, 1.0f );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = type;
	bd.position = position;
	bd.linearVelocity = velocity;
	kept.body = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = material.density;
	kept.shape = b3CreateVoxelShape( kept.body, &sd, kept.data );
	b3FractureDef def = b3DefaultFractureDef();
	def.keepBody = true;
	int bound = b3World_MakeVoxelBodyFracture( worldId, kept.body, material, &def );
	if ( bound != 1 )
	{
		kept.body = b3_nullBodyId;
	}
	return kept;
}

typedef struct FractureRemoved
{
	int destroyed; // crushed cells
	int detached;  // cells in parts that broke off
	int parts;	   // parts that broke off
	int stale;	   // reported cells still in the shape (must be 0 unless the body was emptied)
	int foreign;   // removals reported for another body
} FractureRemoved;

// Step and total the cells that left the kept body, checking each step that they also left its voxel shape.
static void FractureStepKept( b3WorldId worldId, const FractureKept* kept, int steps, FractureRemoved* out )
{
	for ( int i = 0; i < steps; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
		b3FractureRemovals removals = b3World_GetFractureRemovals( worldId );
		for ( int r = 0; r < removals.count; ++r )
		{
			const b3FractureRemoval* removal = removals.removals + r;
			if ( B3_ID_EQUALS( removal->bodyId, kept->body ) == false )
			{
				out->foreign += 1;
				continue;
			}
			if ( removal->detached )
			{
				out->detached += removal->cellCount;
				out->parts += 1;
			}
			else
			{
				out->destroyed += removal->cellCount;
			}
			for ( int k = 0; k < removal->cellCount; ++k )
			{
				out->stale += b3VoxelData_IsSolid( kept->data, removal->cells[k] ) ? 1 : 0;
			}
		}
	}
}

// A kept static wall is carved in place: crushed cells are reported, no bodies are made, and the application's
// body, shape and voxel data survive.
static int FractureKeptCarves( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[20 * 12 * 3];
	int n = FractureBoxCells( cells, 20, 12, 3, -10, 0, -1 );
	FractureKept kept = FractureMakeKept( worldId, b3_staticBody, ( b3Pos ){ 0.0f, 0.5f, 0.0f }, b3Vec3_zero, cells, n,
										  b3_fractureConcrete );
	ENSURE( B3_IS_NON_NULL( kept.body ) );
	ENSURE( b3Body_IsValid( kept.body ) );
	ENSURE( b3World_IsFractureBody( worldId, kept.body ) );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n );

	FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 6.0f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -50.0f }, 0.8f, 3000.0f );
	FractureRemoved removed = { 0 };
	FractureStepKept( worldId, &kept, 60, &removed );

	DomCollect c;
	CollectAll( worldId, &c );
	int lost = removed.destroyed + removed.detached;
	printf( "    kept carve: %d destroyed, %d detached in %d parts, %d bodies\n", removed.destroyed, removed.detached,
			removed.parts, c.count );
	ENSURE( removed.destroyed > 0 );
	ENSURE( removed.stale == 0 && removed.foreign == 0 );
	ENSURE( b3Body_IsValid( kept.body ) && b3Shape_IsValid( kept.shape ) ); // the same body and shape
	ENSURE( b3Body_GetType( kept.body ) == b3_staticBody );
	ENSURE( b3World_IsFractureBody( worldId, kept.body ) );
	ENSURE( c.count == 2 ); // the wall and the ball: nothing was spawned
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == n - lost );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n - lost );
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 1 );
	b3DestroyWorld( worldId );
	b3DestroyVoxelData( kept.data );
	return 0;
}

// A kept body thrown into a wall breaks apart: the parts are reported with their velocity instead of becoming bodies.
static int FractureKeptBreaks( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	FractureMakeGround( worldId );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position = ( b3Pos ){ 0.0f, 6.0f, -2.0f };
	b3BodyId wall = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull wh = b3MakeBoxHull( 10.0f, 6.0f, 1.0f );
	b3CreateHullShape( wall, &sd, &wh.base );

	b3Vec3i cells[6 * 6 * 6];
	int n = FractureBoxCells( cells, 6, 6, 6, 0, 0, 0 );
	FractureKept kept = FractureMakeKept( worldId, b3_dynamicBody, ( b3Pos ){ -2.5f, 3.5f, 4.5f },
										  ( b3Vec3 ){ 0.0f, 0.0f, -60.0f }, cells, n, b3_fractureConcrete );
	ENSURE( B3_IS_NON_NULL( kept.body ) );

	FractureRemoved removed = { 0 };
	float fastest = 0.0f;
	for ( int i = 0; i < 60; ++i )
	{
		FractureStepKept( worldId, &kept, 1, &removed );
		b3FractureRemovals removals = b3World_GetFractureRemovals( worldId );
		for ( int r = 0; r < removals.count; ++r )
		{
			fastest = b3MaxFloat( fastest, b3Length( removals.removals[r].linearVelocity ) );
		}
	}

	DomCollect c;
	CollectAll( worldId, &c );
	printf( "    kept break: %d destroyed, %d detached in %d parts, fastest %.1f m/s, %d bodies\n", removed.destroyed,
			removed.detached, removed.parts, fastest, c.count );
	ENSURE( removed.destroyed + removed.detached > 0 );
	ENSURE( removed.stale == 0 && removed.foreign == 0 );
	ENSURE( fastest < 61.0f ); // parts never outrun the body that broke
	ENSURE( b3Body_IsValid( kept.body ) );
	ENSURE( b3Body_GetType( kept.body ) == b3_dynamicBody );
	ENSURE( c.count == 3 ); // ground, wall and the kept body
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == n - removed.destroyed - removed.detached );
	ENSURE( FractureBounded( worldId ) );
	b3DestroyWorld( worldId );
	b3DestroyVoxelData( kept.data );
	return 0;
}

// A kept body may have joints: it is never replaced, so they stay valid.
static int FractureKeptJoints( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[27];
	int n = FractureBoxCells( cells, 3, 3, 3, 0, 0, 0 );
	b3VoxelData* data = b3CreateVoxelData( cells, n, 1.0f );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	b3BodyId body = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateVoxelShape( body, &sd, data );
	bd.type = b3_staticBody;
	bd.position = ( b3Pos ){ 0.0f, 5.0f, 0.0f };
	b3BodyId anchor = b3CreateBody( worldId, &bd );
	b3DistanceJointDef jd = b3DefaultDistanceJointDef();
	jd.base.bodyIdA = anchor;
	jd.base.bodyIdB = body;
	jd.length = 5.0f;
	b3JointId joint = b3CreateDistanceJoint( worldId, &jd );

	// Replacing the body would orphan the joint, so a plain conversion refuses. Keeping it is fine.
	ENSURE( b3World_MakeVoxelBodyFracture( worldId, body, b3GetFractureMaterial( b3_fractureStone ), NULL ) == 0 );
	b3FractureDef def = b3DefaultFractureDef();
	def.keepBody = true;
	ENSURE( b3World_MakeVoxelBodyFracture( worldId, body, b3GetFractureMaterial( b3_fractureStone ), &def ) == 1 );
	ENSURE( b3World_MakeVoxelBodyFracture( worldId, body, b3GetFractureMaterial( b3_fractureStone ), &def ) == 0 );
	FractureStepN( worldId, 30 );
	ENSURE( b3Body_IsValid( body ) && b3Joint_IsValid( joint ) );
	ENSURE( b3World_IsFractureBody( worldId, body ) );
	b3DestroyWorld( worldId );
	b3DestroyVoxelData( data );
	return 0;
}

// The application's own edits to a kept shape are tracked, and releasing the body leaves it intact.
static int FractureKeptEdits( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3Vec3i cells[4 * 4 * 4];
	int n = FractureBoxCells( cells, 4, 4, 4, 0, 0, 0 );
	FractureKept kept =
		FractureMakeKept( worldId, b3_staticBody, ( b3Pos ){ 0.0f, 0.5f, 0.0f }, b3Vec3_zero, cells, n, b3_fractureStone );
	ENSURE( B3_IS_NON_NULL( kept.body ) );

	// a column outside the current bounds, one cell twice, and one cell already there
	b3Vec3i added[6] = { { 0, 4, 0 }, { 0, 5, 0 }, { 0, 6, 0 }, { 0, 6, 0 }, { -3, 0, 0 }, { 1, 1, 1 } };
	b3VoxelShape_AddCells( kept.shape, added, NULL, 6 );
	b3World_UpdateFractureVoxels( worldId, kept.body, added, 6, NULL, 0 );
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == n + 4 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n + 4 );

	b3Vec3i removedCells[3] = { { 0, 6, 0 }, { 2, 2, 2 }, { 9, 9, 9 } };
	b3VoxelShape_RemoveCells( kept.shape, removedCells, 3 );
	b3World_UpdateFractureVoxels( worldId, kept.body, NULL, 0, removedCells, 3 );
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == n + 2 );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == n + 2 );

	// The grown column takes damage like the rest: a shot at it carves cells that were never part of the original.
	FractureFireBall( worldId, ( b3Vec3 ){ 0.0f, 6.0f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -60.0f }, 0.5f, 7800.0f );
	FractureRemoved removed = { 0 };
	FractureStepKept( worldId, &kept, 40, &removed );
	printf( "    kept edits: shot at the added column destroyed %d, detached %d\n", removed.destroyed, removed.detached );
	ENSURE( removed.destroyed + removed.detached > 0 );
	ENSURE( removed.stale == 0 );
	int left = n + 2 - removed.destroyed - removed.detached;
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == left );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == left );

	// Releasing forgets the body, but it keeps its shape and cells.
	b3World_RemoveVoxelBodyFracture( worldId, kept.body );
	ENSURE( b3World_IsFractureBody( worldId, kept.body ) == false );
	ENSURE( b3World_GetFractureVoxelCount( worldId ) == 0 );
	ENSURE( b3Body_IsValid( kept.body ) && b3Shape_IsValid( kept.shape ) );
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == left );
	FractureStepN( worldId, 10 );
	ENSURE( b3World_GetFractureRemovals( worldId ).count == 0 );
	b3DestroyWorld( worldId );
	b3DestroyVoxelData( kept.data );
	return 0;
}

// A kept body crushed completely is released, keeps one cell in its shape (a voxel shape is never empty) and
// still exists: what happens to it is the application's decision.
static int FractureKeptEmptied( void )
{
	b3WorldId worldId = FractureMakeWorld( 1 );
	b3FractureTuning tuning = b3World_GetFractureTuning( worldId );
	tuning.maxCrushFraction = 1.0f;
	tuning.debrisFraction = 0.0f;
	b3World_SetFractureTuning( worldId, tuning );
	b3Vec3i cells[8];
	int n = FractureBoxCells( cells, 2, 2, 2, 0, 0, 0 );
	FractureKept kept =
		FractureMakeKept( worldId, b3_staticBody, ( b3Pos ){ 0.0f, 0.5f, 0.0f }, b3Vec3_zero, cells, n, b3_fractureGlass );
	ENSURE( B3_IS_NON_NULL( kept.body ) );

	FractureFireBall( worldId, ( b3Vec3 ){ 0.5f, 1.0f, 8.0f }, ( b3Vec3 ){ 0.0f, 0.0f, -40.0f }, 1.5f, 7800.0f );
	FractureRemoved removed = { 0 };
	FractureStepKept( worldId, &kept, 40, &removed );
	printf( "    kept emptied: %d destroyed, %d detached, %d still in the shape\n", removed.destroyed, removed.detached,
			removed.stale );
	ENSURE( removed.destroyed + removed.detached == n );			// everything is reported
	ENSURE( removed.stale == 1 );									// one cell stays in the shape
	ENSURE( b3VoxelData_GetCellCount( kept.data ) == 1 );
	ENSURE( b3Body_IsValid( kept.body ) && b3Shape_IsValid( kept.shape ) );
	ENSURE( b3World_IsFractureBody( worldId, kept.body ) == false ); // released
	ENSURE( b3World_GetFractureBodyCount( worldId ) == 0 );
	b3DestroyWorld( worldId );
	b3DestroyVoxelData( kept.data );
	return 0;
}

int FractureTest( void )
{
	RUN_SUBTEST( FractureSmashesWall );
	RUN_SUBTEST( FractureSmallShotDents );
	RUN_SUBTEST( FractureSlamsChip );
	RUN_SUBTEST( FractureDeterministic );
	RUN_SUBTEST( FractureRestingNeverBreaks );
	RUN_SUBTEST( FractureEnergyScales );
	RUN_SUBTEST( FractureDamageAccumulates );
	RUN_SUBTEST( FracturePenetrates );
	RUN_SUBTEST( FractureDrillsThrough );
	RUN_SUBTEST( FractureDrillStops );
	RUN_SUBTEST( FractureNoEnergyGain );
	RUN_SUBTEST( FractureHardHitFragments );
	RUN_SUBTEST( FractureTerrain );
	RUN_SUBTEST( FractureCarvesInPlace );
	RUN_SUBTEST( FractureNeckSplits );
	RUN_SUBTEST( FractureSeparateInputs );
	RUN_SUBTEST( FractureMaterialsDiffer );
	RUN_SUBTEST( FractureLosesAnchors );
	RUN_SUBTEST( FractureConvexRests );
	RUN_SUBTEST( FractureConvexShatters );
	RUN_SUBTEST( FractureConvexCantileverHolds );
	RUN_SUBTEST( FractureDebrisBudget );
	RUN_SUBTEST( FractureConvertBody );
	RUN_SUBTEST( FractureConvertVoxelBody );
	RUN_SUBTEST( FractureDestructibleDominoesTopple );
	RUN_SUBTEST( FractureConvertPreservesMass );
	RUN_SUBTEST( FractureConvertPreservesGravityScale );
	RUN_SUBTEST( FractureConvertCompound );
	RUN_SUBTEST( FractureFrozen );
	RUN_SUBTEST( FractureKeptCarves );
	RUN_SUBTEST( FractureKeptBreaks );
	RUN_SUBTEST( FractureKeptJoints );
	RUN_SUBTEST( FractureKeptEdits );
	RUN_SUBTEST( FractureKeptEmptied );
	return 0;
}
