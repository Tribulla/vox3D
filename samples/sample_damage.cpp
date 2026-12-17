#include "voxel_sample.h"

static bool VoxAnchorLowY( b3Vec3i cell, void* context )
{
	return cell.y < *(int*)context;
}

struct EndsContext
{
	int lo, hi;
};

static bool VoxAnchorEndsX( b3Vec3i cell, void* context )
{
	EndsContext* e = (EndsContext*)context;
	return cell.x < e->lo || cell.x >= e->hi;
}

// The same shot at every built-in material.
class DamageMaterials : public VoxelSample
{
public:
	explicit DamageMaterials( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -10.0f, 10.0f, 62.0f, { 0.0f, 5.0f, 0.0f } );
	}

	void BuildScene() override
	{
		m_base = 1;
		b3FractureDef def = b3DefaultFractureDef();
		def.anchor = VoxAnchorLowY;
		def.anchorContext = &m_base;
		for ( int i = 0; i < 6; ++i )
		{
			std::vector<b3Vec3i> cells;
			AppendBox( cells, 6, 10, 2, -27 + 9 * i, 0, -1 );
			AddVoxels( cells, Material( (b3FractureMaterialType)i ), &def );
		}
	}

	void Fire()
	{
		for ( int i = 0; i < 6; ++i )
		{
			FireBall( { -24.0f + 9.0f * i, 5.5f, 22.0f }, { 0.0f, 0.0f, -m_speed }, 1.0f, 0xC0C0C8, 3500.0f );
		}
	}

	void OnStep() override
	{
		if ( m_stepCount == 30 )
		{
			Fire();
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
		{
			Fire();
		}
	}

	bool ExtraControls() override
	{
		ImGui::SliderFloat( "Shot speed", &m_speed, 5.0f, 80.0f, "%.0f m/s" );
		return false;
	}

	void ExtraHud() override
	{
		DrawTextLine( "L->R: concrete  brick  stone  wood  glass  metal    Space: fire a volley at %.0f m/s", m_speed );
	}

	int m_base = 1;
	float m_speed = 35.0f;
};

// Light hits that cannot break anything on their own wear a pillar down until it gives.
class DamageWearDown : public VoxelSample
{
public:
	explicit DamageWearDown( SampleContext* context )
		: VoxelSample( context )
	{
		m_showDamage = true;
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -40.0f, 10.0f, 34.0f, { 0.0f, 6.0f, 0.0f } );
	}

	void BuildScene() override
	{
		m_base = 1;
		b3FractureDef def = b3DefaultFractureDef();
		def.anchor = VoxAnchorLowY;
		def.anchorContext = &m_base;
		std::vector<b3Vec3i> cells;
		AppendBox( cells, 4, 12, 4, -2, 0, -2 );
		AddVoxels( cells, Material( b3_fractureStone ), &def );
		m_shots = 0;
	}

	void OnStep() override
	{
		if ( m_auto && m_stepCount > 0 && ( m_stepCount % 20 ) == 0 )
		{
			FireBall( { 0.0f, 6.5f, 16.0f }, { 0.0f, 0.0f, -18.0f }, 0.4f, 0xE0D060, 4500.0f );
			m_shots++;
		}
	}

	bool ExtraControls() override
	{
		ImGui::Checkbox( "Auto fire", &m_auto );
		return false;
	}

	void ExtraHud() override
	{
		DrawTextLine( "pellets fired: %d - each leaves damage behind (N toggles the heat overlay)", m_shots );
	}

	int m_base = 1;
	int m_shots = 0;
	bool m_auto = true;
};

// A slug punches through a row of thin panels. It pays for every voxel it crushes and keeps the rest of its
// energy, so it slows down panel by panel until it cannot afford the next one. Lower Penetration to make it lose
// more at each panel.
class DamagePenetration : public VoxelSample
{
public:
	explicit DamagePenetration( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -55.0f, 14.0f, 50.0f, { 0.0f, 5.0f, -6.0f } );
	}

	void BuildScene() override
	{
		m_ends = { -4, 4 };
		b3FractureDef def = b3DefaultFractureDef();
		def.anchor = VoxAnchorEndsX;
		def.anchorContext = &m_ends;
		const b3FractureMaterialType mats[5] = { b3_fractureGlass, b3_fractureWood, b3_fractureGlass, b3_fractureBrick,
												 b3_fractureGlass };
		for ( int i = 0; i < 5; ++i )
		{
			std::vector<b3Vec3i> cells;
			AppendBox( cells, 10, 10, 1, -5, 0, -4 * i );
			AddVoxels( cells, Material( mats[i] ), &def );
		}
	}

	void Fire()
	{
		m_slug = FireBall( { 0.0f, 5.5f, 18.0f }, { 0.0f, 0.0f, -70.0f }, 0.6f, 0xE0D060, 3000.0f );
	}

	void OnStep() override
	{
		if ( m_stepCount == 30 )
		{
			Fire();
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
		{
			Fire();
		}
	}

	void ExtraHud() override
	{
		DrawTextLine( "Space: fire a slug through glass / wood / glass / brick / glass" );
		if ( b3Body_IsValid( m_slug ) )
		{
			float speed = b3Length( b3Body_GetLinearVelocity( m_slug ) );
			float energy = 0.5f * b3Body_GetMass( m_slug ) * speed * speed;
			DrawTextLine( "slug: %.1f m/s, %.2f MJ (fired at 70 m/s, 6.65 MJ)", speed, 1.0e-6f * energy );
		}
	}

	EndsContext m_ends = { 0, 0 };
	b3BodyId m_slug = b3_nullBodyId;
};

// Crates of each material dropped from rising heights: impact energy grows with the drop.
class DamageDropTest : public VoxelSample
{
public:
	explicit DamageDropTest( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -30.0f, 22.0f, 64.0f, { 0.0f, 8.0f, 0.0f } );
	}

	void BuildScene() override
	{
		Drop();
	}

	void Drop()
	{
		const b3FractureMaterialType mats[4] = { b3_fractureConcrete, b3_fractureBrick, b3_fractureWood, b3_fractureGlass };
		for ( int m = 0; m < 4; ++m )
		{
			for ( int h = 0; h < 4; ++h )
			{
				std::vector<b3Vec3i> cells;
				AppendBox( cells, 4, 4, 4, -18 + 10 * h, 6 + 8 * h, -16 + 9 * m );
				AddVoxels( cells, Material( mats[m] ) );
			}
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
		{
			Drop();
		}
	}

	void ExtraHud() override
	{
		DrawTextLine( "rows: concrete  brick  wood  glass    columns: higher drops    Space: drop again" );
	}
};

// Shoot out the base: the tower falls and its top smashes on landing.
class DamageTopple : public VoxelSample
{
public:
	explicit DamageTopple( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -40.0f, 12.0f, 70.0f, { 6.0f, 12.0f, 0.0f } );
	}

	void BuildScene() override
	{
		std::vector<b3Vec3i> cells;
		AppendBox( cells, 4, m_height, 4, -2, 0, -2 );
		AddVoxels( cells, Material( b3_fractureConcrete ) );
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
		{
			FireBall( { -18.0f, 2.0f, 0.0f }, { 50.0f, 0.0f, 0.0f }, 1.4f, 0x9090A0, 3000.0f );
		}
	}

	bool ExtraControls() override
	{
		if ( ImGui::SliderInt( "Height", &m_height, 10, 44 ) )
		{
			Rebuild();
			return true;
		}
		return false;
	}

	void ExtraHud() override
	{
		DrawTextLine( "tower height %d - stands forever on its own; Space: hit the base", m_height );
	}

	int m_height = 32;
};

// An anchored cantilever holds its own weight indefinitely; a weight dropped on the tip snaps it.
class DamageCantilever : public VoxelSample
{
public:
	explicit DamageCantilever( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -35.0f, 10.0f, 54.0f, { 6.0f, 14.0f, 0.0f } );
	}

	void BuildScene() override
	{
		std::vector<b3Vec3i> cells;
		AppendBox( cells, m_length, 3, 4, -6, 14, -2 );
		m_anchorThreshold = -2;
		b3FractureDef def = b3DefaultFractureDef();
		def.anchor = VoxAnchorLowX;
		def.anchorContext = &m_anchorThreshold;
		AddVoxels( cells, Material( b3_fractureConcrete ), &def );
	}

	void OnKey( int key ) override
	{
		if ( key != KEY_SPACE )
		{
			return;
		}
		std::vector<b3Vec3i> block;
		int tip = -6 + m_length - 4;
		AppendBox( block, 3, 3, 3, tip, 30, -1 );
		AddVoxels( block, Material( b3_fractureMetal ) );
	}

	bool ExtraControls() override
	{
		if ( ImGui::SliderInt( "Length", &m_length, 8, 40 ) )
		{
			Rebuild();
			return true;
		}
		return false;
	}

	void ExtraHud() override
	{
		DrawTextLine( "cantilever length %d - Space: drop a metal block on the tip", m_length );
	}

	int m_length = 24;
	int m_anchorThreshold = 0;
};

class DamageArch : public VoxelSample
{
public:
	explicit DamageArch( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -25.0f, 10.0f, 50.0f, { 0.0f, 8.0f, 0.0f } );
	}

	void BuildScene() override
	{
		std::vector<b3Vec3i> cells;
		AppendVoxelArch( cells, -13, 0, -3, 27, 14, 3, 6 );
		AddVoxels( cells, Material( b3_fractureStone ) );
	}

	void OnKey( int key ) override
	{
		if ( key != KEY_SPACE )
		{
			return;
		}
		std::vector<b3Vec3i> block;
		AppendBox( block, 4, 4, 4, -2, 34, -2 );
		AddVoxels( block, Material( b3_fractureMetal ) );
	}

	void ExtraHud() override
	{
		DrawTextLine( "Space: drop a metal block onto the crown" );
	}
};

class DamageJenga : public VoxelSample
{
public:
	explicit DamageJenga( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -30.0f, 14.0f, 52.0f, { 0.0f, 14.0f, 0.0f } );
	}

	void BuildScene() override
	{
		int layers = m_isDebug ? 9 : 15;
		for ( int L = 0; L < layers; ++L )
		{
			int y = L * 2;
			for ( int b = 0; b < 3; ++b )
			{
				std::vector<b3Vec3i> cells;
				if ( L % 2 == 0 )
					AppendBox( cells, 9, 2, 3, -4, y, -4 + b * 3 );
				else
					AppendBox( cells, 3, 2, 9, -4 + b * 3, y, -4 );
				AddVoxels( cells, Material( b3_fractureWood ) );
			}
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
			FireBall( { 0.0f, 6.0f, 20.0f }, { 0.0f, 0.0f, -45.0f }, 1.2f, 0x9090A0, 400.0f );
	}

	void ExtraHud() override
	{
		DrawTextLine( "Space: knock a block out of the stack" );
	}
};

class DamageSilo : public VoxelSample
{
public:
	explicit DamageSilo( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -30.0f, 10.0f, 56.0f, { 0.0f, 14.0f, 0.0f } );
	}

	void BuildScene() override
	{
		std::vector<b3Vec3i> cells;
		AppendVoxelPipe( cells, 0, 0, 0, 5, 2, m_isDebug ? 18 : 30 );
		AddVoxels( cells, Material( b3_fractureBrick ) );
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
			FireBall( { 0.0f, 4.0f, 26.0f }, { 0.0f, 0.0f, -55.0f }, 2.5f, 0x9090A0, 800.0f );
	}

	void ExtraHud() override
	{
		DrawTextLine( "hollow brick chimney - Space: blast the base and fell it" );
	}
};

// Static voxel ground. Only the bottom layer is anchored, so the terrain is one static body that never moves.
// Hits carve craters into it in place, and anything cracked loose that no longer reaches the bedrock breaks
// out as its own dynamic body.
static bool TerrainBedrock( b3Vec3i cell, void* context )
{
	(void)context;
	return cell.y < 1;
}

class DamageTerrain : public VoxelSample
{
public:
	explicit DamageTerrain( SampleContext* context )
		: VoxelSample( context )
	{
		m_showDamage = true;
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -35.0f, 32.0f, 82.0f, { 0.0f, 3.0f, 0.0f } );
	}

	static int Height( int x, int z )
	{
		float fx = (float)x, fz = (float)z;
		float h = 5.5f + 2.5f * sinf( fx * 0.16f ) * cosf( fz * 0.13f ) + 1.5f * sinf( ( fx + 2.0f * fz ) * 0.07f ) +
				  0.8f * cosf( fx * 0.31f - fz * 0.27f );
		return h < 2.0f ? 2 : (int)h;
	}

	void BuildScene() override
	{
		int half = m_isDebug ? 18 : 30;
		std::vector<b3Vec3i> cells;
		for ( int x = -half; x < half; ++x )
		{
			for ( int z = -half; z < half; ++z )
			{
				int h = Height( x, z );
				for ( int y = 0; y < h; ++y )
				{
					cells.push_back( b3Vec3i{ x, y, z } );
				}
			}
		}

		// an earthy rock: breaks off in chunks of about 5 x 3 x 5 voxels
		b3FractureMaterial rock = Material( b3_fractureStone );
		rock.toughness = 1.2e6f;
		rock.brittleness = 2.3f;
		rock.grainSize = { 5.0f, 3.0f, 5.0f };
		rock.friction = 0.8f;
		rock.color = 0x8A7A62;

		b3FractureDef def = b3DefaultFractureDef();
		def.anchor = TerrainBedrock;
		AddVoxels( cells, rock, &def );
		m_terrainVoxels = (int)cells.size();
		m_terrainCrushed = 0;
		m_terrainPieces = 0;
		m_meteorCount = 0;
		m_seed = 12345u;
		m_extent = (float)( half - 4 );
	}

	float Random( float lo, float hi )
	{
		m_seed = m_seed * 1664525u + 1013904223u;
		return lo + ( hi - lo ) * (float)( m_seed >> 8 ) * ( 1.0f / 16777216.0f );
	}

	void Meteor()
	{
		float x = Random( -m_extent, m_extent ), z = Random( -m_extent, m_extent );
		b3Vec3 velocity = { Random( -8.0f, 8.0f ), -m_meteorSpeed, Random( -8.0f, 8.0f ) };
		b3Vec3 start = { x - velocity.x * 0.8f, 45.0f, z - velocity.z * 0.8f };
		// keep at most MaxMeteors meteors: the oldest one makes room for the new one
		int slot = m_meteorCount % MaxMeteors;
		if ( B3_IS_NON_NULL( m_meteors[slot] ) && b3Body_IsValid( m_meteors[slot] ) )
		{
			b3DestroyBody( m_meteors[slot] );
		}
		m_meteors[slot] = FireBall( start, velocity, m_meteorRadius, 0xC05030, 3000.0f );
		m_meteorCount += 1;
	}

	void DropBoulder()
	{
		int x = (int)Random( -m_extent, m_extent ), z = (int)Random( -m_extent, m_extent );
		std::vector<b3Vec3i> cells;
		AppendVoxelSphere( cells, x, 40, z, 2 );
		AddVoxels( cells, Material( b3_fractureStone ) );
	}

	void OnStep() override
	{
		if ( m_autoMeteors && m_stepCount > 30 && ( m_stepCount % m_meteorPeriod ) == 0 )
		{
			Meteor();
		}

		// tally what happened to the terrain: it is the only static destructible body
		b3FractureEvents events = b3World_GetFractureEvents( m_worldId );
		for ( int i = 0; i < events.count; ++i )
		{
			const b3FractureEvent* e = events.events + i;
			if ( b3Body_IsValid( e->bodyId ) && b3Body_GetType( e->bodyId ) == b3_staticBody )
			{
				m_terrainCrushed += e->crushedCount;
				m_terrainPieces += e->fragmentCount;
			}
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
		{
			Meteor();
		}
	}

	bool ExtraControls() override
	{
		if ( ImGui::CollapsingHeader( "Terrain", ImGuiTreeNodeFlags_DefaultOpen ) )
		{
			ImGui::Checkbox( "Meteor shower", &m_autoMeteors );
			ImGui::SliderInt( "Meteor period (steps)", &m_meteorPeriod, 10, 240 );
			ImGui::SliderFloat( "Meteor radius", &m_meteorRadius, 0.5f, 3.0f, "%.1f m" );
			ImGui::SliderFloat( "Meteor speed", &m_meteorSpeed, 10.0f, 90.0f, "%.0f m/s" );
			if ( ImGui::Button( "Meteor (Space)" ) )
			{
				Meteor();
			}
			ImGui::SameLine();
			if ( ImGui::Button( "Drop boulder" ) )
			{
				DropBoulder();
			}
		}
		return false;
	}

	void ExtraHud() override
	{
		DrawTextLine( "static terrain: %d voxels, %d destroyed, %d pieces broken out    meteors %d", m_terrainVoxels,
					  m_terrainCrushed, m_terrainPieces, m_meteorCount );
		DrawTextLine( "Space: meteor    panel: meteor shower, drop a boulder" );
	}

	static constexpr int MaxMeteors = 16;
	b3BodyId m_meteors[MaxMeteors] = {};
	int m_meteorCount = 0;
	int m_terrainVoxels = 0;
	int m_terrainCrushed = 0;
	int m_terrainPieces = 0;
	uint32_t m_seed = 12345u;
	float m_extent = 26.0f;
	bool m_autoMeteors = true;
	int m_meteorPeriod = 60;
	float m_meteorRadius = 1.5f;
	float m_meteorSpeed = 50.0f;
};

#define DAMAGE_SAMPLE( Class, name )                                                                                   \
	static Sample* Create##Class( SampleContext* context )                                                             \
	{                                                                                                                  \
		return new Class( context );                                                                                   \
	}                                                                                                                  \
	static int sample_##Class = RegisterSample( "Damage", name, Create##Class )

DAMAGE_SAMPLE( DamageMaterials, "Materials" );
DAMAGE_SAMPLE( DamageWearDown, "Wear Down" );
DAMAGE_SAMPLE( DamagePenetration, "Penetration" );
DAMAGE_SAMPLE( DamageDropTest, "Drop Test" );
DAMAGE_SAMPLE( DamageTopple, "Tower Topple" );
DAMAGE_SAMPLE( DamageCantilever, "Cantilever" );
DAMAGE_SAMPLE( DamageArch, "Arch" );
DAMAGE_SAMPLE( DamageJenga, "Jenga" );
DAMAGE_SAMPLE( DamageSilo, "Silo" );
DAMAGE_SAMPLE( DamageTerrain, "Voxel Terrain" );
