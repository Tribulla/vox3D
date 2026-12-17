#include "voxel_sample.h"

class BenchVoxelWall : public VoxelSample
{
public:
	explicit BenchVoxelWall( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -18.0f, 16.0f, 90.0f, { 0.0f, 12.0f, 0.0f } );
	}

	void BuildScene() override
	{
		int w = ( m_isDebug ? 6 : 8 ) * m_scale;
		int h = ( m_isDebug ? 3 : 4 ) * m_scale;
		std::vector<b3Vec3i> cells;
		AppendBox( cells, w, h, 3, -w / 2, 0, -1 );
		AddVoxels( cells, Material( b3_fractureConcrete ) );
	}

	bool ExtraControls() override
	{
		if ( ImGui::SliderInt( "Wall scale", &m_scale, 2, 6 ) )
		{
			Rebuild();
			return true;
		}
		return false;
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
			FireBall( { 0.0f, 12.0f, 40.0f }, { 0.0f, 0.0f, -55.0f }, 3.0f, 0x9090A0, 1300.0f );
	}

	void ExtraHud() override
	{
		HudProfile();
		DrawTextLine( "Space/Shift+Left: smash    (raise Wall scale for more voxels)" );
	}

	int m_scale = 5;
};

class BenchVoxelRain : public VoxelSample
{
public:
	explicit BenchVoxelRain( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -20.0f, 22.0f, 70.0f, { 0.0f, 6.0f, 0.0f } );
	}

	void BuildScene() override
	{
		m_spawn = 0;
	}

	void OnStep() override
	{
		int period = m_isDebug ? 12 : 6;
		int maxBlocks = m_isDebug ? 50 : 110;
		if ( m_spawn < maxBlocks && m_stepCount > 0 && ( m_stepCount % period ) == 0 )
		{
			int x = -18 + 4 * ( m_spawn % 10 );
			int z = -12 + 4 * ( ( m_spawn / 10 ) % 7 );
			std::vector<b3Vec3i> cells;
			AppendBox( cells, 3, 3, 3, x, 34, z );
			static const b3FractureMaterialType mats[] = { b3_fractureConcrete, b3_fractureBrick, b3_fractureGlass };
			AddVoxels( cells, Material( mats[m_spawn % 3] ) );
			m_spawn++;
		}
	}

	void ExtraHud() override
	{
		HudProfile();
		DrawTextLine( "raining blocks: %d    (each one chips or shatters on landing)", m_spawn );
	}

	int m_spawn = 0;
};

class BenchCollapseStorm : public VoxelSample
{
public:
	explicit BenchCollapseStorm( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -16.0f, 18.0f, 96.0f, { 0.0f, 14.0f, 0.0f } );
	}

	void BuildScene() override
	{
		int w = m_isDebug ? 28 : 44;
		int h = m_isDebug ? 16 : 26;
		std::vector<b3Vec3i> cells;
		AppendBox( cells, w, h, 3, -w / 2, 0, -1 );
		AddVoxels( cells, Material( b3_fractureGlass ) );
	}

	void OnStep() override
	{
		if ( m_stepCount == 30 )
		{
			FireBall( { 0.0f, 18.0f, 30.0f }, { 0.0f, 0.0f, -45.0f }, 3.0f, 0x9090A0, 700.0f );
		}
	}

	void ExtraHud() override
	{
		HudProfile();
		DrawTextLine( "glass wall knocked down - watch damage/split ms and the body count" );
	}
};

// Many resting buildings and nothing hitting them: the fracture step should cost next to nothing.
class BenchIdleCity : public VoxelSample
{
public:
	explicit BenchIdleCity( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -30.0f, 30.0f, 110.0f, { 0.0f, 8.0f, 0.0f } );
	}

	void BuildScene() override
	{
		int n = m_isDebug ? 3 : 6;
		static const b3FractureMaterialType mats[] = { b3_fractureConcrete, b3_fractureBrick, b3_fractureStone };
		for ( int i = 0; i < n; ++i )
		{
			for ( int k = 0; k < n; ++k )
			{
				std::vector<b3Vec3i> cells;
				int h = 10 + 4 * ( ( i * 7 + k * 3 ) % 4 );
				AppendBoxShell( cells, 8, h, 8, -n * 6 + i * 12, 0, -n * 6 + k * 12, 1 );
				for ( int y = 4; y < h; y += 4 )
					AppendBox( cells, 8, 1, 8, -n * 6 + i * 12, y, -n * 6 + k * 12 );
				AddVoxels( cells, Material( mats[( i + k ) % 3] ) );
			}
		}
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
			FireBall( { 0.0f, 10.0f, 80.0f }, { 0.0f, 0.0f, -70.0f }, 3.0f, 0x9090A0, 540.0f );
	}

	void ExtraHud() override
	{
		HudProfile();
		DrawTextLine( "resting city - fracture ms stays near zero until something hits    Space: fire" );
	}
};

// A stream of balls into a row of walls: a steady load on the impact pipeline.
class BenchBarrage : public VoxelSample
{
public:
	explicit BenchBarrage( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -28.0f, 18.0f, 90.0f, { 0.0f, 8.0f, 0.0f } );
	}

	void BuildScene() override
	{
		for ( int i = 0; i < 4; ++i )
		{
			std::vector<b3Vec3i> cells;
			AppendBox( cells, 40, 14, 2, -20, 0, -10 + 6 * i );
			AddVoxels( cells, Material( i % 2 ? b3_fractureBrick : b3_fractureConcrete ) );
		}
		m_shot = 0;
	}

	void OnStep() override
	{
		if ( m_stepCount > 20 && ( m_stepCount % m_period ) == 0 )
		{
			float x = -16.0f + 8.0f * ( m_shot % 5 );
			float y = 3.0f + 3.0f * ( ( m_shot / 5 ) % 3 );
			FireBall( { x, y, 40.0f }, { 0.0f, 0.0f, -60.0f }, 0.8f, 0xE0D060, 3900.0f );
			m_shot++;
		}
	}

	bool ExtraControls() override
	{
		ImGui::SliderInt( "Fire period (steps)", &m_period, 1, 30 );
		return false;
	}

	void ExtraHud() override
	{
		HudProfile();
		DrawTextLine( "shots fired: %d", m_shot );
	}

	int m_shot = 0;
	int m_period = 6;
};

class BenchDebrisStorm : public VoxelSample
{
public:
	explicit BenchDebrisStorm( SampleContext* context )
		: VoxelSample( context )
	{
		Boot();
	}

	void SetupCamera() override
	{
		m_camera->SetView( -18.0f, 16.0f, 80.0f, { 0.0f, 10.0f, 0.0f } );
	}

	void BuildScene() override
	{
		b3FractureTuning t = b3World_GetFractureTuning( m_worldId );
		t.debrisFraction = 1.0f; // every crushed voxel becomes rubble
		t.maxDebris = 1200;		 // ... but cap the live count
		t.strengthScale = 0.3f;
		b3World_SetFractureTuning( m_worldId, t );

		int w = m_isDebug ? 26 : 46;
		int h = m_isDebug ? 14 : 22;
		std::vector<b3Vec3i> cells;
		AppendBox( cells, w, h, 2, -w / 2, 0, -1 );
		AddVoxels( cells, Material( b3_fractureBrick ) );
	}

	void OnKey( int key ) override
	{
		if ( key == KEY_SPACE )
			FireBall( { 0.0f, 10.0f, 40.0f }, { 0.0f, 0.0f, -60.0f }, 3.5f, 0x9090A0, 280.0f );
	}

	void ExtraHud() override
	{
		b3FractureTuning t = b3World_GetFractureTuning( m_worldId );
		HudProfile();
		DrawTextLine( "Space: shatter it    Max debris = %d caps the live rubble", t.maxDebris );
	}
};

#define BENCH_SAMPLE( Class, name )                                                                                    \
	static Sample* Create##Class( SampleContext* context )                                                             \
	{                                                                                                                  \
		return new Class( context );                                                                                   \
	}                                                                                                                  \
	static int sample_##Class = RegisterSample( "Benchmark", name, Create##Class )

BENCH_SAMPLE( BenchVoxelWall, "Voxel Wall (Large)" );
BENCH_SAMPLE( BenchVoxelRain, "Voxel Rain" );
BENCH_SAMPLE( BenchCollapseStorm, "Collapse Storm" );
BENCH_SAMPLE( BenchIdleCity, "Idle City" );
BENCH_SAMPLE( BenchBarrage, "Barrage" );
BENCH_SAMPLE( BenchDebrisStorm, "Debris Storm" );
