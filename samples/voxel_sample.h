#pragma once

#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "imgui.h"
#include "sample.h"

#include "box3d/box3d.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

static inline void AppendBox( std::vector<b3Vec3i>& cells, int nx, int ny, int nz, int ox, int oy, int oz )
{
	for ( int x = 0; x < nx; ++x )
		for ( int y = 0; y < ny; ++y )
			for ( int z = 0; z < nz; ++z )
				cells.push_back( b3Vec3i{ ox + x, oy + y, oz + z } );
}

static inline void AppendBoxShell( std::vector<b3Vec3i>& cells, int nx, int ny, int nz, int ox, int oy, int oz,
								   int thickness )
{
	for ( int x = 0; x < nx; ++x )
		for ( int y = 0; y < ny; ++y )
			for ( int z = 0; z < nz; ++z )
			{
				bool shell = x < thickness || x >= nx - thickness || y < thickness || y >= ny - thickness ||
							 z < thickness || z >= nz - thickness;
				if ( shell )
					cells.push_back( b3Vec3i{ ox + x, oy + y, oz + z } );
			}
}

static inline void AppendVoxelSphere( std::vector<b3Vec3i>& cells, int cx, int cy, int cz, int r )
{
	float rr = ( r + 0.25f ) * ( r + 0.25f );
	for ( int dx = -r; dx <= r; ++dx )
		for ( int dy = -r; dy <= r; ++dy )
			for ( int dz = -r; dz <= r; ++dz )
				if ( (float)( dx * dx + dy * dy + dz * dz ) <= rr )
					cells.push_back( b3Vec3i{ cx + dx, cy + dy, cz + dz } );
}

static inline void AppendVoxelCylinderY( std::vector<b3Vec3i>& cells, int cx, int oy, int cz, int r, int h )
{
	float rr = ( r + 0.25f ) * ( r + 0.25f );
	for ( int dx = -r; dx <= r; ++dx )
		for ( int dz = -r; dz <= r; ++dz )
			if ( (float)( dx * dx + dz * dz ) <= rr )
				for ( int y = 0; y < h; ++y )
					cells.push_back( b3Vec3i{ cx + dx, oy + y, cz + dz } );
}

static inline void AppendVoxelPipe( std::vector<b3Vec3i>& cells, int cx, int oy, int cz, int r, int t, int h )
{
	float ro2 = ( r + 0.25f ) * ( r + 0.25f );
	float ri = (float)( r - t );
	float ri2 = ( ri + 0.25f ) * ( ri + 0.25f );
	for ( int dx = -r; dx <= r; ++dx )
		for ( int dz = -r; dz <= r; ++dz )
		{
			float d2 = (float)( dx * dx + dz * dz );
			if ( d2 <= ro2 && d2 > ri2 )
				for ( int y = 0; y < h; ++y )
					cells.push_back( b3Vec3i{ cx + dx, oy + y, cz + dz } );
		}
}

static inline void AppendVoxelTorus( std::vector<b3Vec3i>& cells, int cx, int cy, int cz, int R, int r )
{
	int ext = R + r;
	for ( int dx = -ext; dx <= ext; ++dx )
		for ( int dz = -ext; dz <= ext; ++dz )
		{
			float q = sqrtf( (float)( dx * dx + dz * dz ) ) - (float)R;
			for ( int dy = -r; dy <= r; ++dy )
				if ( q * q + (float)( dy * dy ) <= ( r + 0.25f ) * ( r + 0.25f ) )
					cells.push_back( b3Vec3i{ cx + dx, cy + dy, cz + dz } );
		}
}

static inline void AppendVoxelPyramid( std::vector<b3Vec3i>& cells, int base, int ox, int oy, int oz )
{
	int y = 0;
	for ( int size = base; size >= 1; size -= 2, ++y )
	{
		int off = ( base - size ) / 2;
		for ( int x = 0; x < size; ++x )
			for ( int z = 0; z < size; ++z )
				cells.push_back( b3Vec3i{ ox + off + x, oy + y, oz + off + z } );
	}
}

static inline void AppendVoxelArch( std::vector<b3Vec3i>& cells, int ox, int oy, int oz, int span, int rise, int thick,
								   int depth )
{
	float cxf = ox + 0.5f * ( span - 1 );
	float a = 0.5f * ( span - 1 ); // horizontal semi-axis
	float b = (float)rise;		   // vertical semi-axis
	for ( int x = 0; x < span; ++x )
		for ( int y = 0; y <= rise; ++y )
		{
			float nx = ( ( ox + x ) - cxf ) / a;
			float ny = (float)y / b;
			float rad = sqrtf( nx * nx + ny * ny );
			float inner = 1.0f - (float)thick / b;
			if ( rad <= 1.0f && rad >= inner )
				for ( int d = 0; d < depth; ++d )
					cells.push_back( b3Vec3i{ ox + x, oy + y, oz + d } );
		}
}

static inline const char* const* VoxGlyph( char c )
{
	static const char* V[7] = { "#...#", "#...#", "#...#", "#...#", ".#.#.", ".#.#.", "..#.." };
	static const char* O[7] = { ".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###." };
	static const char* X[7] = { "#...#", "#...#", ".#.#.", "..#..", ".#.#.", "#...#", "#...#" };
	static const char* T3[7] = { "####.", "....#", "....#", ".###.", "....#", "....#", "####." };
	static const char* D[7] = { "###..", "#..#.", "#...#", "#...#", "#...#", "#..#.", "###.." };
	static const char* SP[7] = { ".....", ".....", ".....", ".....", ".....", ".....", "....." };
	switch ( c )
	{
		case 'V':
			return V;
		case 'O':
			return O;
		case 'X':
			return X;
		case '3':
			return T3;
		case 'D':
			return D;
		default:
			return SP;
	}
}

static inline void AppendText( std::vector<b3Vec3i>& cells, const char* text, int ox, int oy, int oz, int depth )
{
	int penX = ox;
	for ( const char* p = text; *p; ++p )
	{
		const char* const* g = VoxGlyph( *p );
		for ( int row = 0; row < 7; ++row )
			for ( int col = 0; col < 5; ++col )
				if ( g[row][col] == '#' )
					for ( int d = 0; d < depth; ++d )
						cells.push_back( b3Vec3i{ penX + col, oy + ( 6 - row ), oz + d } );
		penX += 6; // 5 wide + 1 space
	}
}

static inline bool VoxAnchorLowX( b3Vec3i cell, void* context )
{
	return cell.x < *(int*)context;
}

static inline void AppendCrenellatedWall( std::vector<b3Vec3i>& cells, int len, int height, int thick, int ox, int oy,
										  int oz, int merlonW, int gapW, int merlonH, int slitEvery, int slitW, int slitH,
										  int sill )
{
	int period = merlonW + gapW;
	for ( int x = 0; x < len; ++x )
		for ( int y = 0; y < height; ++y )
		{
			if ( y >= height - merlonH && period > 0 && ( x % period ) >= merlonW )
				continue; // crenel gap between merlon teeth
			if ( slitEvery > 0 && slitW > 0 && ( x % slitEvery ) < slitW && y >= sill && y < sill + slitH )
				continue; // arrow-slit slot, carved through the full depth
			for ( int z = 0; z < thick; ++z )
				cells.push_back( b3Vec3i{ ox + x, oy + y, oz + z } );
		}
}

template <typename HeightFn>
static inline void AppendHeightfieldSkin( std::vector<b3Vec3i>& cells, int nx, int nz, int ox, int oz, int skin,
										  HeightFn heightAt )
{
	for ( int x = 0; x < nx; ++x )
		for ( int z = 0; z < nz; ++z )
		{
			int h = heightAt( x, z );
			for ( int y = h - skin + 1; y <= h; ++y )
				cells.push_back( b3Vec3i{ ox + x, y, oz + z } );
		}
}

static inline void AppendCone( std::vector<b3Vec3i>& cells, int cx, int oy, int cz, int r0, int h, bool taperDown )
{
	for ( int i = 0; i < h; ++i )
	{
		float wide = taperDown ? (float)( i + 1 ) / (float)h : 1.0f - (float)i / (float)h;
		int r = (int)( r0 * wide + 0.5f );
		if ( r < 1 )
			r = 1;
		float rr = ( r + 0.25f ) * ( r + 0.25f );
		for ( int dx = -r; dx <= r; ++dx )
			for ( int dz = -r; dz <= r; ++dz )
				if ( (float)( dx * dx + dz * dz ) <= rr )
					cells.push_back( b3Vec3i{ cx + dx, oy + i, cz + dz } );
	}
}

static inline void AppendHelicalChute( std::vector<b3Vec3i>& cells, int cx, int cz, int R, float turns, int topY,
									   int dropTotal, int halfWidth, int wallH, int floorThick )
{
	const float twoPi = 6.28318530718f;
	int steps = (int)( turns * twoPi * ( R + halfWidth ) ); // ~1 step per unit of outer arc => cells overlap, no seams
	if ( steps < 1 )
		steps = 1;
	for ( int s = 0; s <= steps; ++s )
	{
		float t = (float)s / (float)steps;
		float theta = t * turns * twoPi;
		int yi = (int)( topY - t * (float)dropTotal + 0.5f );
		float c = cosf( theta ), sn = sinf( theta );
		for ( int u = -halfWidth; u <= halfWidth; ++u )
		{
			float rad = (float)( R + u );
			int gx = (int)( cx + rad * c + 0.5f );
			int gz = (int)( cz + rad * sn + 0.5f );
			for ( int f = 0; f < floorThick; ++f )
				cells.push_back( b3Vec3i{ gx, yi - f, gz } );
			if ( u == -halfWidth || u == halfWidth )
				for ( int w = 1; w <= wallH; ++w )
					cells.push_back( b3Vec3i{ gx, yi + w, gz } );
		}
	}
}

static inline void AppendVoxelMoai( std::vector<b3Vec3i>& cells, int ox, int oy, int oz )
{
	auto inBox = []( int x, int y, int z, int x0, int x1, int y0, int y1, int z0, int z1 ) {
		return x >= x0 && x <= x1 && y >= y0 && y <= y1 && z >= z0 && z <= z1;
	};
	for ( int x = 0; x <= 19; ++x )
		for ( int y = 0; y <= 39; ++y )
			for ( int z = 0; z <= 17; ++z )
			{
				int inset = ( y > 30 ) ? ( y - 30 ) / 4 : 0;
				bool solid = inBox( x, y, z, 2 + inset, 17 - inset, 0, 39, 3, 15 );
				if ( inBox( x, y, z, 3, 16, 0, 9, 0, 3 ) )
					solid = true;
				if ( inBox( x, y, z, 2, 17, 22, 26, 1, 3 ) )
					solid = true;
				if ( inBox( x, y, z, 8, 11, 12, 25, 0, 3 ) )
					solid = true;
				if ( !solid )
					continue;
				bool carve = inBox( x, y, z, 4, 8, 17, 21, 3, 6 ) ||	  // left eye
							 inBox( x, y, z, 11, 15, 17, 21, 3, 6 ) || // right eye
							 inBox( x, y, z, 7, 12, 8, 10, 3, 5 );	   // mouth
				if ( carve )
					continue;
				cells.push_back( b3Vec3i{ ox + x, oy + y, oz + z } );
			}
}


// blue (light damage) -> yellow -> red (about to break)
static inline Vec4 VoxDamageColor( float damage )
{
	float t = damage < 0.0f ? 0.0f : ( damage > 1.0f ? 1.0f : damage );
	float r, g, b;
	if ( t < 0.5f )
	{
		float u = t / 0.5f;
		r = 0.15f + 0.85f * u;
		g = 0.35f + 0.6f * u;
		b = 0.9f - 0.8f * u;
	}
	else
	{
		float u = ( t - 0.5f ) / 0.5f;
		r = 1.0f;
		g = 0.95f - 0.85f * u;
		b = 0.1f;
	}
	return MakeVec4( r, g, b, 1.0f );
}

class VoxelSample : public Sample
{
public:
	explicit VoxelSample( SampleContext* context )
		: Sample( context )
	{
	}

	void Boot()
	{
		if ( m_context->restart == false )
		{
			SetupCamera();
		}

		b3World_SetGravity( m_worldId, { 0.0f, -9.81f, 0.0f } );
		AddGroundBox( m_groundExtent );
		b3World_EnableFracture( m_worldId, m_voxel );
		b3World_ApplyFractureColors( m_worldId, m_colorMode );
		BuildScene();
	}

	virtual void SetupCamera()
	{
		m_camera->SetView( -35.0f, 18.0f, 52.0f, { 0.0f, 6.0f, 0.0f } );
	}

	virtual void BuildScene() = 0;

	virtual void OnStep()
	{
	}
	virtual void ExtraHud()
	{
	}
	virtual bool ExtraControls()
	{
		return false;
	}
	virtual void OnKey( int /*key*/ )
	{
	}

	void Step() override
	{
		Sample::Step();
		OnStep();

		b3FractureStats stats = b3World_GetFractureStats( m_worldId );
		m_impactsShown = stats.impactCount > 0 ? stats.impactCount : m_impactsShown;
		m_crushedTotal += stats.crushedCount;
		m_splitTotal += stats.splitCount;

		if ( m_showDamage )
		{
			DrawDamage();
		}

		b3FractureTuning t = b3World_GetFractureTuning( m_worldId );
		ResetText();
		DrawTextLine( "bodies %d   voxels %d   debris %d   crushed %d   splits %d", stats.bodyCount, stats.voxelCount,
					  stats.debrisCount, m_crushedTotal, m_splitTotal );
		ExtraHud();
		DrawTextLine( "V: colour (%s)    N: damage overlay (%s)    B: fracture (%s)    Shift+Left: shoot",
					  m_colorMode == b3_fractureColorMaterial ? "material" : "fragment", m_showDamage ? "on" : "off",
					  t.fractureEnabled ? "on" : "off" );
	}

	// Paint damaged voxels with a heat colour, slightly oversized so they cover the voxel itself. Only damage
	// worth seeing (a tenth of the way to crushing) is drawn; the newest comes first, so fresh craters always show.
	void DrawDamage()
	{
		if ( m_damage.size() < 4096 )
		{
			m_damage.resize( 4096 );
		}
		int n = b3World_GetFractureDamage( m_worldId, 0.1f, m_damage.data(), (int)m_damage.size() );
		while ( n == (int)m_damage.size() && m_damage.size() < 32768 )
		{
			// full: there may be more, so grow and ask again
			m_damage.resize( 2 * m_damage.size() );
			n = b3World_GetFractureDamage( m_worldId, 0.1f, m_damage.data(), (int)m_damage.size() );
		}
		float s = 1.04f * m_voxel;
		for ( int i = 0; i < n; ++i )
		{
			b3WorldTransform xf = { m_damage[i].center, m_damage[i].rotation };
			DrawCube( xf, { s, s, s }, VoxDamageColor( m_damage[i].damage ) );
		}
	}

	void Keyboard( int key, int action, int ) override
	{
		if ( action != ACTION_PRESS )
		{
			return;
		}
		if ( key == KEY_V )
		{
			m_colorMode = m_colorMode == b3_fractureColorMaterial ? b3_fractureColorFragment : b3_fractureColorMaterial;
			b3World_ApplyFractureColors( m_worldId, m_colorMode );
		}
		else if ( key == KEY_N )
		{
			m_showDamage = !m_showDamage;
		}
		else if ( key == KEY_B )
		{
			b3FractureTuning t = b3World_GetFractureTuning( m_worldId );
			t.fractureEnabled = !t.fractureEnabled;
			b3World_SetFractureTuning( m_worldId, t );
		}
		else
		{
			OnKey( key );
		}
	}

	bool DrawControls() override
	{
		b3FractureTuning t = b3World_GetFractureTuning( m_worldId );
		bool changed = false;

		if ( ImGui::CollapsingHeader( "Fracture", ImGuiTreeNodeFlags_DefaultOpen ) )
		{
			changed |= ImGui::Checkbox( "Fracture enabled", &t.fractureEnabled );
			changed |= ImGui::SliderFloat( "Strength scale", &t.strengthScale, 0.05f, 5.0f, "%.2f",
										   ImGuiSliderFlags_Logarithmic );
			changed |= ImGui::SliderFloat( "Impact speed (m/s)", &t.impactSpeed, 1.0f, 20.0f, "%.1f" );
			changed |= ImGui::SliderFloat( "Max damage radius", &t.maxDamageRadius, 1.0f, 24.0f, "%.0f" );
			changed |= ImGui::SliderFloat( "Penetration", &t.penetration, 0.0f, 1.0f, "%.2f" );
			if ( ImGui::IsItemHovered() )
			{
				ImGui::SetTooltip( "Share of its leftover energy a projectile keeps after crushing voxels (1 = exact)" );
			}
		}

		if ( ImGui::CollapsingHeader( "Fragments" ) )
		{
			changed |= ImGui::SliderInt( "Min fragment (voxels)", &t.minFragment, 1, 64 );
			changed |= ImGui::SliderFloat( "Max crush per hit (fraction of body)", &t.maxCrushFraction, 0.0f, 1.0f,
										   "%.2f" );
			changed |= ImGui::SliderFloat( "Rubble fraction (0 = crushed voxels vanish)", &t.debrisFraction, 0.0f,
										   1.0f, "%.2f" );
			changed |= ImGui::SliderInt( "Max chips per impact", &t.maxChipsPerImpact, 0, 32 );
			changed |= ImGui::SliderFloat( "Rubble eject scale", &t.ejectScale, 0.0f, 0.5f, "%.2f" );
			changed |= ImGui::SliderFloat( "Rubble max eject speed", &t.maxEjectSpeed, 0.0f, 20.0f, "%.1f" );
			changed |= ImGui::SliderInt( "Split grace (steps)", &t.graceSteps, 0, 60 );
			changed |= ImGui::SliderInt( "Max debris (0=unlimited)", &t.maxDebris, 0, 5000 );
			changed |= ImGui::SliderInt( "Debris size (voxels)", &t.debrisVoxels, 1, 64 );
		}

		if ( changed )
		{
			b3World_SetFractureTuning( m_worldId, t );
		}

		int mode = (int)m_colorMode;
		const char* modes[] = { "Material", "Fragment" };
		if ( ImGui::Combo( "Colour", &mode, modes, 2 ) )
		{
			m_colorMode = (b3FractureColorMode)mode;
			b3World_ApplyFractureColors( m_worldId, m_colorMode );
		}
		ImGui::Checkbox( "Damage overlay", &m_showDamage );

		ExtraControls();
		ImGui::TextDisabled( "Shift+Left click to shoot" );
		return true;
	}

	int AddVoxels( const std::vector<b3Vec3i>& cells, b3FractureMaterial material, const b3FractureDef* def = nullptr )
	{
		if ( cells.empty() )
			return 0;
		return b3World_CreateFractureVoxels( m_worldId, cells.data(), (int)cells.size(), material, def );
	}

	b3BodyId FireBall( b3Vec3 center, b3Vec3 velocity, float radius, uint32_t color, float density = 2000.0f )
	{
		b3BodyDef bd = b3DefaultBodyDef();
		bd.type = b3_dynamicBody;
		bd.position = b3ToPos( center );
		bd.linearVelocity = velocity;
		bd.isBullet = true;
		b3BodyId body = b3CreateBody( m_worldId, &bd );

		b3ShapeDef sd = b3DefaultShapeDef();
		sd.density = density;
		sd.baseMaterial.friction = 0.5f;
		sd.baseMaterial.customColor = color;
		b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, radius };
		b3CreateSphereShape( body, &sd, &sphere );
		return body;
	}

	b3FractureMaterial Material( b3FractureMaterialType type ) const
	{
		return b3GetFractureMaterial( type );
	}

	void HudProfile()
	{
		b3Profile p = b3World_GetProfile( m_worldId );
		b3Counters c = b3World_GetCounters( m_worldId );
		DrawTextLine( "step %.2f ms | fracture %.3f (gather %.3f  damage %.3f  split %.3f  debris %.3f) ms", p.step,
					  p.fracture, p.fractureGather, p.fractureDamage, p.fractureSplit, p.fractureDebris );
		DrawTextLine( "bodies %d  shapes %d  contacts %d | workers %d", c.bodyCount, c.shapeCount, c.contactCount,
					  m_context->workerCount );
	}

	void Rebuild()
	{
		b3FractureTuning t = b3World_GetFractureTuning( m_worldId );

		b3Capacity capacity = {};
		CreateWorld( &capacity );
		ResetProfile();

		b3World_SetGravity( m_worldId, { 0.0f, -9.81f, 0.0f } );
		AddGroundBox( m_groundExtent );
		b3World_EnableFracture( m_worldId, m_voxel );
		b3World_SetFractureTuning( m_worldId, t );
		b3World_ApplyFractureColors( m_worldId, m_colorMode );
		m_crushedTotal = 0;
		m_splitTotal = 0;

		BuildScene();
	}

protected:
	float m_voxel = 1.0f;
	float m_groundExtent = 60.0f;
	bool m_showDamage = false;

	b3FractureColorMode m_colorMode = b3_fractureColorMaterial;
	std::vector<b3FractureVoxelDamage> m_damage;
	int m_impactsShown = 0;
	int m_crushedTotal = 0;
	int m_splitTotal = 0;
};
