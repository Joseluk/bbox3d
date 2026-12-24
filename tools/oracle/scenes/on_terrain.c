// Bodies on height fields and compounds: what Box3D itself looks at for them, and tiles side by side far from the origin.
#include "scenes.h"

#include "../stream.h"

#include "determinism.h"
#include "ghost_collisions.h"

#include <stdlib.h>

static WavePileData s_wavePile;

void CreateWavePile_( b3WorldId world, Random* r )
{
	(void)r;
	s_wavePile = CreateWavePile( world );
}

bool AfterWavePile( b3WorldId world )
{
	bool over = UpdateWavePile( world, &s_wavePile );
	// The number that Box3D's own test of determinism expects. It is only of what falls.
	if ( over && s_wavePile.hash != 0x3155DA54 )
	{
		Fail( "wave-pile ends with %08x, and Box3D says that it is 3155da54", s_wavePile.hash );
	}
	return over;
}

static GhostCollisionsData s_ghosts;

// Each of its grounds as height fields, with each of its bodies.
void CreateFieldGhosts( b3WorldId world, Random* r )
{
	(void)r;
	int which = SceneSeed() - 1;
	GhostSettings settings = GetDefaultGhostSettings();
	settings.heightField = true;
	settings.body = (GhostBody)( which % e_ghostBodyCount );
	settings.scene = (GhostScene)( which / e_ghostBodyCount % e_ghostSceneCount );
	settings.speculative = which % 7 != 0;
	settings.peelPreset = which % GHOST_PEEL_PRESET_COUNT;
	settings.yaw = 7.0f * (float)( which % 4 );
	if ( settings.scene == e_ghostBeams )
	{
		settings.speed = GHOST_BEAM_SPEED;
	}
	s_ghosts = CreateGhostCollisions( world, settings );
}

bool AfterFieldGhosts( b3WorldId world )
{
	GhostReport reports[8];
	UpdateGhostCollisions( world, &s_ghosts, reports, 8 );
	return false;
}

#define TILES 5
#define TILE_CELLS 12

// Height fields and compounds side by side, 1500 meters from the origin, and all kinds of shapes that roll over the seams. The fields have the same range of
// heights, so that they line up, and materials and holes.
void CreateTerrainTiles( b3WorldId world, Random* r )
{
	b3World_SetHitEventThreshold( world, 0.5f );
	b3Vec3 base = { 1500.0f, 0.0f, -1500.0f };
	float cell = 0.5f;
	float width = cell * TILE_CELLS;
	b3SurfaceMaterial materials[4];
	for ( int i = 0; i < 4; ++i )
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].friction = 0.25f * i;
		materials[i].restitution = i == 2 ? 0.5f : 0.0f;
		materials[i].userMaterialId = 20 + i;
	}
	materials[3].tangentVelocity = (b3Vec3){ 0.0f, 0.0f, 0.7f };
	b3BoxHull slab = b3MakeBoxHull( 0.5f * width, 0.5f, 0.5f * width );
	b3BoxHull step = b3MakeBoxHull( 0.2f * width, 0.2f, 0.1f * width );
	b3MeshData* wave = b3CreateWaveMesh( 6, 6, width / 12.0f, 0.2f, 0.4f, 0.3f );

	for ( int i = 0; i < TILES * TILES; ++i )
	{
		int column = i % TILES;
		int row = i / TILES;
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = b3Add( base, (b3Vec3){ width * (float)column, 0.0f, width * (float)row } );
		b3ShapeDef def = b3DefaultShapeDef();
		def.enableHitEvents = i % 3 == 0;
		if ( i % 2 == 0 )
		{
			float heights[( TILE_CELLS + 1 ) * ( TILE_CELLS + 1 )];
			uint8_t indices[TILE_CELLS * TILE_CELLS];
			for ( int k = 0; k < ( TILE_CELLS + 1 ) * ( TILE_CELLS + 1 ); ++k )
			{
				float x = (float)( column * TILE_CELLS + k % ( TILE_CELLS + 1 ) );
				float z = (float)( row * TILE_CELLS + k / ( TILE_CELLS + 1 ) );
				heights[k] = 0.3f * b3Sin( 0.4f * x ) * b3Cos( 0.3f * z );
			}
			for ( int k = 0; k < TILE_CELLS * TILE_CELLS; ++k )
			{
				indices[k] = RandomBelow( r, 24 ) == 0 ? B3_HEIGHT_FIELD_HOLE : (uint8_t)( ( k / 7 ) % 4 );
			}
			b3HeightFieldDef field = { 0 };
			field.heights = heights;
			field.materialIndices = indices;
			field.scale = (b3Vec3){ cell, 1.0f, cell };
			field.countX = TILE_CELLS + 1;
			field.countZ = TILE_CELLS + 1;
			field.globalMinimumHeight = -1.0f;
			field.globalMaximumHeight = 1.0f;
			b3BodyId body = b3CreateBody( world, &bodyDef );
			def.materials = materials;
			def.materialCount = 4;
			b3CreateHeightFieldShape( body, &def, b3CreateHeightField( &field ) );
			continue;
		}
		// The middle of a compound is the middle of its tile, and some are turned.
		bodyDef.position = b3Add( bodyDef.position, (b3Vec3){ 0.5f * width, 0.0f, 0.5f * width } );
		bodyDef.rotation = i % 4 == 1 ? b3Quat_identity : b3MakeQuatFromAxisAngle( b3Vec3_axisY, 0.5f * B3_PI );
		b3CompoundHullDef hulls[3] = {
			{ .hull = &slab.base, .transform = { { 0.0f, -0.6f, 0.0f }, b3Quat_identity }, .material = materials[1] },
			{ .hull = &step.base, .transform = { { 1.0f, 0.0f, -2.0f }, b3Quat_identity }, .material = materials[2] },
			{ .hull = &step.base, .transform = { { -1.0f, 0.1f, 2.0f }, b3MakeQuatFromAxisAngle( b3Vec3_axisX, 0.3f ) }, .material = materials[3] },
		};
		b3CompoundCapsuleDef capsules[2] = {
			{ .capsule = { { -2.0f, 0.0f, -2.0f }, { -2.0f, 0.0f, 1.0f }, 0.2f }, .material = materials[3] },
			{ .capsule = { { 2.0f, -0.1f, -1.0f }, { 1.0f, 0.3f, 1.0f }, 0.15f }, .material = materials[1] },
		};
		b3CompoundSphereDef spheres[2] = {
			{ .sphere = { { 2.2f, 0.0f, 2.2f }, 0.4f }, .material = materials[2] },
			{ .sphere = { { -2.2f, -0.2f, -2.4f }, 0.5f }, .material = materials[3] },
		};
		b3CompoundMeshDef mesh = { .meshData = wave, .transform = { { 0.0f, 0.15f, 0.0f }, b3Quat_identity }, .scale = { 1.0f, 1.0f, i % 4 == 1 ? 1.0f : -1.0f }, .materials = materials + 1, .materialCount = 1 };
		b3CompoundDef compound = { .capsules = capsules, .capsuleCount = 2, .hulls = hulls, .hullCount = 3, .meshes = &mesh, .meshCount = 1, .spheres = spheres, .sphereCount = 2 };
		b3BodyId body = b3CreateBody( world, &bodyDef );
		b3CreateBakedCompoundShape( body, &def, b3CreateCompound( &compound ) );
	}

	for ( int i = 0; i < 160; ++i )
	{
		b3BodyDef def = b3DefaultBodyDef();
		def.type = b3_dynamicBody;
		def.position = b3Add( base, (b3Vec3){ 2.0f + 2.0f * (float)( i % 13 ), 1.0f + 0.7f * (float)( i % 5 ), 2.0f + 2.0f * (float)( i / 13 ) } );
		def.rotation = RandomRotation( r );
		def.linearVelocity = RandomVec3In( r, -4.0f, 4.0f );
		def.angularVelocity = RandomVec3In( r, -3.0f, 3.0f );
		if ( i % 16 == 0 )
		{
			def.linearVelocity.y = -90.0f;
		}
		def.isBullet = i % 32 == 0;
		b3BodyId body = b3CreateBody( world, &def );
		b3ShapeDef shape = b3DefaultShapeDef();
		shape.baseMaterial.rollingResistance = RandomBelow( r, 3 ) == 0 ? 0.2f : 0.0f;
		shape.baseMaterial.restitution = RandomBelow( r, 6 ) == 0 ? 0.5f : 0.0f;
		shape.enableHitEvents = RandomBelow( r, 2 ) == 0;
		AddAnyShape( body, r, &shape, RandomRange( r, 0.1f, 1.0f ) );
	}
}
