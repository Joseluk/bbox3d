// Bodies on meshes: what Box3D itself looks at for them, and a mix.
#include "scenes.h"

#include "../stream.h"

#include "ghost_collisions.h"
#include "mesh_drop.h"

// `stability.h` has the same name for the size of another grid.
#undef MESH_DROP_GRID_COUNT
#include "stability.h"

static MeshDropData s_fall;

void CreateMeshFall( b3WorldId world, Random* r )
{
	(void)r;
	s_fall = CreateMeshDrop( world, b3Pos_zero );
}

bool AfterMeshFall( b3WorldId world )
{
	bool over = UpdateMeshDrop( world, &s_fall );
	// The number that Box3D's own test of determinism expects.
	if ( over && s_fall.hash != 0xD1421FCF )
	{
		Fail( "mesh-fall ends with %08x, and Box3D says that it is d1421fcf", s_fall.hash );
	}
	return over;
}

// Each of its shapes, on a smooth wave and on a rough one, where they collide with each other too.
void CreateMeshDrops( b3WorldId world, Random* r )
{
	MeshDropSettings settings = GetDefaultMeshDropSettings();
	(void)r;
	settings.shape = (MeshDropShape)( ( SceneSeed() - 1 ) % e_meshDropShapeCount );
	settings.rough = SceneSeed() > e_meshDropShapeCount;
	settings.amplitude = GetMeshDropDefaultAmplitude( settings.rough );
	settings.collide = settings.rough;
	b3MeshData* mesh = CreateMeshDropMesh( settings );
	b3HullData* cylinder = CreateMeshDropCylinder();
	static b3BodyId bodies[MESH_DROP_BODY_COUNT > 1024 ? MESH_DROP_BODY_COUNT : 1024];
	CreateMeshDropGround( world, mesh, settings );
	CreateMeshDropBodies( world, settings, GetMeshDropSeed( 1, SceneSeed() ), cylinder, bodies );
}

// Shapes from small to larger than many triangles, so that contacts have from one to the most manifolds, on a ground of many
// materials. Some roll, bounce and tell of hits.
void CreateMeshMix( b3WorldId world, Random* r )
{
	b3World_SetHitEventThreshold( world, 0.5f );
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Pos){ -10.0f, 0.0f, -10.0f };
	b3BodyId ground = b3CreateBody( world, &groundDef );
	b3SurfaceMaterial materials[4];
	for ( int i = 0; i < 4; ++i )
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].friction = 0.2f * i;
		materials[i].restitution = i == 2 ? 0.6f : 0.0f;
		materials[i].userMaterialId = 10 + i;
	}
	materials[3].tangentVelocity = (b3Vec3){ 0.5f, 0.0f, 0.0f };
	b3ShapeDef groundShape = b3DefaultShapeDef();
	groundShape.materials = materials;
	groundShape.materialCount = 4;
	b3CreateMeshShape( ground, &groundShape, b3CreateWaveMesh( 40, 40, 0.5f, 0.3f, 0.2f, 0.3f ), b3Vec3_one );
	groundDef.position = (b3Pos){ 20.0f, 0.0f, 0.0f };
	ground = b3CreateBody( world, &groundDef );
	b3CreateMeshShape( ground, &groundShape, b3CreateGridMesh( 40, 40, 0.5f, 4, true ), b3Vec3_one );

	for ( int i = 0; i < 128; ++i )
	{
		b3BodyDef def = b3DefaultBodyDef();
		def.type = b3_dynamicBody;
		def.position = (b3Pos){ 2.2f * (float)( i % 8 ) - 7.7f + ( i < 64 ? 0.0f : 20.0f ), 1.2f, 2.2f * (float)( i / 8 % 8 ) - 7.7f };
		def.linearVelocity = (b3Vec3){ RandomRange( r, -1.0f, 1.0f ), -0.5f, -0.0f };
		def.angularVelocity = (b3Vec3){ -0.0f, RandomRange( r, -1.0f, 1.0f ), -0.0f };
		b3BodyId body = b3CreateBody( world, &def );
		b3ShapeDef shape = b3DefaultShapeDef();
		shape.baseMaterial.rollingResistance = RandomBelow( r, 3 ) == 0 ? 0.2f : 0.0f;
		shape.baseMaterial.restitution = RandomBelow( r, 6 ) == 0 ? 0.5f : 0.0f;
		shape.enableHitEvents = RandomBelow( r, 2 ) == 0;
		AddAnyShape( body, r, &shape, RandomRange( r, 0.15f, 1.2f ) );
	}
}

static GhostCollisionsData s_ghosts;

// Each of its grounds, with each of its bodies, and then mirrored.
void CreateGhosts( b3WorldId world, Random* r )
{
	(void)r;
	int which = SceneSeed() - 1;
	GhostSettings settings = GetDefaultGhostSettings();
	settings.body = (GhostBody)( which % e_ghostBodyCount );
	settings.scene = (GhostScene)( which / e_ghostBodyCount % e_ghostSceneCount );
	settings.mirror = which >= e_ghostBodyCount * e_ghostSceneCount;
	settings.speculative = which % 7 != 0;
	settings.peelPreset = which % GHOST_PEEL_PRESET_COUNT;
	settings.yaw = 7.0f * (float)( which % 4 );
	if ( settings.scene == e_ghostBeams )
	{
		settings.speed = GHOST_BEAM_SPEED;
	}
	s_ghosts = CreateGhostCollisions( world, settings );
}

bool AfterGhosts( b3WorldId world )
{
	GhostReport reports[8];
	UpdateGhostCollisions( world, &s_ghosts, reports, 8 );
	return false;
}
