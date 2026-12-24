// Anything that can be done to a world, in any order: bodies are made, pushed, turned off, changed and destroyed between steps.
#include "scenes.h"

#include "../meshes.h"
#include "../terrain.h"

#include "box3d/collision.h"

#define MOST 120

typedef struct Live
{
	b3BodyId id;
	b3BodyType type;
	bool enabled;
} Live;

static Live s_live[MOST];
static int s_count;
static bool s_sensors;
static bool s_meshes;
static bool s_terrain;

#define MOST_JOINTS 200

// Some may have gone with a body.
static b3JointId s_joints[MOST_JOINTS];
static int s_jointCount;

static bool Chance( Random* r, uint32_t one, uint32_t of )
{
	return RandomBelow( r, of ) < one;
}

// A mesh at random, with as many materials as the shape has.
static void AddMesh( b3BodyId body, Random* r, const b3ShapeDef* def )
{
	b3MeshData* mesh = RandomMesh( r );
	b3Vec3 scale = RandomScale( r );
	if ( mesh == NULL )
	{
		return;
	}
	// The mesh has to stay as long as the shape.
	b3CreateMeshShape( body, def, mesh, scale );
}

static void SetMaterials( Random* r, b3ShapeDef* def );

// Slopes and steps with a height field over them or not, all in one compound, or a height field alone, and something in the air of each kind.
static void AddTerrain( b3WorldId world, Random* r )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3ShapeDef def = b3DefaultShapeDef();
	def.enableHitEvents = Chance( r, 1, 2 );
	def.enableContactEvents = Chance( r, 1, 2 );
	bool field = Chance( r, 1, 2 );
	if ( field )
	{
		int cells = 8 + (int)RandomBelow( r, 24 );
		float size = 10.0f / (float)cells;
		float rows = RandomRange( r, 0.01f, 0.15f );
		float columns = RandomRange( r, 0.01f, 0.15f );
		b3Vec3 scale = { size, RandomRange( r, 0.05f, 0.6f ), size };
		bodyDef.position = (b3Vec3){ -5.0f, 0.0f, -5.0f };
		SetMaterials( r, &def );
		b3HeightFieldData* data = b3CreateWave( cells + 1, cells + 1, scale, rows, columns, Chance( r, 1, 4 ) );
		b3CreateHeightFieldShape( b3CreateBody( world, &bodyDef ), &def, data );
	}
	if ( field == false || Chance( r, 1, 4 ) )
	{
		b3CompoundHullDef hulls[12];
		b3SurfaceMaterial materials[4];
		for ( int i = 0; i < 4; ++i )
		{
			materials[i] = b3DefaultSurfaceMaterial();
			materials[i].friction = 0.3f * (float)i;
			materials[i].restitution = i == 1 ? 0.4f : 0.0f;
			materials[i].userMaterialId = 50 + i;
		}
		b3BoxHull boxes[12];
		boxes[0] = b3MakeBoxHull( 5.0f, 0.5f, 5.0f );
		hulls[0] = (b3CompoundHullDef){ &boxes[0].base, { { 0.0f, field ? -0.9f : -0.5f, 0.0f }, b3Quat_identity }, materials[2] };
		int count = 1 + (int)RandomBelow( r, 11 );
		for ( int i = 1; i < count; ++i )
		{
			float hx = RandomRange( r, 0.1f, 1.2f );
			float hy = RandomRange( r, 0.05f, 0.5f );
			boxes[i] = b3MakeBoxHull( hx, hy, RandomRange( r, 0.1f, 1.2f ) );
			b3Vec3 p = RandomVec3In( r, -3.0f, 3.0f );
			p.y *= 0.1f;
			b3Quat q = RandomRotation( r );
			hulls[i] = (b3CompoundHullDef){ &boxes[i].base, { p, Chance( r, 1, 2 ) ? b3Quat_identity : q }, materials[RandomBelow( r, 4 )] };
		}
		b3CompoundSphereDef spheres[4];
		int sphereCount = (int)RandomBelow( r, 5 );
		for ( int i = 0; i < sphereCount; ++i )
		{
			b3Vec3 p = RandomVec3In( r, -3.0f, 3.0f );
			p.y *= 0.1f;
			spheres[i] = (b3CompoundSphereDef){ { p, RandomRange( r, 0.1f, 0.6f ) }, materials[RandomBelow( r, 4 )] };
		}
		b3CompoundCapsuleDef capsules[4];
		int capsuleCount = (int)RandomBelow( r, 5 );
		for ( int i = 0; i < capsuleCount; ++i )
		{
			b3Vec3 p = RandomVec3In( r, -3.0f, 3.0f );
			b3Vec3 q = RandomVec3In( r, -3.0f, 3.0f );
			p.y *= 0.1f;
			q.y *= 0.2f;
			capsules[i] = (b3CompoundCapsuleDef){ { p, q, RandomRange( r, 0.05f, 0.4f ) }, materials[RandomBelow( r, 4 )] };
		}
		b3CompoundMeshDef mesh;
		int meshCount = (int)RandomBelow( r, 2 );
		if ( meshCount > 0 )
		{
			b3Vec3 p = RandomVec3In( r, -1.0f, 1.0f );
			p.y = 0.1f;
			mesh = (b3CompoundMeshDef){ b3CreateWaveMesh( 8, 8, 0.4f, 0.2f, 0.3f, 0.3f ), { p, b3Quat_identity }, b3Vec3_one, materials, 1 };
		}
		b3CompoundDef compound = { capsules, capsuleCount, hulls, count, &mesh, meshCount, spheres, sphereCount };
		bodyDef = b3DefaultBodyDef();
		b3CreateBakedCompoundShape( b3CreateBody( world, &bodyDef ), &def, b3CreateCompound( &compound ) );
	}
	for ( int i = 0; i < 2; ++i )
	{
		bodyDef.position = RandomVec3In( r, -2.0f, 2.0f );
		bodyDef.position.y += 2.0f;
		bodyDef.rotation = RandomRotation( r );
		b3BodyId body = b3CreateBody( world, &bodyDef );
		SetMaterials( r, &def );
		if ( i == 0 )
		{
			b3CreateHeightFieldShape( body, &def, RandomField( r ) );
		}
		else
		{
			b3CreateBakedCompoundShape( body, &def, RandomCompound( r ) );
		}
	}
}

static void SetMaterials( Random* r, b3ShapeDef* def )
{
	static b3SurfaceMaterial materials[4];
	def->materials = materials;
	def->materialCount = (int)RandomBelow( r, 5 );
	for ( int i = 0; i < def->materialCount; ++i )
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].friction = RandomRange( r, 0.0f, 1.0f );
		materials[i].restitution = Chance( r, 1, 4 ) ? RandomRange( r, 0.0f, 1.0f ) : 0.0f;
		materials[i].rollingResistance = Chance( r, 1, 4 ) ? RandomRange( r, 0.0f, 0.5f ) : 0.0f;
		materials[i].userMaterialId = RandomBelow( r, 100 );
		if ( Chance( r, 1, 4 ) )
		{
			materials[i].tangentVelocity = RandomVec3In( r, -1.0f, 1.0f );
		}
	}
}

static void AddBody( b3WorldId world, Random* r )
{
	b3BodyDef def = b3DefaultBodyDef();
	uint32_t kind = RandomBelow( r, 20 );
	def.type = kind == 0 ? b3_staticBody : kind < 3 ? b3_kinematicBody : b3_dynamicBody;
	def.position = RandomVec3In( r, -2.5f, 2.5f );
	def.position.y = RandomRange( r, 0.5f, 8.0f );
	def.rotation = Chance( r, 1, 3 ) ? b3Quat_identity : RandomRotation( r );
	if ( def.type != b3_staticBody )
	{
		def.linearVelocity = RandomVec3In( r, -3.0f, 3.0f );
		def.angularVelocity = RandomVec3In( r, -3.0f, 3.0f );
	}
	def.linearDamping = Chance( r, 1, 4 ) ? RandomRange( r, 0.0f, 2.0f ) : 0.0f;
	def.angularDamping = Chance( r, 1, 4 ) ? RandomRange( r, 0.0f, 2.0f ) : 0.0f;
	def.gravityScale = Chance( r, 1, 8 ) ? RandomRange( r, -0.5f, 2.0f ) : 1.0f;
	def.sleepThreshold = Chance( r, 1, 2 ) ? 0.5f : def.sleepThreshold;
	def.enableSleep = Chance( r, 19, 20 );
	def.isAwake = Chance( r, 9, 10 );
	def.isBullet = Chance( r, 1, 10 );
	def.isEnabled = Chance( r, 19, 20 );
	def.fixedRotation = Chance( r, 1, 20 );
	def.enableContactRecycling = Chance( r, 9, 10 );
	b3BodyId id = b3CreateBody( world, &def );

	int shapes = Chance( r, 1, 4 ) ? 1 + (int)RandomBelow( r, 3 ) : 1;
	for ( int i = 0; i < shapes; ++i )
	{
		b3ShapeDef shape = b3DefaultShapeDef();
		shape.density = RandomRange( r, 100.0f, 3000.0f );
		shape.baseMaterial.friction = RandomRange( r, 0.0f, 1.0f );
		shape.baseMaterial.restitution = Chance( r, 1, 4 ) ? RandomRange( r, 0.0f, 1.0f ) : 0.0f;
		shape.baseMaterial.rollingResistance = Chance( r, 1, 2 ) ? RandomRange( r, 0.0f, 0.5f ) : 0.0f;
		shape.enableContactEvents = Chance( r, 1, 2 );
		shape.enableHitEvents = Chance( r, 1, 2 );
		if ( Chance( r, 1, 8 ) )
		{
			shape.filter.categoryBits = 2;
			shape.filter.maskBits = ~2ull;
		}
		else if ( Chance( r, 1, 8 ) )
		{
			shape.filter.groupIndex = (int)RandomBelow( r, 5 ) - 2;
		}
		if ( s_sensors )
		{
			shape.isSensor = Chance( r, 1, 4 );
			shape.enableSensorEvents = Chance( r, 7, 8 );
		}
		if ( s_meshes && Chance( r, 1, 10 ) )
		{
			SetMaterials( r, &shape );
			AddMesh( id, r, &shape );
			continue;
		}
		AddAnyShape( id, r, &shape, RandomRange( r, 0.15f, 0.7f ) );
	}
	s_live[s_count++] = (Live){ id, def.type, def.isEnabled };
}

static void AddJoint( b3WorldId world, Random* r )
{
	if ( s_count < 2 || s_jointCount == MOST_JOINTS )
	{
		return;
	}
	uint32_t a = RandomBelow( r, (uint32_t)s_count );
	uint32_t b = ( a + 1 + RandomBelow( r, (uint32_t)s_count - 1 ) ) % (uint32_t)s_count;
	s_joints[s_jointCount++] = AddAnyJoint( world, r, s_live[a].id, s_live[b].id );
}

static void ActOnJoint( b3WorldId world, Random* r )
{
	uint32_t what = RandomBelow( r, 5 );
	if ( what < 2 || s_jointCount == 0 )
	{
		AddJoint( world, r );
		return;
	}
	uint32_t i = RandomBelow( r, (uint32_t)s_jointCount );
	bool wake = Chance( r, 1, 2 );
	if ( b3Joint_IsValid( s_joints[i] ) && what > 2 )
	{
		ChangeAnyJoint( s_joints[i], r );
		return;
	}
	if ( b3Joint_IsValid( s_joints[i] ) )
	{
		b3DestroyJoint( s_joints[i], wake );
	}
	s_joints[i] = s_joints[--s_jointCount];
}

static void CreateWorld( b3WorldId world, Random* r )
{
	s_count = 0;
	s_jointCount = 0;
	b3BodyId ground;
	if ( s_meshes )
	{
		// Higher than the ground of the others in places, and with nothing under it.
		b3BodyDef groundDef = b3DefaultBodyDef();
		ground = b3CreateBody( world, &groundDef );
		b3ShapeDef groundShape = b3DefaultShapeDef();
		groundShape.enableHitEvents = Chance( r, 1, 2 );
		SetMaterials( r, &groundShape );
		int cells = 8 + (int)RandomBelow( r, 32 );
		b3MeshData* mesh;
		if ( Chance( r, 1, 3 ) )
		{
			mesh = b3CreateGridMesh( cells, cells, 10.0f / cells, 4, true );
		}
		else
		{
			float amplitude = RandomRange( r, 0.05f, 0.6f );
			float rows = RandomRange( r, 0.05f, 0.4f );
			mesh = b3CreateWaveMesh( cells, cells, 10.0f / cells, amplitude, rows, RandomRange( r, 0.05f, 0.4f ) );
		}
		b3CreateMeshShape( ground, &groundShape, mesh, b3Vec3_one );
		for ( int i = 0; i < 2; ++i )
		{
			groundDef.position = RandomVec3In( r, -2.0f, 2.0f );
			groundDef.position.y += 2.0f;
			groundDef.rotation = RandomRotation( r );
			b3BodyId body = b3CreateBody( world, &groundDef );
			SetMaterials( r, &groundShape );
			AddMesh( body, r, &groundShape );
		}
	}
	else if ( s_terrain )
	{
		AddTerrain( world, r );
		// Only for the walls.
		b3BodyDef groundDef = b3DefaultBodyDef();
		ground = b3CreateBody( world, &groundDef );
	}
	else
	{
		ground = AddGround( world, 20.0f );
	}
	b3ShapeDef def = b3DefaultShapeDef();
	// Walls, so that they stay together.
	for ( int i = 0; i < 4; ++i )
	{
		float along = i < 2 ? 0.0f : 3.5f;
		float across = 3.5f - along;
		float side = i % 2 == 0 ? 1.0f : -1.0f;
		b3BoxHull wall = b3MakeOffsetBoxHull( i < 2 ? 0.5f : 4.0f, 5.0f, i < 2 ? 4.0f : 0.5f,
											  (b3Vec3){ side * across, 5.0f, side * along } );
		b3CreateHullShape( ground, &def, &wall.base );
	}
	int count = 5 + (int)RandomBelow( r, 50 );
	for ( int i = 0; i < count; ++i )
	{
		AddBody( world, r );
	}
	int joints = (int)RandomBelow( r, (uint32_t)count / 2 );
	for ( int i = 0; i < joints; ++i )
	{
		AddJoint( world, r );
	}
}

void CreateRandomWorld( b3WorldId world, Random* r )
{
	s_sensors = false;
	s_meshes = false;
	s_terrain = false;
	CreateWorld( world, r );
}

void CreateMeshWorld( b3WorldId world, Random* r )
{
	s_sensors = Chance( r, 1, 4 );
	s_meshes = true;
	s_terrain = false;
	CreateWorld( world, r );
}

void CreateTerrainWorld( b3WorldId world, Random* r )
{
	s_sensors = Chance( r, 1, 4 );
	s_meshes = false;
	s_terrain = true;
	CreateWorld( world, r );
}

void CreateSensorWorld( b3WorldId world, Random* r )
{
	s_sensors = true;
	s_meshes = false;
	s_terrain = false;
	CreateWorld( world, r );
	// Some that stay where they are: a large one, and thin ones that the fast go through.
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Pos){ 0.0f, 2.0f, 0.0f };
	b3BodyId body = b3CreateBody( world, &bodyDef );
	b3ShapeDef def = b3DefaultShapeDef();
	def.isSensor = true;
	def.enableSensorEvents = true;
	b3BoxHull large = b3MakeBoxHull( 1.5f, 1.0f, 1.5f );
	b3CreateHullShape( body, &def, &large.base );
	for ( int i = 0; i < 3; ++i )
	{
		b3Transform transform = { RandomVec3In( r, -1.5f, 1.5f ), RandomRotation( r ) };
		b3BoxHull thin = b3MakeTransformedBoxHull( 0.02f, 2.0f, 2.0f, transform );
		b3CreateHullShape( body, &def, &thin.base );
	}
}

static bool OnOverlap( b3ShapeId shape, void* context )
{
	(void)shape, (void)context;
	return true;
}

static float OnCast( b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, uint64_t material, int triangle, int child,
					 void* context )
{
	(void)shape, (void)point, (void)normal, (void)material, (void)triangle, (void)child, (void)context;
	return fraction;
}

static void Ask( b3WorldId world, Random* r )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	b3Vec3 from = RandomVec3In( r, -3.0f, 3.0f );
	from.y += 4.0f;
	b3Vec3 along = RandomVec3In( r, -10.0f, 10.0f );
	switch ( RandomBelow( r, 3 ) )
	{
		case 0:
			b3World_CastRayClosest( world, from, along, filter );
			break;
		case 1:
		{
			b3AABB aabb = { from, b3Add( from, RandomVec3In( r, 0.1f, 4.0f ) ) };
			b3World_OverlapAABB( world, aabb, filter, OnOverlap, NULL );
			break;
		}
		default:
		{
			b3Vec3 center = b3Vec3_zero;
			b3ShapeProxy proxy = { &center, 1, RandomRange( r, 0.05f, 0.5f ) };
			b3World_CastShape( world, from, &proxy, along, filter, OnCast, NULL );
		}
	}
}

// What only a world with sensors has.
static void ActOnSensors( Random* r )
{
	b3BodyId id = s_live[RandomBelow( r, (uint32_t)s_count )].id;
	b3ShapeId shape;
	if ( Chance( r, 1, 2 ) )
	{
		b3Body_SetLinearVelocity( id, RandomVec3In( r, -100.0f, 100.0f ) );
	}
	else if ( b3Body_GetShapes( id, &shape, 1 ) == 1 )
	{
		b3Shape_EnableSensorEvents( shape, Chance( r, 2, 3 ) );
	}
}

static void Act( b3WorldId world, Random* r )
{
	if ( s_sensors && s_count > 0 && Chance( r, 1, 4 ) )
	{
		ActOnSensors( r );
		return;
	}
	if ( Chance( r, 1, 4 ) )
	{
		ActOnJoint( world, r );
		return;
	}
	uint32_t what = RandomBelow( r, 24 );
	if ( what < 4 )
	{
		if ( s_count < MOST )
		{
			AddBody( world, r );
		}
		return;
	}
	if ( what == 4 )
	{
		Ask( world, r );
		return;
	}
	if ( what == 5 )
	{
		b3World_SetGravity( world, Chance( r, 1, 2 ) ? (b3Vec3){ 0.0f, -10.0f, 0.0f } : RandomVec3In( r, -10.0f, 10.0f ) );
		return;
	}
	if ( s_count == 0 )
	{
		return;
	}
	Live* live = s_live + RandomBelow( r, (uint32_t)s_count );
	b3BodyId id = live->id;
	bool wake = Chance( r, 3, 4 );
	if ( what < 9 )
	{
		b3DestroyBody( id );
		*live = s_live[--s_count];
		return;
	}
	if ( what == 9 )
	{
		live->enabled = live->enabled == false;
		if ( live->enabled )
		{
			b3Body_Enable( id );
		}
		else
		{
			b3Body_Disable( id );
		}
		return;
	}
	if ( what == 10 )
	{
		b3Vec3 at = RandomVec3In( r, -2.5f, 2.5f );
		at.y = RandomRange( r, 0.5f, 8.0f );
		b3Body_SetTransform( id, at, RandomRotation( r ) );
		return;
	}
	if ( what == 11 )
	{
		live->type = (b3BodyType)RandomBelow( r, 3 );
		b3Body_SetType( id, live->type );
		return;
	}
	if ( live->type == b3_staticBody || live->enabled == false )
	{
		return;
	}
	if ( what < 14 )
	{
		b3Body_SetLinearVelocity( id, RandomVec3In( r, -8.0f, 8.0f ) );
		return;
	}
	if ( what == 14 )
	{
		b3Body_SetAngularVelocity( id, RandomVec3In( r, -10.0f, 10.0f ) );
		return;
	}
	if ( live->type == b3_kinematicBody )
	{
		b3Vec3 at = RandomVec3In( r, -2.5f, 2.5f );
		at.y = RandomRange( r, 0.5f, 5.0f );
		b3Body_SetTargetTransform( id, (b3WorldTransform){ at, RandomRotation( r ) }, 1.0f, wake );
		return;
	}
	float mass = b3Body_GetMass( id );
	b3Vec3 push = b3MulSV( mass, RandomVec3In( r, -10.0f, 10.0f ) );
	b3Pos point = b3Body_GetWorldPoint( id, RandomVec3In( r, -0.3f, 0.3f ) );
	switch ( what )
	{
		case 15:
			b3Body_ApplyForce( id, b3MulSV( 20.0f, push ), point, wake );
			break;
		case 16:
			b3Body_ApplyTorque( id, push, wake );
			break;
		case 17:
			b3Body_ApplyLinearImpulse( id, b3MulSV( 0.5f, push ), point, wake );
			break;
		case 18:
			b3Body_ApplyLinearImpulseToCenter( id, push, wake );
			break;
		case 19:
			b3Body_ApplyAngularImpulse( id, b3MulSV( 0.05f, push ), wake );
			break;
		case 20:
			b3Body_SetAwake( id, true );
			break;
		case 21:
			b3Body_SetAwake( id, false );
			break;
		default:
			// Often nothing, so that some have the time to go to sleep.
			break;
	}
}

void StepRandomWorld( b3WorldId world, Random* r, int step )
{
	// Quiet for some time, now and then.
	if ( step % 150 >= 50 )
	{
		return;
	}
	int count = Chance( r, 1, 2 ) ? (int)RandomBelow( r, 4 ) : 0;
	for ( int i = 0; i < count; ++i )
	{
		Act( world, r );
	}
}
