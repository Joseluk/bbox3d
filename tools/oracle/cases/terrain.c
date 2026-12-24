// Small worlds on height fields and compounds, where all is done to them, and what the program is asked.
#include "../manifolds.h"
#include "../meshes.h"
#include "../sensors.h"
#include "../shapes.h"
#include "../stream.h"
#include "../terrain.h"

#include "compound.h"
#include "math_internal.h"
#include "shape.h"

#include "box3d/box3d.h"

#include <string.h>

#define MOST 32

typedef struct Ground
{
	b3HeightFieldData* field;
	b3CompoundData* compound;
} Ground;

typedef struct TerrainWorld
{
	b3WorldId id;
	b3BodyId bodies[MOST];
	b3ShapeId shapes[MOST];
	int count;
	// The first ones, and all that they were.
	Ground grounds[4];
	int groundCount;
	Ground all[32];
	int allCount;
	b3MeshData* mesh;
	b3Vec3 base;
	// What the program was asked. The order does not count.
	uint64_t asked;
	int filterCalls;
	int preSolveCalls;
} TerrainWorld;

static uint64_t Stir( uint64_t h, uint64_t v )
{
	h ^= v;
	h *= 0x9e3779b97f4a7c15ull;
	return h ^ ( h >> 29 );
}

static uint64_t StirFloat( uint64_t h, float v )
{
	uint32_t bits;
	memcpy( &bits, &v, 4 );
	return Stir( h, bits );
}

static bool OnFilter( b3ShapeId a, b3ShapeId b, void* context )
{
	TerrainWorld* t = context;
	t->filterCalls += 1;
	int low = b3MinInt( a.index1, b.index1 );
	int high = b3MaxInt( a.index1, b.index1 );
	t->asked += Stir( Stir( 1, (uint64_t)low ), (uint64_t)high );
	return ( low + high ) % 5 != 0;
}

static bool OnPreSolve( b3ShapeId a, b3ShapeId b, b3Pos point, b3Vec3 normal, void* context )
{
	TerrainWorld* t = context;
	t->preSolveCalls += 1;
	uint64_t h = Stir( Stir( 2, (uint64_t)a.index1 ), (uint64_t)b.index1 );
	h = StirFloat( StirFloat( StirFloat( h, point.x ), point.y ), point.z );
	h = StirFloat( StirFloat( StirFloat( h, normal.x ), normal.y ), normal.z );
	t->asked += h;
	return normal.x < 0.8f;
}

static b3SurfaceMaterial AnyMaterial( Random* r )
{
	b3SurfaceMaterial m = b3DefaultSurfaceMaterial();
	m.friction = RandomRange( r, 0.0f, 1.0f );
	m.restitution = RandomBelow( r, 3 ) == 0 ? RandomRange( r, 0.0f, 1.0f ) : 0.0f;
	m.rollingResistance = RandomBelow( r, 3 ) == 0 ? RandomRange( r, 0.0f, 0.5f ) : 0.0f;
	m.userMaterialId = RandomBelow( r, 100 );
	if ( RandomBelow( r, 4 ) == 0 )
	{
		m.tangentVelocity = RandomVec3In( r, -1.0f, 1.0f );
	}
	return m;
}

static void AnyFlags( b3ShapeDef* def, Random* r )
{
	def->enableHitEvents = RandomBelow( r, 2 ) == 0;
	def->enableSensorEvents = RandomBelow( r, 2 ) == 0;
	def->enableSpeculativeContact = RandomBelow( r, 4 ) != 0;
	def->enableCustomFiltering = RandomBelow( r, 4 ) == 0;
	def->enablePreSolveEvents = RandomBelow( r, 4 ) == 0;
	def->invokeContactCreation = RandomBelow( r, 2 ) == 0;
	if ( RandomBelow( r, 8 ) == 0 )
	{
		def->filter.maskBits = 1ull << RandomBelow( r, 2 );
	}
	if ( RandomBelow( r, 8 ) == 0 )
	{
		def->filter.categoryBits = 1ull << RandomBelow( r, 2 );
	}
}

// Puts a height field or a compound on a body.
static b3ShapeId MakeGround( TerrainWorld* t, Random* r, b3BodyId body, Ground* ground )
{
	b3ShapeDef def = b3DefaultShapeDef();
	b3SurfaceMaterial materials[4];
	int count = (int)RandomBelow( r, 5 );
	for ( int i = 0; i < count; ++i )
	{
		materials[i] = AnyMaterial( r );
	}
	def.baseMaterial = AnyMaterial( r );
	def.materials = materials;
	def.materialCount = count;
	AnyFlags( &def, r );
	ground->field = NULL;
	ground->compound = NULL;
	b3ShapeId id;
	if ( RandomBelow( r, 2 ) == 0 )
	{
		def.isSensor = RandomBelow( r, 8 ) == 0;
		ground->field = RandomField( r );
		id = b3CreateHeightFieldShape( body, &def, ground->field );
	}
	else
	{
		ground->compound = RandomCompound( r );
		id = b3CreateBakedCompoundShape( body, &def, ground->compound );
	}
	t->all[t->allCount++] = *ground;
	return id;
}

static void AddGround( TerrainWorld* t, Random* r )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.position = b3Add( t->base, RandomVec3In( r, -1.0f, 1.0f ) );
	def.rotation = RandomBelow( r, 3 ) == 0 ? RandomTurn( r ) : b3Quat_identity;
	b3BodyId body = b3CreateBody( t->id, &def );
	t->bodies[t->count] = body;
	t->shapes[t->count] = MakeGround( t, r, body, t->grounds + t->count );
	t->count += 1;
	t->groundCount += 1;
}

static void PointOnTriangle( Random* r, const b3Vec3* v, b3Vec3* on, b3Vec3* up )
{
	uint32_t where = RandomBelow( r, 4 );
	float a = where == 0 ? 0.0f : RandomUnit( r );
	float b = where <= 1 ? 0.0f : RandomUnit( r );
	*on = b3Add( v[0], b3Add( b3MulSV( a * ( 1.0f - b ), b3Sub( v[1], v[0] ) ), b3MulSV( b, b3Sub( v[2], v[0] ) ) ) );
	*up = b3MakeNormalFromPoints( v[0], v[1], v[2] );
}

// A place on the surface, and which way it faces there.
static void PointOnGround( Random* r, const Ground* ground, b3Vec3* on, b3Vec3* up )
{
	if ( ground->field != NULL )
	{
		int triangle = (int)RandomBelow( r, (uint32_t)b3GetHeightFieldTriangleCount( ground->field ) );
		b3Triangle t = b3GetHeightFieldTriangle( ground->field, triangle );
		PointOnTriangle( r, t.vertices, on, up );
		return;
	}
	const b3CompoundData* c = ground->compound;
	int children = c->capsuleCount + c->hullCount + c->meshCount + c->sphereCount;
	b3ChildShape child = b3GetCompoundChild( c, (int)RandomBelow( r, (uint32_t)children ) );
	b3Vec3 way = b3Normalize( RandomVec3In( r, -1.0f, 1.0f ) );
	if ( child.type == b3_meshShape )
	{
		int triangle = (int)RandomBelow( r, (uint32_t)child.mesh.data->triangleCount );
		b3Triangle t = b3GetMeshTriangle( &child.mesh, triangle );
		PointOnTriangle( r, t.vertices, on, up );
	}
	else if ( child.type == b3_hullShape )
	{
		*on = b3GetHullPoints( child.hull )[RandomBelow( r, (uint32_t)child.hull->vertexCount )];
		*up = b3Normalize( b3Sub( *on, child.hull->center ) );
	}
	else if ( child.type == b3_capsuleShape )
	{
		*on = b3MulAdd( RandomBelow( r, 2 ) == 0 ? child.capsule.center1 : child.capsule.center2, child.capsule.radius, way );
		*up = way;
	}
	else
	{
		*on = b3MulAdd( child.sphere.center, child.sphere.radius, way );
		*up = way;
	}
	*on = b3TransformPoint( child.transform, *on );
	*up = b3RotateVector( child.transform.q, *up );
}

static void AddTouching( TerrainWorld* t, Random* r )
{
	int which = (int)RandomBelow( r, (uint32_t)t->groundCount );
	Shape shape = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
	b3Vec3 on, up;
	PointOnGround( r, t->grounds + which, &on, &up );
	b3Quat turn = RandomTurn( r );
	b3ShapeProxy proxy = ShapeAsProxy( &shape );
	int lowest = b3GetProxySupport( &proxy, b3InvRotateVector( turn, b3Neg( up ) ) );
	uint32_t depth = RandomBelow( r, 8 );
	float gap = depth == 0 ? 0.0f : depth == 1 ? -RandomRange( r, 0.0f, 0.5f ) : RandomRange( r, -0.03f, 0.03f );
	b3Vec3 p = b3Sub( b3MulAdd( on, proxy.radius + gap, up ), b3RotateVector( turn, proxy.points[lowest] ) );
	b3Transform xf = b3MulTransforms( b3Body_GetTransform( t->bodies[which] ), (b3Transform){ p, turn } );

	b3BodyDef def = b3DefaultBodyDef();
	def.type = RandomBelow( r, 8 ) == 0 ? b3_kinematicBody : b3_dynamicBody;
	def.position = xf.p;
	def.rotation = b3NormalizeQuat( xf.q );
	uint32_t hurry = RandomBelow( r, 4 );
	float speed = hurry == 0 ? 100.0f : 1.0f;
	def.linearVelocity = RandomVec3In( r, -speed, speed );
	def.angularVelocity = RandomVec3In( r, -1.0f, 1.0f );
	def.isBullet = RandomBelow( r, 4 ) == 0;
	def.enableContactRecycling = RandomBelow( r, 4 ) != 0;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial = AnyMaterial( r );
	AnyFlags( &shapeDef, r );
	b3BodyId body = b3CreateBody( t->id, &def );
	t->bodies[t->count] = body;
	t->shapes[t->count] = shape.kind == SPHERE	  ? b3CreateSphereShape( body, &shapeDef, &shape.sphere )
						  : shape.kind == CAPSULE ? b3CreateCapsuleShape( body, &shapeDef, &shape.capsule )
												  : b3CreateHullShape( body, &shapeDef, shape.hull );
	t->count += 1;
	FreeShape( &shape );
}

static void Act( TerrainWorld* t, Random* r )
{
	int which = (int)RandomBelow( r, (uint32_t)t->count );
	if ( RandomBelow( r, 2 ) == 0 )
	{
		which = (int)RandomBelow( r, (uint32_t)t->groundCount );
	}
	bool isGround = which < t->groundCount;
	b3BodyId body = t->bodies[which];
	b3ShapeId shape = t->shapes[which];
	bool isCompound = b3Shape_GetType( shape ) == b3_compoundShape;
	switch ( RandomBelow( r, 10 ) )
	{
		case 0:
			b3Body_SetLinearVelocity( body, RandomVec3In( r, -5.0f, 5.0f ) );
			break;
		case 1:
		{
			b3Vec3 at = b3Add( t->base, RandomVec3In( r, -1.0f, 1.0f ) );
			b3Body_SetTransform( body, at, RandomTurn( r ) );
			break;
		}
		case 2:
			b3Body_SetAwake( body, RandomBelow( r, 2 ) == 0 );
			break;
		case 3:
			if ( isCompound == false )
			{
				b3Shape_SetFriction( shape, RandomRange( r, 0.0f, 1.0f ) );
			}
			break;
		case 4:
			b3Body_Disable( body );
			break;
		case 5:
			b3Body_Enable( body );
			break;
		case 6:
		{
			b3Filter filter = b3DefaultFilter();
			filter.maskBits = RandomBelow( r, 2 ) == 0 ? 1 : UINT64_MAX;
			b3Shape_SetFilter( shape, filter, RandomBelow( r, 2 ) == 0 );
			break;
		}
		case 7:
			if ( isGround == false )
			{
				b3Sphere sphere = RandomSphere( r );
				b3Shape_SetSphere( shape, &sphere );
			}
			break;
		case 8:
			if ( isGround )
			{
				b3DestroyShape( shape, true );
				t->shapes[which] = MakeGround( t, r, body, t->grounds + which );
			}
			break;
		default:
			if ( isCompound == false )
			{
				uint32_t index = RandomBelow( r, (uint32_t)b3Shape_GetMeshMaterialCount( shape ) );
				b3Shape_SetMeshMaterial( shape, AnyMaterial( r ), (int)index );
			}
			break;
	}
}

static float OnCast( b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, uint64_t material, int triangle, int child, void* context )
{
	Writer* w = context;
	Begin( w, "cast" );
	PutI32( w, "shape", shape.index1 );
	PutVec3( w, "point", point );
	PutVec3( w, "normal", normal );
	PutF32( w, "fraction", fraction );
	PutU64( w, "material", material );
	PutI32( w, "triangle", triangle );
	PutI32( w, "child", child );
	End( w );
	return fraction;
}

static bool OnPlanes( b3ShapeId shape, const b3PlaneResult* planes, int count, void* context )
{
	Writer* w = context;
	for ( int i = 0; i < count; ++i )
	{
		Begin( w, "plane" );
		PutI32( w, "shape", shape.index1 );
		PutVec3( w, "normal", planes[i].plane.normal );
		PutF32( w, "offset", planes[i].plane.offset );
		PutVec3( w, "point", planes[i].point );
		PutI32( w, "triangle", planes[i].triangleIndex );
		PutI32( w, "child", planes[i].childIndex );
		PutI32( w, "material", planes[i].materialIndex );
		End( w );
	}
	return true;
}

static bool OnOverlap( b3ShapeId shape, void* context )
{
	Writer* w = context;
	Begin( w, "overlap" );
	PutI32( w, "shape", shape.index1 );
	End( w );
	return true;
}

static void Ask( Writer* w, Random* r, const TerrainWorld* t )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	int which = (int)RandomBelow( r, (uint32_t)t->count );
	b3AABB box = b3Shape_GetAABB( t->shapes[which] );
	b3Vec3 center = b3AABB_Center( box );
	b3Vec3 extents = b3AABB_Extents( box );
	b3Vec3 from = b3Add( center, RandomVec3In( r, -4.0f, 4.0f ) );
	b3Vec3 to = b3Add( center, b3Mul( extents, RandomVec3In( r, -1.0f, 1.0f ) ) );
	b3Vec3 along = b3Sub( to, from );
	b3World_CastRay( t->id, from, b3MulSV( 2.0f, along ), filter, OnCast, w );
	float radius = RandomRange( r, 0.0f, 0.5f );
	b3Vec3 points[2] = { b3Vec3_zero, RandomVec3In( r, -0.5f, 0.5f ) };
	b3ShapeProxy proxy = { points, 2, radius };
	b3World_CastShape( t->id, from, &proxy, along, filter, OnCast, w );
	b3Vec3 near = b3Add( to, RandomVec3In( r, -0.5f, 0.5f ) );
	b3World_OverlapShape( t->id, near, &proxy, filter, OnOverlap, w );
	b3Capsule mover = { points[0], points[1], radius + 0.05f };
	b3World_CollideMover( t->id, near, &mover, filter, OnPlanes, w );
	float fraction = b3World_CastMover( t->id, from, &mover, along, filter, NULL, NULL );
	b3BodyId body = t->bodies[which];
	b3BodyCastResult hit = b3Body_CastRay( body, from, along, filter, 1.0f, b3Body_GetTransform( body ) );
	b3BodyCastResult cast = b3Body_CastShape( body, from, &proxy, along, filter, 1.0f, false, b3Body_GetTransform( body ) );
	bool overlaps = b3Body_OverlapShape( body, near, &proxy, filter, b3Body_GetTransform( body ) );
	b3BodyPlaneResult planes[4];
	int planeCount = b3Body_CollideMover( body, planes, 4, near, &mover, filter, b3Body_GetTransform( body ) );
	Begin( w, "asked" );
	PutF32( w, "mover", fraction );
	PutBool( w, "hit", hit.hit );
	PutF32( w, "fraction", hit.fraction );
	PutI32( w, "triangle", hit.triangleIndex );
	PutU64( w, "material", hit.userMaterialId );
	PutBool( w, "cast hit", cast.hit );
	PutF32( w, "cast fraction", cast.fraction );
	PutU64( w, "cast material", cast.userMaterialId );
	PutBool( w, "overlaps", overlaps );
	PutI32( w, "planes", planeCount );
	End( w );
}

static void PutWorld( Writer* w, const TerrainWorld* t, bool solved )
{
	b3Counters c = b3World_GetCounters( t->id );
	// A step without contacts, or that solves nothing, leaves the counts of an earlier one.
	solved = solved && c.awakeContactCount > 0;
	Begin( w, "world" );
	PutI32( w, "contacts", c.contactCount );
	PutI32( w, "recycled", c.recycledContactCount );
	PutI32( w, "sat calls", solved ? c.satCallCount : 0 );
	PutI32( w, "sat hits", solved ? c.satCacheHitCount : 0 );
	PutI32( w, "distance iterations", c.distanceIterations );
	PutI32( w, "root iterations", c.rootIterations );
	PutU64( w, "asked", t->asked );
	PutI32( w, "filter calls", t->filterCalls );
	PutI32( w, "pre-solve calls", t->preSolveCalls );
	End( w );
	for ( int i = 0; i < t->count; ++i )
	{
		Begin( w, "body" );
		PutTransform( w, "transform", b3Body_GetTransform( t->bodies[i] ) );
		PutVec3( w, "velocity", b3Body_GetLinearVelocity( t->bodies[i] ) );
		PutVec3( w, "spin", b3Body_GetAngularVelocity( t->bodies[i] ) );
		PutBool( w, "awake", b3Body_IsAwake( t->bodies[i] ) );
		PutAABB( w, "box", b3Shape_GetAABB( t->shapes[i] ) );
		End( w );
	}
	b3ContactEvents events = b3World_GetContactEvents( t->id );
	for ( int i = 0; i < events.hitCount; ++i )
	{
		const b3ContactHitEvent* e = events.hitEvents + i;
		Begin( w, "hit" );
		PutI32( w, "shape a", e->shapeIdA.index1 );
		PutI32( w, "shape b", e->shapeIdB.index1 );
		PutVec3( w, "point", e->point );
		PutVec3( w, "normal", e->normal );
		PutF32( w, "speed", e->approachSpeed );
		PutU64( w, "material a", e->userMaterialIdA );
		PutU64( w, "material b", e->userMaterialIdB );
		End( w );
	}
}

void CaseTerrain( Writer* w, Random* r )
{
	TerrainWorld t = { 0 };
	b3WorldDef def = b3DefaultWorldDef();
	def.hitEventThreshold = 0.2f;
	def.enableRestitutionPropagation = RandomBelow( r, 2 ) == 0;
	t.id = b3CreateWorld( &def );
	b3World_SetCustomFilterCallback( t.id, OnFilter, &t );
	b3World_SetPreSolveCallback( t.id, OnPreSolve, &t );
	if ( RandomBelow( r, 8 ) == 0 )
	{
		t.base = RandomVec3In( r, -800.0f, 800.0f );
	}
	int wanted = 1 + (int)RandomBelow( r, 3 );
	for ( int i = 0; i < wanted; ++i )
	{
		AddGround( &t, r );
	}
	if ( RandomBelow( r, 6 ) == 0 )
	{
		// A mesh that moves touches no ground.
		t.mesh = RandomMesh( r );
	}
	if ( t.mesh != NULL )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = t.base;
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.enableCustomFiltering = true;
		t.bodies[t.count] = b3CreateBody( t.id, &bodyDef );
		t.shapes[t.count] = b3CreateMeshShape( t.bodies[t.count], &shapeDef, t.mesh, b3Vec3_one );
		t.count += 1;
	}
	int touching = 1 + (int)RandomBelow( r, 12 );
	for ( int i = 0; i < touching; ++i )
	{
		AddTouching( &t, r );
	}
	for ( int step = 0; step < 10; ++step )
	{
		if ( step > 2 && RandomBelow( r, 2 ) == 0 )
		{
			Act( &t, r );
		}
		bool solved = RandomBelow( r, 8 ) != 0;
		b3World_Step( t.id, solved ? 1.0f / 60.0f : 0.0f, 1 + (int)RandomBelow( r, 4 ) );
		PutWorld( w, &t, solved );
		PutManifolds( w, t.shapes, t.count, step );
		PutSensors( w, t.id, t.shapes, t.count );
		Ask( w, r, &t );
	}
	b3DestroyWorld( t.id );
	for ( int i = 0; i < t.allCount; ++i )
	{
		if ( t.all[i].field != NULL )
		{
			b3DestroyHeightField( t.all[i].field );
		}
		else
		{
			b3DestroyCompound( t.all[i].compound );
		}
	}
	if ( t.mesh != NULL )
	{
		b3DestroyMesh( t.mesh );
	}
}
