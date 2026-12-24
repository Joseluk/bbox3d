// A whole mesh next to a hull or a sphere, in every way that it can be asked for. And worlds of meshes where all that can be done to
// them is done.
#include "../manifolds.h"
#include "../meshes.h"
#include "../shapes.h"
#include "../stream.h"

#include "box3d/box3d.h"
#include "math_internal.h"

// A little beyond, on, or inside of a triangle of the mesh: where a shape has to be to touch it there with its lowest point.
static b3Transform PlaceOnMesh( Random* r, const b3Mesh* mesh, const Shape* shape )
{
	const b3MeshTriangle* triangles = b3GetMeshTriangles( mesh->data );
	const b3Vec3* vertices = b3GetMeshVertices( mesh->data );
	const b3MeshTriangle* t = triangles + RandomBelow( r, (uint32_t)mesh->data->triangleCount );
	b3Vec3 a = b3Mul( mesh->scale, vertices[t->index1] );
	b3Vec3 b = b3Mul( mesh->scale, vertices[t->index2] );
	b3Vec3 c = b3Mul( mesh->scale, vertices[t->index3] );
	uint32_t where = RandomBelow( r, 4 );
	float u = where == 0 ? 0.0f : RandomUnit( r );
	float v = where <= 1 ? 0.0f : RandomUnit( r );
	b3Vec3 on = b3Add( a, b3Add( b3MulSV( u * ( 1.0f - v ), b3Sub( b, a ) ), b3MulSV( v, b3Sub( c, a ) ) ) );
	b3Vec3 up = b3MakeNormalFromPoints( a, b, c );
	if ( mesh->scale.x * mesh->scale.y * mesh->scale.z < 0.0f )
	{
		up = b3Neg( up );
	}
	b3Transform xf = { b3Vec3_zero, RandomTurn( r ) };
	b3ShapeProxy proxy = ShapeAsProxy( shape );
	int lowest = b3GetProxySupport( &proxy, b3InvRotateVector( xf.q, b3Neg( up ) ) );
	uint32_t depth = RandomBelow( r, 8 );
	float gap = depth == 0 ? 0.0f : depth == 1 ? -RandomRange( r, 0.0f, 0.5f ) : RandomRange( r, -0.03f, 0.03f );
	b3Vec3 point = b3RotateVector( xf.q, proxy.points[lowest] );
	xf.p = b3Sub( b3MulAdd( on, proxy.radius + gap, up ), point );
	return xf;
}

void CaseSurface( Writer* w, Random* r )
{
	b3MeshData* data = RandomMesh( r );
	b3Mesh mesh = { data, RandomScale( r ) };
	Shape shape = RandomShape( r, RandomBelow( r, 4 ) == 0 ? SPHERE : HULL );
	if ( data == NULL )
	{
		FreeShape( &shape );
		return;
	}
	for ( int i = 0; i < 4; ++i )
	{
		b3Transform xf = PlaceOnMesh( r, &mesh, &shape );
		bool speculative = RandomBelow( r, 4 ) != 0;
		bool ghosts = RandomBelow( r, 3 ) != 0;
		int capacity = RandomBelow( r, 6 ) == 0 ? (int)RandomBelow( r, 10 ) : 8;
		b3Manifold manifolds[16];
		int count = shape.kind == HULL
						? b3CollideMeshAndHull( manifolds, capacity, &mesh, shape.hull, xf, speculative, ghosts )
						: b3CollideMeshAndSphere( manifolds, capacity, &mesh, &shape.sphere, xf, speculative, ghosts );
		Begin( w, "surface" );
		PutI32( w, "kind", (int)shape.kind );
		PutTransform( w, "at", xf );
		PutBool( w, "speculative", speculative );
		PutBool( w, "ghosts", ghosts );
		PutI32( w, "manifolds", count );
		End( w );
		for ( int j = 0; j < count; ++j )
		{
			for ( int k = 0; k < manifolds[j].pointCount; ++k )
			{
				// Only a contact of a world has this, where it is the same.
				manifolds[j].points[k].baseSeparation = manifolds[j].points[k].separation;
			}
			PutSurfaceManifold( w, manifolds + j );
		}
	}
	FreeShape( &shape );
	b3DestroyMesh( data );
}

#define MOST 24

typedef struct MeshWorld
{
	b3WorldId id;
	b3BodyId bodies[MOST];
	b3ShapeId shapes[MOST];
	b3Vec3 scales[MOST];
	int count;
	b3MeshData* meshes[64];
	int meshCount;
} MeshWorld;

static b3SurfaceMaterial RandomMaterial( Random* r )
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

static b3MeshData* KeepMesh( MeshWorld* m, Random* r )
{
	b3MeshData* data = RandomMesh( r );
	if ( data != NULL )
	{
		m->meshes[m->meshCount++] = data;
	}
	return data;
}

static void AddMeshBody( MeshWorld* m, Random* r )
{
	b3BodyDef def = b3DefaultBodyDef();
	uint32_t type = RandomBelow( r, 6 );
	def.type = type == 0 ? b3_kinematicBody : type == 1 ? b3_dynamicBody : b3_staticBody;
	def.position = RandomVec3In( r, -1.0f, 1.0f );
	def.rotation = RandomTurn( r );
	if ( type == 0 )
	{
		def.angularVelocity = RandomVec3In( r, -1.0f, 1.0f );
	}
	def.gravityScale = 0.0f;
	b3ShapeDef shape = b3DefaultShapeDef();
	b3SurfaceMaterial materials[4];
	int count = (int)RandomBelow( r, 5 );
	for ( int i = 0; i < count; ++i )
	{
		materials[i] = RandomMaterial( r );
	}
	shape.baseMaterial = RandomMaterial( r );
	shape.materials = materials;
	shape.materialCount = count;
	shape.isSensor = RandomBelow( r, 8 ) == 0;
	shape.enableSensorEvents = shape.isSensor;
	shape.enableHitEvents = RandomBelow( r, 2 ) == 0;
	shape.invokeContactCreation = RandomBelow( r, 2 ) == 0;
	b3MeshData* data = KeepMesh( m, r );
	b3Vec3 scale = RandomScale( r );
	if ( data == NULL )
	{
		return;
	}
	m->bodies[m->count] = b3CreateBody( m->id, &def );
	m->scales[m->count] = scale;
	m->shapes[m->count] = b3CreateMeshShape( m->bodies[m->count], &shape, data, scale );
	m->count += 1;
}

static void AddTouching( MeshWorld* m, Random* r, int meshBodies )
{
	int which = (int)RandomBelow( r, (uint32_t)meshBodies );
	Shape shape = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
	b3Mesh mesh = { b3Shape_GetMesh( m->shapes[which] ).data, m->scales[which] };
	b3Transform local = PlaceOnMesh( r, &mesh, &shape );
	b3Transform on = b3Body_GetTransform( m->bodies[which] );
	b3Transform xf = b3MulTransforms( on, local );
	b3BodyDef def = b3DefaultBodyDef();
	def.type = b3_dynamicBody;
	def.position = xf.p;
	def.rotation = b3NormalizeQuat( xf.q );
	float speed = RandomBelow( r, 4 ) == 0 ? 60.0f : 1.0f;
	def.linearVelocity = RandomVec3In( r, -speed, speed );
	def.angularVelocity = RandomVec3In( r, -1.0f, 1.0f );
	def.isBullet = RandomBelow( r, 4 ) == 0;
	def.enableContactRecycling = RandomBelow( r, 4 ) != 0;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial = RandomMaterial( r );
	shapeDef.enableHitEvents = RandomBelow( r, 2 ) == 0;
	shapeDef.enableSensorEvents = RandomBelow( r, 2 ) == 0;
	shapeDef.enableSpeculativeContact = RandomBelow( r, 4 ) != 0;
	b3BodyId body = b3CreateBody( m->id, &def );
	m->bodies[m->count] = body;
	m->shapes[m->count] = shape.kind == SPHERE	  ? b3CreateSphereShape( body, &shapeDef, &shape.sphere )
						  : shape.kind == CAPSULE ? b3CreateCapsuleShape( body, &shapeDef, &shape.capsule )
												  : b3CreateHullShape( body, &shapeDef, shape.hull );
	m->count += 1;
	FreeShape( &shape );
}

static void Act( MeshWorld* m, Random* r )
{
	int which = (int)RandomBelow( r, (uint32_t)m->count );
	b3ShapeId shape = m->shapes[which];
	uint32_t what = RandomBelow( r, 8 );
	if ( what == 0 )
	{
		b3Body_SetLinearVelocity( m->bodies[which], RandomVec3In( r, -5.0f, 5.0f ) );
	}
	else if ( what == 1 )
	{
		b3Vec3 at = RandomVec3In( r, -1.0f, 1.0f );
		b3Body_SetTransform( m->bodies[which], at, RandomTurn( r ) );
	}
	else if ( what == 2 )
	{
		b3Body_SetAwake( m->bodies[which], RandomBelow( r, 2 ) == 0 );
	}
	else if ( what == 3 )
	{
		b3Shape_SetFriction( shape, RandomRange( r, 0.0f, 1.0f ) );
	}
	else if ( b3Shape_GetType( shape ) != b3_meshShape )
	{
		return;
	}
	else if ( what < 6 )
	{
		b3MeshData* data = KeepMesh( m, r );
		b3Vec3 scale = RandomScale( r );
		if ( data != NULL )
		{
			b3Shape_SetMesh( shape, data, scale );
			m->scales[which] = scale;
		}
	}
	else if ( what == 6 )
	{
		uint32_t index = RandomBelow( r, (uint32_t)b3Shape_GetMeshMaterialCount( shape ) );
		b3Shape_SetMeshMaterial( shape, RandomMaterial( r ), (int)index );
	}
	else
	{
		uint32_t index = RandomBelow( r, (uint32_t)b3Shape_GetMeshMaterialCount( shape ) );
		b3SurfaceMaterial found = b3Shape_GetMeshSurfaceMaterial( shape, (int)index );
		b3Shape_SetSurfaceMaterial( shape, found );
	}
}

static float OnCast( b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, uint64_t material, int triangle, int child,
					 void* context )
{
	(void)child;
	Writer* w = context;
	Begin( w, "cast" );
	PutI32( w, "shape", shape.index1 );
	PutVec3( w, "point", point );
	PutVec3( w, "normal", normal );
	PutF32( w, "fraction", fraction );
	PutU64( w, "material", material );
	PutI32( w, "triangle", triangle );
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

static void Ask( Writer* w, Random* r, const MeshWorld* m )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	b3Vec3 from = RandomVec3In( r, -4.0f, 4.0f );
	b3Vec3 along = b3Sub( RandomVec3In( r, -1.0f, 1.0f ), from );
	b3World_CastRay( m->id, from, b3MulSV( 2.0f, along ), filter, OnCast, w );
	float radius = RandomRange( r, 0.0f, 0.5f );
	b3Vec3 points[2] = { b3Vec3_zero, RandomVec3In( r, -0.5f, 0.5f ) };
	b3ShapeProxy proxy = { points, 2, radius };
	b3World_CastShape( m->id, from, &proxy, along, filter, OnCast, w );
	b3Vec3 near = RandomVec3In( r, -1.5f, 1.5f );
	b3World_OverlapShape( m->id, near, &proxy, filter, OnOverlap, w );
	b3Capsule mover = { points[0], points[1], radius + 0.05f };
	b3World_CollideMover( m->id, near, &mover, filter, OnPlanes, w );
	float fraction = b3World_CastMover( m->id, from, &mover, along, filter, NULL, NULL );
	b3Vec3 closest;
	b3BodyId body = m->bodies[RandomBelow( r, (uint32_t)m->count )];
	float distance = b3Body_GetClosestPoint( body, &closest, near );
	b3BodyCastResult hit = b3Body_CastRay( body, from, along, filter, 1.0f, b3Body_GetTransform( body ) );
	Begin( w, "asked" );
	PutF32( w, "mover", fraction );
	PutF32( w, "distance", distance );
	PutVec3( w, "closest", closest );
	PutBool( w, "hit", hit.hit );
	PutF32( w, "fraction", hit.fraction );
	PutI32( w, "triangle", hit.triangleIndex );
	PutU64( w, "material", hit.userMaterialId );
	End( w );
}

static void PutWorld( Writer* w, const MeshWorld* m, bool solved )
{
	b3Counters c = b3World_GetCounters( m->id );
	// A step without contacts, or that solves nothing, leaves the counts of an earlier one.
	solved = solved && c.awakeContactCount > 0;
	Begin( w, "world" );
	PutI32( w, "contacts", c.contactCount );
	PutI32( w, "recycled", c.recycledContactCount );
	PutI32( w, "sat calls", solved ? c.satCallCount : 0 );
	PutI32( w, "sat hits", solved ? c.satCacheHitCount : 0 );
	PutI32( w, "distance iterations", c.distanceIterations );
	PutI32( w, "root iterations", c.rootIterations );
	End( w );
	for ( int i = 0; i < m->count; ++i )
	{
		b3MassData mass = b3Body_GetMassData( m->bodies[i] );
		Begin( w, "body" );
		PutTransform( w, "transform", b3Body_GetTransform( m->bodies[i] ) );
		PutVec3( w, "velocity", b3Body_GetLinearVelocity( m->bodies[i] ) );
		PutVec3( w, "spin", b3Body_GetAngularVelocity( m->bodies[i] ) );
		PutBool( w, "awake", b3Body_IsAwake( m->bodies[i] ) );
		PutF32( w, "mass", mass.mass );
		PutAABB( w, "box", b3Shape_GetAABB( m->shapes[i] ) );
		End( w );
	}
	b3ContactEvents events = b3World_GetContactEvents( m->id );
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

void CaseMeshWorld( Writer* w, Random* r )
{
	MeshWorld m = { 0 };
	b3WorldDef def = b3DefaultWorldDef();
	def.hitEventThreshold = 0.2f;
	def.enableRestitutionPropagation = RandomBelow( r, 2 ) == 0;
	m.id = b3CreateWorld( &def );
	int wanted = 1 + (int)RandomBelow( r, 2 );
	for ( int i = 0; i < wanted; ++i )
	{
		AddMeshBody( &m, r );
	}
	int meshBodies = m.count;
	if ( meshBodies > 0 )
	{
		int touching = 1 + (int)RandomBelow( r, 12 );
		for ( int i = 0; i < touching; ++i )
		{
			AddTouching( &m, r, meshBodies );
		}
		for ( int step = 0; step < 8; ++step )
		{
			if ( step > 2 && RandomBelow( r, 2 ) == 0 )
			{
				Act( &m, r );
			}
			bool solved = RandomBelow( r, 8 ) != 0;
			b3World_Step( m.id, solved ? 1.0f / 60.0f : 0.0f, 1 + (int)RandomBelow( r, 4 ) );
			PutWorld( w, &m, solved );
			PutManifolds( w, m.shapes, m.count, step );
			Ask( w, r, &m );
		}
	}
	b3DestroyWorld( m.id );
	for ( int i = 0; i < m.meshCount; ++i )
	{
		b3DestroyMesh( m.meshes[i] );
	}
}
