// Characters: the planes that push one, and what is left of a velocity. And the queries of one body and of a world with a mover.
#include "../shapes.h"
#include "../stream.h"

#include "box3d/box3d.h"

#include <float.h>

#define MOST_PLANES 8

static b3Vec3 RandomNormal( Random* r )
{
	b3Quat turn = RandomTurn( r );
	uint32_t axis = RandomBelow( r, 3 );
	return b3RotateVector( turn, axis == 0 ? b3Vec3_axisX : axis == 1 ? b3Vec3_axisY : b3Vec3_axisZ );
}

void CasePlanes( Writer* w, Random* r )
{
	b3CollisionPlane planes[MOST_PLANES];
	int count = (int)RandomBelow( r, MOST_PLANES + 1 );
	bool awkward = RandomBelow( r, 4 ) == 0;
	for ( int i = 0; i < count; ++i )
	{
		b3CollisionPlane* p = planes + i;
		p->plane.normal = awkward ? RandomFiniteVec3( r ) : RandomNormal( r );
		p->plane.offset = awkward ? RandomAny( r ) : RandomRange( r, -0.5f, 1.0f );
		p->pushLimit = RandomBelow( r, 3 ) == 0 ? RandomRange( r, 0.0f, 0.3f ) : FLT_MAX;
		p->push = RandomRange( r, 0.0f, 1.0f );
		p->clipVelocity = RandomBelow( r, 4 ) != 0;
	}
	b3Vec3 target = awkward ? RandomFiniteVec3( r ) : RandomVec3In( r, -1.0f, 1.0f );
	b3PlaneSolverResult result = b3SolvePlanes( target, planes, count );
	Begin( w, "planes" );
	PutI32( w, "count", count );
	PutVec3( w, "target", target );
	PutVec3( w, "delta", result.delta );
	PutI32( w, "iterations", result.iterationCount );
	End( w );
	for ( int i = 0; i < count; ++i )
	{
		Begin( w, "plane" );
		PutVec3( w, "normal", planes[i].plane.normal );
		PutF32( w, "offset", planes[i].plane.offset );
		PutF32( w, "limit", planes[i].pushLimit );
		PutF32( w, "push", planes[i].push );
		End( w );
	}
	b3Vec3 velocity = awkward ? RandomFiniteVec3( r ) : RandomVec3In( r, -10.0f, 10.0f );
	Begin( w, "clip" );
	PutVec3( w, "velocity", velocity );
	PutVec3( w, "clipped", b3ClipVector( velocity, planes, count ) );
	End( w );
}

static b3QueryFilter RandomQueryFilter( Random* r )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	if ( RandomBelow( r, 4 ) == 0 )
	{
		filter.maskBits = 1 + RandomBelow( r, 3 );
	}
	if ( RandomBelow( r, 8 ) == 0 )
	{
		filter.categoryBits = 1 + RandomBelow( r, 3 );
	}
	return filter;
}

static void AddShapes( Random* r, b3BodyId body )
{
	int count = (int)RandomBelow( r, 5 );
	for ( int i = 0; i < count; ++i )
	{
		b3ShapeDef def = b3DefaultShapeDef();
		def.isSensor = RandomBelow( r, 8 ) == 0;
		def.baseMaterial.userMaterialId = RandomBelow( r, 100 );
		if ( RandomBelow( r, 3 ) == 0 )
		{
			def.filter.categoryBits = 1 + RandomBelow( r, 3 );
			def.filter.maskBits = 1 + RandomBelow( r, 3 );
		}
		Shape s = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
		if ( s.kind == SPHERE )
		{
			b3CreateSphereShape( body, &def, &s.sphere );
		}
		else if ( s.kind == CAPSULE )
		{
			b3CreateCapsuleShape( body, &def, &s.capsule );
		}
		else
		{
			b3CreateHullShape( body, &def, s.hull );
		}
		FreeShape( &s );
	}
}

static void PutShape( Writer* w, b3ShapeId id )
{
	PutI32( w, "shape", id.index1 );
	PutU32( w, "generation", id.generation );
}

static void PutHit( Writer* w, const char* kind, b3BodyCastResult hit )
{
	Begin( w, kind );
	PutBool( w, "hit", hit.hit );
	PutShape( w, hit.shapeId );
	PutVec3( w, "point", b3ToVec3( hit.point ) );
	PutVec3( w, "normal", hit.normal );
	PutF32( w, "fraction", hit.fraction );
	PutI32( w, "triangle", hit.triangleIndex );
	PutU64( w, "material", hit.userMaterialId );
	PutI32( w, "iterations", hit.iterations );
	End( w );
}

static void PutPlane( Writer* w, const char* kind, b3ShapeId shape, const b3PlaneResult* p )
{
	Begin( w, kind );
	PutShape( w, shape );
	PutVec3( w, "normal", p->plane.normal );
	PutF32( w, "offset", p->plane.offset );
	PutVec3( w, "point", p->point );
	PutI32( w, "triangle", p->triangleIndex );
	PutI32( w, "child", p->childIndex );
	PutI32( w, "material", p->materialIndex );
	End( w );
}

// Near the origin of the query or far from it, and the same for both, so that they meet.
static b3Pos RandomOrigin( Random* r )
{
	switch ( RandomBelow( r, 4 ) )
	{
		case 0:
			return b3Pos_zero;
		case 1:
			return RandomVec3In( r, -10000.0f, 10000.0f );
		default:
			return RandomVec3In( r, -5.0f, 5.0f );
	}
}

static b3WorldTransform RandomPose( Random* r, b3Pos origin )
{
	b3Vec3 offset = RandomVec3In( r, -2.0f, 2.0f );
	b3Quat q = RandomTurn( r );
	return (b3WorldTransform){ b3OffsetPos( origin, offset ), q };
}

void CaseBodyQuery( Writer* w, Random* r )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = (b3BodyType)RandomBelow( r, 3 );
	bodyDef.position = RandomVec3In( r, -2.0f, 2.0f );
	bodyDef.rotation = RandomTurn( r );
	b3BodyId body = b3CreateBody( world, &bodyDef );
	AddShapes( r, body );

	b3Pos origin = RandomOrigin( r );
	b3WorldTransform pose = RandomPose( r, origin );
	b3QueryFilter filter = RandomQueryFilter( r );
	b3Vec3 translation = RandomVec3In( r, -6.0f, 6.0f );
	float most = RandomBelow( r, 4 ) == 0 ? RandomUnit( r ) : 1.0f;

	PutHit( w, "ray", b3Body_CastRay( body, origin, translation, filter, most, pose ) );

	Shape cast = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
	b3ShapeProxy proxy = ShapeAsProxy( &cast );
	bool encroach = RandomBelow( r, 2 ) == 0;
	PutHit( w, "cast", b3Body_CastShape( body, origin, &proxy, translation, filter, most, encroach, pose ) );
	Begin( w, "overlap" );
	PutBool( w, "overlaps", b3Body_OverlapShape( body, origin, &proxy, filter, pose ) );
	End( w );
	FreeShape( &cast );

	b3Capsule mover = RandomCapsule( r );
	b3BodyPlaneResult planes[4];
	int capacity = (int)RandomBelow( r, 5 );
	int count = b3Body_CollideMover( body, planes, capacity, origin, &mover, filter, pose );
	Begin( w, "mover" );
	PutVec3( w, "center1", mover.center1 );
	PutVec3( w, "center2", mover.center2 );
	PutF32( w, "radius", mover.radius );
	PutI32( w, "planes", count );
	End( w );
	for ( int i = 0; i < count; ++i )
	{
		PutPlane( w, "body plane", planes[i].shapeId, &planes[i].result );
	}

	b3WorldTransform pose2 = RandomPose( r, origin );
	b3BodyTOIResult impact = b3Body_TimeOfImpactMover( body, origin, &mover, translation, filter, pose, pose2 );
	Begin( w, "impact" );
	PutShape( w, impact.shapeId );
	PutVec3( w, "point", b3ToVec3( impact.point ) );
	PutVec3( w, "normal", impact.normal );
	PutF32( w, "fraction", impact.fraction );
	End( w );

	b3Vec3 target = RandomVec3In( r, -4.0f, 4.0f );
	b3Vec3 closest;
	float distance = b3Body_GetClosestPoint( body, &closest, target );
	Begin( w, "closest" );
	PutF32( w, "distance", distance );
	PutVec3( w, "point", closest );
	PutVec3( w, "extent from origin", b3Body_GetMaxExtentOrigin( body ) );
	End( w );
	b3DestroyWorld( world );
}

typedef struct Asked
{
	Writer* w;
	// Every shape with an index that is odd, when this is so.
	bool onlyOdd;
	int left;
} Asked;

static bool OnMoverFilter( b3ShapeId shape, void* context )
{
	Asked* a = context;
	Begin( a->w, "asked" );
	PutShape( a->w, shape );
	End( a->w );
	return a->onlyOdd == false || shape.index1 % 2 == 1;
}

static bool OnPlanes( b3ShapeId shape, const b3PlaneResult* planes, int count, void* context )
{
	Asked* a = context;
	for ( int i = 0; i < count; ++i )
	{
		PutPlane( a->w, "world plane", shape, planes + i );
	}
	a->left -= 1;
	return a->left > 0;
}

void CaseMover( Writer* w, Random* r )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	b3Pos origin = RandomOrigin( r );
	int bodies = 1 + (int)RandomBelow( r, 8 );
	for ( int i = 0; i < bodies; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = (b3BodyType)RandomBelow( r, 3 );
		bodyDef.gravityScale = 0.0f;
		b3WorldTransform pose = RandomPose( r, origin );
		bodyDef.position = pose.p;
		bodyDef.rotation = pose.q;
		AddShapes( r, b3CreateBody( world, &bodyDef ) );
	}
	if ( RandomBelow( r, 2 ) == 0 )
	{
		b3World_Step( world, 1.0f / 60.0f, 4 );
	}
	for ( int i = 0; i < 4; ++i )
	{
		b3Capsule mover = RandomCapsule( r );
		if ( RandomBelow( r, 8 ) == 0 )
		{
			mover.radius = 0.0f;
		}
		b3Vec3 translation = RandomVec3In( r, -6.0f, 6.0f );
		b3QueryFilter filter = RandomQueryFilter( r );
		Asked asked = { w, RandomBelow( r, 4 ) == 0, 0 };
		asked.left = 1 + (int)RandomBelow( r, 12 );
		float fraction = b3World_CastMover( world, origin, &mover, translation, filter, OnMoverFilter, &asked );
		Begin( w, "cast mover" );
		PutVec3( w, "translation", translation );
		PutF32( w, "fraction", fraction );
		End( w );
		b3World_CollideMover( world, origin, &mover, filter, OnPlanes, &asked );
	}
	b3DestroyWorld( world );
}
