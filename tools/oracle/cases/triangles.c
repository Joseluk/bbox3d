// A triangle next to a sphere, a capsule or a hull: their contact points for some steps, with the caches kept.
#include "../shapes.h"
#include "../stream.h"

#include "manifold.h"
#include "math_internal.h"
#include "shape.h"

#include <string.h>

#define CAPACITY 200

static void PutTouch( Writer* w, const b3LocalManifold* m )
{
	Begin( w, "touch" );
	PutI32( w, "points", m->pointCount );
	PutVec3( w, "normal", m->pointCount > 0 ? m->normal : b3Vec3_zero );
	PutI32( w, "feature", m->pointCount > 0 ? (int)m->feature : 0 );
	End( w );
	for ( int i = 0; i < m->pointCount; ++i )
	{
		Begin( w, "point" );
		PutVec3( w, "point", m->points[i].point );
		PutF32( w, "separation", m->points[i].separation );
		PutU32( w, "feature", b3MakeFeatureId( m->points[i].pair ) );
		End( w );
	}
}

static void PutCaches( Writer* w, const b3SATCache* axis, const b3SimplexCache* simplex )
{
	Begin( w, "caches" );
	PutF32( w, "separation", axis->separation );
	PutI32( w, "type", axis->type );
	PutI32( w, "a", axis->indexA );
	PutI32( w, "b", axis->indexB );
	PutI32( w, "hit", axis->hit );
	PutF32( w, "metric", simplex->metric );
	PutI32( w, "count", simplex->count );
	PutI32( w, "first a", simplex->indexA[0] );
	PutI32( w, "first b", simplex->indexB[0] );
	End( w );
}

// Any three points, with sides along the axes, or long and thin.
static void RandomTriangle( Random* r, b3Vec3 t[3] )
{
	float size = RandomRange( r, 0.1f, 4.0f );
	uint32_t how = RandomBelow( r, 4 );
	for ( int i = 0; i < 3; ++i )
	{
		t[i] = b3MulSV( size, RandomVec3In( r, -1.0f, 1.0f ) );
	}
	if ( how < 2 )
	{
		uint32_t axis = RandomBelow( r, 3 );
		b3Vec3 a = { axis == 0 ? size : 0.0f, axis == 1 ? size : 0.0f, axis == 2 ? size : 0.0f };
		b3Vec3 b = { a.z, a.x, a.y };
		t[1] = b3Add( t[0], RandomBelow( r, 2 ) == 0 ? a : b3Neg( a ) );
		t[2] = b3Add( t[0], RandomBelow( r, 2 ) == 0 ? b : b3Neg( b ) );
	}
	else if ( how == 2 )
	{
		t[2] = b3MulAdd( t[1], 0.02f, t[2] );
	}
}

void CaseTriangles( Writer* w, Random* r )
{
	uint32_t draw = RandomBelow( r, 5 );
	ShapeKind kind = draw == 0 ? SPHERE : draw == 1 ? CAPSULE : HULL;
	Shape shape = RandomShape( r, kind );
	b3ShapeProxy proxy = ShapeAsProxy( &shape );
	b3Vec3 t[3];
	RandomTriangle( r, t );

	// The lowest point of the shape along some direction, near the normal, comes to a point of the triangle.
	b3Vec3 up = b3MakeNormalFromPoints( t[0], t[1], t[2] );
	float tilt = RandomBelow( r, 3 ) == 0 ? 0.0f : RandomRange( r, 0.0f, 1.2f );
	b3Vec3 direction = b3Normalize( b3MulAdd( up, tilt, RandomVec3In( r, -1.0f, 1.0f ) ) );
	int lowest = b3GetProxySupport( &proxy, b3Neg( direction ) );
	uint32_t where = RandomBelow( r, 4 );
	float u = where == 0 ? 0.0f : RandomUnit( r );
	float v = where <= 1 ? 0.0f : RandomUnit( r );
	b3Vec3 on = b3Add( t[0], b3Add( b3MulSV( u * ( 1.0f - v ), b3Sub( t[1], t[0] ) ), b3MulSV( v, b3Sub( t[2], t[0] ) ) ) );
	uint32_t depth = RandomBelow( r, 8 );
	float gap = depth == 0 ? 0.0f : depth == 1 ? -RandomRange( r, 0.0f, 0.5f ) : RandomRange( r, -0.03f, 0.03f );
	b3Vec3 to = b3MulSub( proxy.points[lowest], proxy.radius + gap, direction );
	b3Vec3 move = b3Sub( to, on );
	for ( int i = 0; i < 3; ++i )
	{
		t[i] = b3Add( t[i], move );
	}
	bool speculative = RandomBelow( r, 5 ) != 0;
	int capacity = RandomBelow( r, 12 ) == 0 ? (int)RandomBelow( r, 8 ) : CAPACITY;
	Begin( w, "pair" );
	PutI32( w, "kind", (int)kind );
	PutVec3( w, "a", t[0] );
	PutVec3( w, "b", t[1] );
	PutVec3( w, "c", t[2] );
	PutVec3( w, "first", proxy.points[0] );
	PutF32( w, "radius", proxy.radius );
	PutBool( w, "speculative", speculative );
	End( w );

	b3SATCache axis = { 0 };
	b3SimplexCache simplex = { 0 };
	b3LocalManifoldPoint points[CAPACITY];
	b3LocalManifold m = { 0 };
	m.points = points;
	float much = RandomBelow( r, 2 ) == 0 ? 0.002f : 0.02f;
	for ( int step = 0; step < 5; ++step )
	{
		if ( kind == SPHERE )
		{
			b3CollideTriangleAndSphere( &m, capacity, t, &shape.sphere );
		}
		else if ( kind == CAPSULE )
		{
			b3CollideTriangleAndCapsule( &m, capacity, t, &shape.capsule, &simplex );
		}
		else
		{
			b3CollideTriangleAndHull( &m, capacity, t[0], t[1], t[2], shape.hull, &axis, speculative );
		}
		PutTouch( w, &m );
		PutCaches( w, &axis, &simplex );
		if ( step == 0 && kind == HULL )
		{
			for ( int type = b3_manualFaceAxisA; type <= b3_manualEdgePairAxis; ++type )
			{
				b3SATCache cache = { 0 };
				cache.type = (uint8_t)type;
				b3CollideTriangleAndHull( &m, capacity, t[0], t[1], t[2], shape.hull, &cache, speculative );
				PutTouch( w, &m );
				PutCaches( w, &cache, &simplex );
			}
		}
		b3Quat turn = { b3MulSV( much, RandomVec3In( r, -1.0f, 1.0f ) ), 1.0f };
		b3Vec3 shift = b3MulSV( much, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Transform moved = { shift, b3NormalizeQuat( turn ) };
		for ( int i = 0; i < 3; ++i )
		{
			t[i] = b3TransformPoint( moved, t[i] );
		}
	}
	FreeShape( &shape );
}
