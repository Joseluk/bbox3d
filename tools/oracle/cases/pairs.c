// Two shapes: how far apart they are, casts of one at the other, when they meet, and their contact points for some steps with the caches kept.
#include "../shapes.h"
#include "../stream.h"

#include "manifold.h"
#include "math_internal.h"
#include "shape.h"

#include <string.h>

static void PutDistance( Writer* w, b3DistanceOutput d, const b3SimplexCache* cache )
{
	Begin( w, "distance" );
	PutF32( w, "distance", d.distance );
	PutVec3( w, "on a", d.pointA );
	PutVec3( w, "on b", d.pointB );
	PutVec3( w, "normal", d.normal );
	PutI32( w, "iterations", d.iterations );
	PutF32( w, "metric", cache->metric );
	PutI32( w, "count", cache->count );
	uint32_t a = 0, b = 0;
	for ( int i = 0; i < 4; ++i )
	{
		a = a << 8 | cache->indexA[i];
		b = b << 8 | cache->indexB[i];
	}
	PutU32( w, "cached a", a );
	PutU32( w, "cached b", b );
	End( w );
}

static void PutHit( Writer* w, b3CastOutput c )
{
	Begin( w, "cast" );
	PutBool( w, "hit", c.hit );
	PutVec3( w, "normal", c.normal );
	PutVec3( w, "point", c.point );
	PutF32( w, "fraction", c.fraction );
	PutI32( w, "iterations", c.iterations );
	PutI32( w, "triangle", c.triangleIndex );
	End( w );
}

static void PutImpact( Writer* w, b3TOIOutput t )
{
	Begin( w, "impact" );
	PutI32( w, "state", (int)t.state );
	PutF32( w, "fraction", t.fraction );
	PutF32( w, "distance", t.distance );
	PutVec3( w, "point", t.point );
	PutVec3( w, "normal", t.normal );
	PutI32( w, "distance iterations", t.distanceIterations );
	PutI32( w, "push backs", t.pushBackIterations );
	PutI32( w, "roots", t.rootIterations );
	End( w );
}

static void PutManifold( Writer* w, const b3LocalManifold* m )
{
	Begin( w, "manifold" );
	PutI32( w, "points", m->pointCount );
	PutVec3( w, "normal", m->pointCount > 0 ? m->normal : b3Vec3_zero );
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

static void PutSimplexCache( Writer* w, const b3SimplexCache* c )
{
	Begin( w, "simplex cache" );
	PutF32( w, "metric", c->metric );
	PutI32( w, "count", c->count );
	PutI32( w, "a", c->indexA[0] );
	PutI32( w, "b", c->indexB[0] );
	End( w );
}

static void PutAxisCache( Writer* w, const b3SATCache* c )
{
	Begin( w, "axis cache" );
	PutF32( w, "separation", c->separation );
	PutI32( w, "type", c->type );
	PutI32( w, "a", c->indexA );
	PutI32( w, "b", c->indexB );
	PutI32( w, "hit", c->hit );
	End( w );
}

static void PutAxis( Writer* w, const b3AxisQuery* q )
{
	const b3SeparatingAxis* axes[3] = { &q->faceA, &q->faceB, &q->edge };
	static const char* names[3] = { "face a", "face b", "edge" };
	for ( int i = 0; i < 3; ++i )
	{
		Begin( w, names[i] );
		PutVec3( w, "normal", axes[i]->normal );
		PutF32( w, "separation", axes[i]->separation );
		PutI32( w, "a", axes[i]->indexA );
		PutI32( w, "b", axes[i]->indexB );
		PutI32( w, "stopped by", (int)q->separatedFeature );
		End( w );
	}
}

// A little further on.
static b3Transform Move( Random* r, b3Transform t, float much )
{
	b3Quat turn = { b3MulSV( much, RandomVec3In( r, -1.0f, 1.0f ) ), 1.0f };
	b3Transform moved;
	moved.p = b3MulAdd( t.p, much, RandomVec3In( r, -1.0f, 1.0f ) );
	moved.q = b3NormalizeQuat( b3MulQuat( b3NormalizeQuat( turn ), t.q ) );
	return moved;
}

static void Pair( Writer* w, Random* r, ShapeKind kindA, ShapeKind kindB )
{
	Shape a = RandomShape( r, kindA );
	Shape b = RandomShape( r, kindB );
	b3Transform place = RandomPlace( r, &a, &b );
	b3ShapeProxy proxyA = ShapeAsProxy( &a );
	b3ShapeProxy proxyB = ShapeAsProxy( &b );
	Begin( w, "pair" );
	PutI32( w, "points a", proxyA.count );
	PutVec3( w, "first a", proxyA.points[0] );
	PutF32( w, "radius a", proxyA.radius );
	PutI32( w, "points b", proxyB.count );
	PutVec3( w, "first b", proxyB.points[0] );
	PutF32( w, "radius b", proxyB.radius );
	PutTransform( w, "place", place );
	End( w );

	{
		b3DistanceInput input = { proxyA, proxyB, place, RandomBelow( r, 2 ) == 0 };
		b3SimplexCache cache = { 0 };
		b3DistanceOutput d = b3ShapeDistance( &input, &cache, NULL, 0 );
		PutDistance( w, d, &cache );
		input.transform = Move( r, place, 0.05f );
		d = b3ShapeDistance( &input, &cache, NULL, 0 );
		PutDistance( w, d, &cache );
	}
	{
		// Each draw on its own: C does not say which argument comes first.
		float reach = RandomRange( r, 1.0f, 3.0f );
		b3Vec3 away = b3MulSV( reach, RandomVec3In( r, -1.0f, 1.0f ) );
		bool close = RandomBelow( r, 3 ) == 0;
		b3Transform from = place;
		from.p = close ? place.p : b3Add( place.p, away );
		b3Vec3 translation = b3MulSV( RandomRange( r, -2.0f, 0.5f ), away );
		float maxFraction = RandomBelow( r, 4 ) == 0 ? RandomUnit( r ) : 1.0f;
		bool encroach = RandomBelow( r, 2 ) == 0;
		b3ShapeCastPairInput input = { proxyA, proxyB, from, translation, maxFraction, encroach };
		PutHit( w, b3ShapeCast( &input ) );
	}
	{
		b3TOIInput input;
		input.proxyA = proxyA;
		input.proxyB = proxyB;
		b3Vec3 origin = RandomVec3In( r, -20.0f, 20.0f );
		input.sweepA.localCenter = b3MulSV( 0.2f, RandomVec3In( r, -1.0f, 1.0f ) );
		input.sweepA.c1 = b3Add( origin, input.sweepA.localCenter );
		input.sweepA.c2 = b3MulAdd( input.sweepA.c1, 0.5f, RandomVec3In( r, -1.0f, 1.0f ) );
		input.sweepA.q1 = b3Quat_identity;
		input.sweepA.q2 = Move( r, b3Transform_identity, 0.3f ).q;
		b3Transform end = Move( r, place, 0.3f );
		input.sweepB.localCenter = b3MulSV( 0.2f, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 middle = b3Add( origin, b3RotateVector( end.q, input.sweepB.localCenter ) );
		// It ends near where it touches, or goes through.
		input.sweepB.c1 = b3Add( middle, b3MulSV( RandomRange( r, 1.0f, 4.0f ), place.p ) );
		input.sweepB.c2 = b3Add( middle, b3MulSV( RandomRange( r, -1.0f, 1.1f ), place.p ) );
		input.sweepB.q1 = place.q;
		input.sweepB.q2 = end.q;
		input.maxFraction = RandomBelow( r, 4 ) == 0 ? RandomUnit( r ) : 1.0f;
		PutImpact( w, b3TimeOfImpact( &input ) );
	}
	{
		bool overlap = kindA == SPHERE	  ? b3OverlapSphere( &a.sphere, place, &proxyB )
					   : kindA == CAPSULE ? b3OverlapCapsule( &a.capsule, place, &proxyB )
										  : b3OverlapHull( a.hull, place, &proxyB );
		Begin( w, "overlap" );
		PutBool( w, "overlap", overlap );
		End( w );
		b3ShapeCastInput input = { proxyB, RandomVec3In( r, -4.0f, 4.0f ), 1.0f, false };
		PutHit( w, kindA == SPHERE	   ? b3ShapeCastSphere( &a.sphere, &input )
				   : kindA == CAPSULE ? b3ShapeCastCapsule( &a.capsule, &input )
									  : b3ShapeCastHull( a.hull, &input ) );
	}

	b3SimplexCache simplexCache = { 0 };
	b3SATCache axisCache = { 0 };
	float much = RandomBelow( r, 2 ) == 0 ? 0.002f : 0.02f;
	for ( int step = 0; step < 4; ++step )
	{
		b3LocalManifoldPoint points[4];
		memset( points, 0, sizeof( points ) );
		b3LocalManifold m = { 0 };
		m.points = points;
		if ( kindA == SPHERE )
		{
			b3CollideSpheres( &m, 4, &a.sphere, &b.sphere, place );
		}
		else if ( kindA == CAPSULE && kindB == SPHERE )
		{
			b3CollideCapsuleAndSphere( &m, 4, &a.capsule, &b.sphere, place );
		}
		else if ( kindA == CAPSULE )
		{
			b3CollideCapsules( &m, 4, &a.capsule, &b.capsule, place );
		}
		else if ( kindB == SPHERE )
		{
			b3CollideHullAndSphere( &m, 4, a.hull, &b.sphere, place, &simplexCache );
		}
		else if ( kindB == CAPSULE )
		{
			b3CollideHullAndCapsule( &m, 4, a.hull, &b.capsule, place, &simplexCache );
		}
		else
		{
			b3CollideHulls( &m, 4, a.hull, b.hull, place, &axisCache );
		}
		PutManifold( w, &m );
		PutSimplexCache( w, &simplexCache );
		PutAxisCache( w, &axisCache );
		if ( step == 0 && kindA == HULL && kindB == HULL )
		{
			b3AxisQuery q = b3ComputeSeparatingAxis( a.hull, b.hull, place, false );
			PutAxis( w, &q );
			q = b3ComputeSeparatingAxis( a.hull, b.hull, place, true );
			PutAxis( w, &q );
			for ( int type = b3_manualFaceAxisA; type <= b3_manualEdgePairAxis; ++type )
			{
				b3SATCache cache = { 0 };
				cache.type = (uint8_t)type;
				m.pointCount = 0;
				b3CollideHulls( &m, 4, a.hull, b.hull, place, &cache );
				PutManifold( w, &m );
				PutAxisCache( w, &cache );
			}
		}
		place = Move( r, place, much );
	}
	FreeShape( &a );
	FreeShape( &b );
}

// Impacts that are hard to find: very fast, with a center of mass far away, or spinning past each other. Some of them fail, in both ways there are.
void CaseImpact( Writer* w, Random* r )
{
	ShapeKind kindA = (ShapeKind)RandomBelow( r, 3 );
	ShapeKind kindB = (ShapeKind)RandomBelow( r, 3 );
	Shape a = RandomShape( r, kindA );
	Shape b = RandomShape( r, kindB );
	b3Transform place = RandomPlace( r, &a, &b );
	uint32_t how = RandomBelow( r, 3 );
	float far = how == 2 ? 1.0f : RandomRange( r, how == 0 ? 1.0f : 50000.0f, 100000.0f );
	b3Vec3 direction = b3Normalize( place.p );

	b3TOIInput input;
	input.proxyA = ShapeAsProxy( &a );
	input.proxyB = ShapeAsProxy( &b );
	input.sweepA = (b3Sweep){ b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity };
	input.sweepB.localCenter = b3Vec3_zero;
	input.sweepB.q1 = place.q;
	input.sweepB.q2 = place.q;
	b3Vec3 start = place.p;
	b3Vec3 end = place.p;
	if ( how == 0 )
	{
		// From far away, and through.
		start = b3MulAdd( place.p, far, direction );
		end = b3MulAdd( place.p, -far * RandomUnit( r ), direction );
	}
	else if ( how == 1 )
	{
		// A little nearer, seen from a center that is far away.
		b3Vec3 center = b3MulSV( far, RandomVec3In( r, -1.0f, 1.0f ) );
		input.sweepA.localCenter = center;
		input.sweepA.c1 = center;
		input.sweepA.c2 = center;
		start = b3MulAdd( place.p, RandomRange( r, 0.0f, 0.02f ), direction );
		end = b3MulAdd( place.p, RandomRange( r, -0.5f, 0.01f ), direction );
	}
	else
	{
		start = b3MulAdd( place.p, RandomRange( r, 0.0f, 1.0f ), direction );
		input.sweepB.q2 = RandomRotation( r );
		input.sweepA.q2 = RandomRotation( r );
	}
	input.sweepB.c1 = start;
	input.sweepB.c2 = end;
	input.maxFraction = 1.0f;
	Begin( w, "sweep" );
	PutU32( w, "how", how );
	PutVec3( w, "center", input.sweepA.localCenter );
	PutVec3( w, "c1", input.sweepB.c1 );
	PutVec3( w, "c2", input.sweepB.c2 );
	End( w );
	PutImpact( w, b3TimeOfImpact( &input ) );
	FreeShape( &a );
	FreeShape( &b );
}

void CaseSpheres( Writer* w, Random* r )
{
	Pair( w, r, SPHERE, SPHERE );
}

void CaseCapsuleSphere( Writer* w, Random* r )
{
	Pair( w, r, CAPSULE, SPHERE );
}

void CaseCapsules( Writer* w, Random* r )
{
	Pair( w, r, CAPSULE, CAPSULE );
}

void CaseHullSphere( Writer* w, Random* r )
{
	Pair( w, r, HULL, SPHERE );
}

void CaseHullCapsule( Writer* w, Random* r )
{
	Pair( w, r, HULL, CAPSULE );
}

void CaseHulls( Writer* w, Random* r )
{
	Pair( w, r, HULL, HULL );
}
