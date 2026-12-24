// Hulls of awkward clouds of points, hulls made from hulls, boxes, and what is asked of one shape alone.
#include "../shapes.h"
#include "../stream.h"

#include "hull.h"
#include "math_internal.h"
#include "shape.h"

static void PutHull( Writer* w, const char* kind, const b3HullData* hull )
{
	static const b3HullData none = { 0 };
	const b3HullData* h = hull != NULL ? hull : &none;
	Begin( w, kind );
	PutBool( w, "made", hull != NULL );
	PutI32( w, "vertices", h->vertexCount );
	PutI32( w, "half edges", h->edgeCount );
	PutI32( w, "faces", h->faceCount );
	PutAABB( w, "aabb", h->aabb );
	PutF32( w, "area", h->surfaceArea );
	PutF32( w, "volume", h->volume );
	PutF32( w, "inner radius", h->innerRadius );
	PutVec3( w, "center", h->center );
	PutMatrix3( w, "inertia", h->centralInertia );
	// Of every byte of it.
	PutU64( w, "hash", h->hash );
	End( w );
}

// A hull with too many edges is told about, and that is no news here.
static void Quiet( const char* message )
{
	(void)message;
}

static int Cloud( Random* r, b3Vec3* points )
{
	int count = 4 + (int)RandomBelow( r, 61 );
	uint32_t how = RandomBelow( r, 8 );
	float scale = RandomBelow( r, 2 ) == 0 ? 1.0f : RandomRange( r, 0.01f, 100.0f );
	for ( int i = 0; i < count; ++i )
	{
		b3Vec3 p = RandomVec3In( r, -1.0f, 1.0f );
		switch ( how )
		{
			case 0:
				// On a sphere.
				p = b3Normalize( p );
				break;
			case 1:
			case 2:
				// On a grid, where many are on one plane, on one line or in one place, and there almost.
				p.x = (float)(int)( 2.5f * p.x );
				p.y = (float)(int)( 2.5f * p.y );
				p.z = (float)(int)( 2.5f * p.z );
				if ( how == 2 )
				{
					p = b3MulAdd( p, 1.0e-6f, RandomVec3In( r, -1.0f, 1.0f ) );
				}
				break;
			case 3:
				// Thin.
				p.y *= 0.004f;
				break;
			case 4:
				// Far away.
				p.x += 1000.0f;
				break;
			case 5:
				// On a cylinder, with its rings on two planes.
				p.y = p.y < 0.0f ? -1.0f : 1.0f;
				p = b3Add( b3Normalize( (b3Vec3){ p.x, 0.0f, p.z } ), (b3Vec3){ 0.0f, p.y, 0.0f } );
				break;
			default:
				break;
		}
		points[i] = b3MulSV( scale, p );
	}
	return count;
}

void CaseHull( Writer* w, Random* r )
{
	b3SetLogFcn( Quiet );
	b3Vec3 points[64];
	int count = Cloud( r, points );
	int limit = 4 + (int)RandomBelow( r, 61 );
	b3HullData* hull = b3CreateHull( points, count, limit );
	Begin( w, "cloud" );
	PutI32( w, "count", count );
	PutI32( w, "limit", limit );
	PutVec3( w, "first", points[0] );
	PutVec3( w, "last", points[count - 1] );
	End( w );
	PutHull( w, "hull", hull );

	b3Transform t;
	t.p = RandomVec3In( r, -10.0f, 10.0f );
	t.q = RandomTurn( r );
	b3Vec3 scale = RandomVec3In( r, -2.0f, 2.0f );
	b3Vec3 d = RandomBelow( r, 2 ) == 0 ? RandomVec3In( r, -1.0f, 1.0f ) : b3Vec3_axisX;
	if ( hull != NULL )
	{
		b3HullData* other = b3CloneAndTransformHull( hull, t, scale );
		PutHull( w, "transformed", other );
		if ( other != NULL )
		{
			b3DestroyHull( other );
		}
		int b3FindHullSupportVertex( const b3HullData* hull, b3Vec3 direction );
		int b3FindHullSupportFace( const b3HullData* hull, b3Vec3 direction );
		Begin( w, "support" );
		PutI32( w, "vertex", b3FindHullSupportVertex( hull, d ) );
		PutI32( w, "face", b3FindHullSupportFace( hull, d ) );
		PutF32( w, "shown", b3ComputeHullProjectedArea( hull, d ) );
		b3ShapeExtent extent = b3ComputeHullExtent( hull, d );
		PutF32( w, "min extent", extent.minExtent );
		PutVec3( w, "max extent", extent.maxExtent );
		End( w );
		b3DestroyHull( hull );
	}

	b3Vec3 half = RandomVec3In( r, 0.0f, 1.0f );
	b3BoxHull box = b3MakeTransformedBoxHull( half.x, half.y, half.z, t );
	PutHull( w, "box", &box.base );
	box = b3MakeScaledBoxHull( half, t, scale );
	PutHull( w, "scaled box", &box.base );
}

static void PutMass( Writer* w, b3MassData m )
{
	Begin( w, "mass" );
	PutF32( w, "mass", m.mass );
	PutVec3( w, "center", m.center );
	PutMatrix3( w, "inertia", m.inertia );
	End( w );
}

static void PutCast( Writer* w, const char* kind, b3CastOutput c )
{
	Begin( w, kind );
	PutBool( w, "hit", c.hit );
	PutVec3( w, "normal", c.normal );
	PutVec3( w, "point", c.point );
	PutF32( w, "fraction", c.fraction );
	PutI32( w, "iterations", c.iterations );
	PutI32( w, "triangle", c.triangleIndex );
	End( w );
}

static void PutMover( Writer* w, int count, b3PlaneResult p )
{
	Begin( w, "mover" );
	PutI32( w, "planes", count );
	PutVec3( w, "normal", count > 0 ? p.plane.normal : b3Vec3_zero );
	PutF32( w, "offset", count > 0 ? p.plane.offset : 0.0f );
	PutVec3( w, "point", count > 0 ? p.point : b3Vec3_zero );
	End( w );
}

// A ray from somewhere around the shape to near one of its points, or along an axis, or none at all.
static b3RayCastInput Ray( Random* r, const Shape* shape )
{
	b3ShapeProxy proxy = ShapeAsProxy( shape );
	b3Vec3 corner = proxy.points[RandomBelow( r, (uint32_t)proxy.count )];
	b3Vec3 target = b3MulAdd( corner, 0.5f, RandomVec3In( r, -1.0f, 1.0f ) );
	b3RayCastInput input;
	input.origin = RandomVec3In( r, -3.0f, 3.0f );
	switch ( RandomBelow( r, 8 ) )
	{
		case 0:
			input.translation = b3Vec3_zero;
			break;
		case 1:
			input.translation = (b3Vec3){ 0.0f, RandomRange( r, -5.0f, 5.0f ), 0.0f };
			break;
		case 2:
			// Aimed so that it goes along the shape.
			input.translation = b3MulSV( 2.0f, b3Sub( proxy.points[proxy.count - 1], proxy.points[0] ) );
			break;
		default:
			input.translation = b3MulSV( RandomRange( r, 0.5f, 3.0f ), b3Sub( target, input.origin ) );
			break;
	}
	input.maxFraction = RandomBelow( r, 4 ) == 0 ? RandomUnit( r ) : 1.0f;
	return input;
}

void CaseShape( Writer* w, Random* r )
{
	b3Transform xf1, xf2;
	xf1.p = RandomVec3In( r, -10.0f, 10.0f );
	xf1.q = RandomTurn( r );
	xf2.p = RandomVec3In( r, -10.0f, 10.0f );
	xf2.q = RandomTurn( r );
	float density = RandomRange( r, 0.1f, 10.0f );
	b3Capsule mover = RandomCapsule( r );
	for ( ShapeKind kind = SPHERE; kind <= HULL; ++kind )
	{
		Shape shape = RandomShape( r, kind );
		b3RayCastInput ray = Ray( r, &shape );
		b3AABB box, swept;
		b3CastOutput cast;
		b3PlaneResult plane = { 0 };
		int planes;
		switch ( kind )
		{
			case SPHERE:
				PutMass( w, b3ComputeSphereMass( &shape.sphere, density ) );
				box = b3ComputeSphereAABB( &shape.sphere, xf1 );
				swept = b3ComputeSweptSphereAABB( &shape.sphere, xf1, xf2 );
				cast = b3RayCastSphere( &shape.sphere, &ray );
				planes = b3CollideMoverAndSphere( &plane, &shape.sphere, &mover );
				PutCast( w, "hollow", b3RayCastHollowSphere( &shape.sphere, &ray ) );
				break;
			case CAPSULE:
				PutMass( w, b3ComputeCapsuleMass( &shape.capsule, density ) );
				box = b3ComputeCapsuleAABB( &shape.capsule, xf1 );
				swept = b3ComputeSweptCapsuleAABB( &shape.capsule, xf1, xf2 );
				cast = b3RayCastCapsule( &shape.capsule, &ray );
				planes = b3CollideMoverAndCapsule( &plane, &shape.capsule, &mover );
				break;
			default:
				PutMass( w, b3ComputeHullMass( shape.hull, density ) );
				box = b3ComputeHullAABB( shape.hull, xf1 );
				swept = b3ComputeSweptHullAABB( shape.hull, xf1, xf2 );
				cast = b3RayCastHull( shape.hull, &ray );
				planes = b3CollideMoverAndHull( &plane, shape.hull, &mover );
				break;
		}
		Begin( w, "bounds" );
		PutAABB( w, "box", box );
		PutAABB( w, "swept", swept );
		End( w );
		Begin( w, "ray" );
		PutVec3( w, "origin", ray.origin );
		PutVec3( w, "translation", ray.translation );
		PutF32( w, "max fraction", ray.maxFraction );
		End( w );
		PutCast( w, "cast", cast );
		PutMover( w, planes, plane );
		FreeShape( &shape );
	}
}
