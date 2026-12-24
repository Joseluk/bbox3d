#include "shapes.h"

#include <stddef.h>

static float Size( Random* r )
{
	return RandomBelow( r, 8 ) == 0 ? RandomRange( r, 0.01f, 0.05f ) : RandomRange( r, 0.1f, 2.0f );
}

static b3HullData* Box( Random* r, b3Transform transform )
{
	float hx = Size( r );
	float hy = Size( r );
	float hz = Size( r );
	b3BoxHull box = b3MakeTransformedBoxHull( hx, hy, hz, transform );
	return b3CloneHull( &box.base );
}

b3HullData* RandomHull( Random* r )
{
	b3HullData* hull = NULL;
	switch ( RandomBelow( r, 9 ) )
	{
		case 0:
		case 1:
			return Box( r, b3Transform_identity );
		case 2:
		{
			b3Transform t;
			t.p = RandomVec3In( r, -1.0f, 1.0f );
			t.q = RandomRotation( r );
			return Box( r, t );
		}
		case 3:
		{
			float height = RandomRange( r, 0.1f, 2.0f );
			float radius = RandomRange( r, 0.1f, 1.0f );
			float offset = RandomRange( r, -1.0f, 1.0f );
			hull = b3CreateCylinder( height, radius, offset, 3 + (int)RandomBelow( r, 14 ) );
			break;
		}
		case 4:
		{
			float height = RandomRange( r, 0.1f, 2.0f );
			float radius1 = RandomRange( r, 0.1f, 1.0f );
			float radius2 = RandomRange( r, 0.1f, 1.0f );
			hull = b3CreateCone( height, radius1, radius2, 4 + (int)RandomBelow( r, 9 ) );
			break;
		}
		case 5:
			hull = RandomBelow( r, 4 ) == 0 ? b3CreateComplexHull( 1.0f ) : b3CreateRock( RandomRange( r, 0.1f, 1.0f ) );
			break;
		default:
		{
			b3Vec3 points[24];
			int count = 4 + (int)RandomBelow( r, 21 );
			for ( int i = 0; i < count; ++i )
			{
				points[i] = RandomVec3In( r, -1.0f, 1.0f );
			}
			hull = b3CreateHull( points, count, 4 + (int)RandomBelow( r, 29 ) );
			break;
		}
	}
	return hull != NULL ? hull : Box( r, b3Transform_identity );
}

b3Capsule RandomCapsule( Random* r )
{
	b3Capsule c;
	c.center1 = RandomVec3In( r, -1.0f, 1.0f );
	c.center2 = RandomVec3In( r, -1.0f, 1.0f );
	switch ( RandomBelow( r, 8 ) )
	{
		case 0:
			// Hardly longer than a sphere.
			c.center2 = b3MulAdd( c.center1, 0.004f, c.center2 );
			break;
		case 1:
		case 2:
			// Along an axis.
			c.center2.x = c.center1.x;
			c.center2.z = c.center1.z;
			break;
		default:
			break;
	}
	c.radius = Size( r );
	return c;
}

b3Sphere RandomSphere( Random* r )
{
	b3Sphere s;
	s.center = RandomBelow( r, 2 ) == 0 ? b3Vec3_zero : RandomVec3In( r, -1.0f, 1.0f );
	s.radius = Size( r );
	return s;
}

Shape RandomShape( Random* r, ShapeKind kind )
{
	Shape s = { .kind = kind };
	switch ( kind )
	{
		case SPHERE:
			s.sphere = RandomSphere( r );
			break;
		case CAPSULE:
			s.capsule = RandomCapsule( r );
			break;
		case HULL:
			s.hull = RandomHull( r );
			break;
	}
	return s;
}

void FreeShape( Shape* shape )
{
	if ( shape->hull != NULL )
	{
		b3DestroyHull( shape->hull );
	}
}

b3ShapeProxy ShapeAsProxy( const Shape* shape )
{
	switch ( shape->kind )
	{
		case SPHERE:
			return (b3ShapeProxy){ &shape->sphere.center, 1, shape->sphere.radius };
		case CAPSULE:
			return (b3ShapeProxy){ &shape->capsule.center1, 2, shape->capsule.radius };
		default:
			return (b3ShapeProxy){ b3GetHullPoints( shape->hull ), shape->hull->vertexCount, 0.0f };
	}
}

b3Quat RandomTurn( Random* r )
{
	switch ( RandomBelow( r, 6 ) )
	{
		case 0:
		case 1:
			return b3Quat_identity;
		case 2:
		{
			// Almost none.
			b3Quat q = { b3MulSV( 0.001f, RandomVec3In( r, -1.0f, 1.0f ) ), 1.0f };
			return b3NormalizeQuat( q );
		}
		case 3:
		{
			// A quarter turn, or half of one.
			float half = RandomBelow( r, 2 ) == 0 ? 0.70710677f : 0.38268343f;
			float rest = half == 0.70710677f ? 0.70710677f : 0.9238795f;
			uint32_t axis = RandomBelow( r, 3 );
			b3Quat q = { { axis == 0 ? half : 0.0f, axis == 1 ? half : 0.0f, axis == 2 ? half : 0.0f }, rest };
			return q;
		}
		default:
			return RandomRotation( r );
	}
}

// How far a shape goes along a direction.
static float Reach( const Shape* shape, b3Quat q, b3Vec3 direction )
{
	b3ShapeProxy proxy = ShapeAsProxy( shape );
	float reach = b3Dot( b3RotateVector( q, proxy.points[0] ), direction );
	for ( int i = 1; i < proxy.count; ++i )
	{
		reach = b3MaxFloat( reach, b3Dot( b3RotateVector( q, proxy.points[i] ), direction ) );
	}
	return reach + proxy.radius;
}

b3Transform RandomPlace( Random* r, const Shape* a, const Shape* b )
{
	b3Transform t;
	t.q = RandomTurn( r );
	b3Vec3 d;
	if ( RandomBelow( r, 2 ) == 0 )
	{
		uint32_t axis = RandomBelow( r, 3 );
		float sign = RandomBelow( r, 2 ) == 0 ? 1.0f : -1.0f;
		d = (b3Vec3){ axis == 0 ? sign : 0.0f, axis == 1 ? sign : 0.0f, axis == 2 ? sign : 0.0f };
	}
	else
	{
		d = b3RotateVector( RandomRotation( r ), b3Vec3_axisX );
	}
	float touching = Reach( a, b3Quat_identity, d ) + Reach( b, t.q, b3Neg( d ) );
	float distance;
	switch ( RandomBelow( r, 8 ) )
	{
		case 0:
			distance = touching;
			break;
		case 1:
			distance = 0.0f;
			break;
		case 2:
			distance = touching * RandomRange( r, 0.0f, 1.2f );
			break;
		case 3:
			distance = touching - RandomRange( r, 0.0f, 0.3f );
			break;
		default:
			// Around where contact points are made.
			distance = touching + RandomRange( r, -0.03f, 0.03f );
			break;
	}
	t.p = b3MulSV( distance, d );
	if ( RandomBelow( r, 2 ) == 0 )
	{
		// Not so well centered.
		t.p = b3MulAdd( t.p, 0.2f, RandomVec3In( r, -1.0f, 1.0f ) );
	}
	return t;
}
