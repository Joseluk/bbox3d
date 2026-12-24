// A height field: all that it is made of, and what is asked of it.
#include "../shapes.h"
#include "../stream.h"
#include "../terrain.h"

#include "math_internal.h"
#include "shape.h"

static void PutField( Writer* w, const b3HeightFieldData* f )
{
	Begin( w, "field" );
	PutU64( w, "hash", f->hash );
	PutI32( w, "bytes", f->byteCount );
	PutAABB( w, "bounds", f->aabb );
	PutF32( w, "lowest", f->minHeight );
	PutF32( w, "highest", f->maxHeight );
	PutF32( w, "height scale", f->heightScale );
	PutVec3( w, "scale", f->scale );
	PutI32( w, "columns", f->columnCount );
	PutI32( w, "rows", f->rowCount );
	PutBool( w, "clockwise", f->clockwise );
	End( w );
	for ( int i = 0; i < f->columnCount * f->rowCount; ++i )
	{
		Begin( w, "height" );
		PutI32( w, "height", b3GetHeightFieldCompressedHeights( f )[i] );
		End( w );
	}
	for ( int i = 0; i < b3GetHeightFieldTriangleCount( f ); ++i )
	{
		int material = b3GetHeightFieldMaterial( f, i );
		Begin( w, "triangle" );
		PutI32( w, "material", material );
		PutI32( w, "flags", b3GetHeightFieldFlags( f )[i] );
		PutI32( w, "convex", b3IsHeightFieldVertexConvex( f, i, 0 ) + 2 * b3IsHeightFieldVertexConvex( f, i, 1 ) +
									 4 * b3IsHeightFieldVertexConvex( f, i, 2 ) );
		End( w );
	}
}

static void PutCast( Writer* w, const char* name, b3CastOutput c )
{
	Begin( w, name );
	PutBool( w, "hit", c.hit );
	PutVec3( w, "normal", c.normal );
	PutVec3( w, "point", c.point );
	PutF32( w, "fraction", c.fraction );
	PutI32( w, "iterations", c.iterations );
	PutI32( w, "triangle", c.triangleIndex );
	PutI32( w, "material", c.materialIndex );
	End( w );
}

static bool PutTriangle( b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangle, void* context )
{
	Writer* w = context;
	Begin( w, "found" );
	PutI32( w, "triangle", triangle );
	PutVec3( w, "a", a );
	PutVec3( w, "b", b );
	PutVec3( w, "c", c );
	End( w );
	return true;
}

// A place in the field or near it, now and then right on a line of the grid.
static b3Vec3 PlaceNear( Random* r, const b3HeightFieldData* f, float beyond )
{
	b3Vec3 center = b3AABB_Center( f->aabb );
	b3Vec3 extents = b3AABB_Extents( f->aabb );
	b3Vec3 p = b3Add( center, b3Mul( extents, RandomVec3In( r, -beyond, beyond ) ) );
	uint32_t line = RandomBelow( r, 6 );
	if ( line == 0 || line == 2 )
	{
		p.x = f->scale.x * (float)RandomBelow( r, (uint32_t)f->columnCount );
	}
	if ( line == 1 || line == 2 )
	{
		p.z = f->scale.z * (float)RandomBelow( r, (uint32_t)f->rowCount );
	}
	return p;
}

void CaseHeightField( Writer* w, Random* r )
{
	b3HeightFieldData* f = RandomField( r );
	PutField( w, f );
	b3Transform place;
	place.p = RandomVec3In( r, -2.0f, 2.0f );
	place.q = RandomTurn( r );
	Begin( w, "bounds" );
	PutAABB( w, "bounds", b3ComputeHeightFieldAABB( f, place ) );
	End( w );

	for ( int i = 0; i < 8; ++i )
	{
		int triangle = (int)RandomBelow( r, (uint32_t)b3GetHeightFieldTriangleCount( f ) );
		int corner = (int)RandomBelow( r, 3 );
		if ( b3GetHeightFieldMaterial( f, triangle ) == B3_HEIGHT_FIELD_HOLE )
		{
			continue;
		}
		b3Triangle t = b3GetHeightFieldTriangle( f, triangle );
		b3Vec3 neighbor = b3Vec3_zero;
		Begin( w, "corner" );
		PutI32( w, "triangle", triangle );
		PutI32( w, "corner", corner );
		PutI32( w, "a", t.i1 );
		PutI32( w, "b", t.i2 );
		PutI32( w, "c", t.i3 );
		PutVec3( w, "vertex", t.vertices[corner] );
		PutBool( w, "has neighbor", b3GetHeightFieldNeighborNormal( f, triangle, corner, &neighbor ) );
		PutVec3( w, "neighbor", neighbor );
		End( w );
		int around[6];
		int vertex = corner == 0 ? t.i1 : corner == 1 ? t.i2 : t.i3;
		int count = b3GetHeightFieldVertexTriangles( f, vertex, around );
		for ( int k = 0; k < count; ++k )
		{
			Begin( w, "around" );
			PutI32( w, "around", around[k] );
			End( w );
		}
	}

	float size = 0.5f + b3Length( b3AABB_Extents( f->aabb ) );
	for ( int i = 0; i < 6; ++i )
	{
		b3Vec3 from = PlaceNear( r, f, 1.2f );
		from = b3MulAdd( from, size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = PlaceNear( r, f, 1.0f );
		b3RayCastInput input = { from, b3MulSV( RandomRange( r, 0.5f, 3.0f ), b3Sub( to, from ) ), 1.0f };
		if ( RandomBelow( r, 4 ) == 0 )
		{
			input.maxFraction = RandomUnit( r );
		}
		switch ( RandomBelow( r, 12 ) )
		{
			case 0:
			case 1:
				input.origin.x = to.x;
				input.origin.z = to.z;
				input.translation.x = 0.0f;
				input.translation.z = 0.0f;
				break;
			case 2:
				input.origin.x = to.x;
				input.translation.x = 0.0f;
				break;
			case 3:
				input.translation = b3MulSV( 1000.0f, input.translation );
				break;
			case 4:
				input.translation = b3Vec3_zero;
				break;
			default:
				break;
		}
		PutCast( w, "ray", b3RayCastHeightField( f, &input ) );
	}
	for ( int i = 0; i < 6; ++i )
	{
		Shape shape = RandomShape( r, (ShapeKind)( i % 3 ) );
		b3ShapeProxy proxy = ShapeAsProxy( &shape );
		b3Vec3 points[B3_MAX_SHAPE_CAST_POINTS];
		b3Vec3 from = PlaceNear( r, f, 1.2f );
		from = b3MulAdd( from, size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = PlaceNear( r, f, 1.0f );
		if ( RandomBelow( r, 5 ) == 0 )
		{
			from.x = to.x;
			from.z = to.z;
		}
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3Add( proxy.points[k], from );
		}
		b3ShapeCastInput input = { { points, proxy.count, proxy.radius }, b3MulSV( RandomRange( r, 0.5f, 2.0f ), b3Sub( to, from ) ), 1.0f, false };
		if ( RandomBelow( r, 4 ) == 0 )
		{
			input.maxFraction = RandomUnit( r );
		}
		input.canEncroach = RandomBelow( r, 2 ) == 0;
		PutCast( w, "cast", b3ShapeCastHeightField( f, &input ) );
		float off = RandomUnit( r );
		b3Vec3 near = b3MulAdd( to, off, RandomVec3In( r, -0.5f, 0.5f ) );
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3TransformPoint( place, b3Add( proxy.points[k], near ) );
		}
		Begin( w, "overlap" );
		PutBool( w, "overlap", b3OverlapHeightField( f, place, &input.proxy ) );
		End( w );
		FreeShape( &shape );
	}
	for ( int i = 0; i < 2; ++i )
	{
		b3Vec3 at = PlaceNear( r, f, 1.0f );
		b3Capsule mover = RandomCapsule( r );
		mover.center1 = b3Add( mover.center1, at );
		mover.center2 = b3Add( mover.center2, at );
		b3PlaneResult planes[64];
		int capacity = i == 0 ? 64 : 1 + (int)RandomBelow( r, 4 );
		int count = b3CollideMoverAndHeightField( planes, capacity, f, &mover );
		for ( int k = 0; k < count; ++k )
		{
			Begin( w, "plane" );
			PutVec3( w, "normal", planes[k].plane.normal );
			PutF32( w, "offset", planes[k].plane.offset );
			PutVec3( w, "point", planes[k].point );
			PutI32( w, "triangle", planes[k].triangleIndex );
			PutI32( w, "material", planes[k].materialIndex );
			End( w );
		}
		b3AABB box;
		box.lowerBound = b3Sub( at, RandomVec3In( r, 0.0f, 0.7f ) );
		box.upperBound = b3Add( at, RandomVec3In( r, 0.0f, 0.7f ) );
		b3QueryHeightField( f, box, PutTriangle, w );
	}
	b3DestroyHeightField( f );
}
