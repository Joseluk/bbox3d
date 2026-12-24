// A compound: all its bytes, and what is asked of it.
#include "../shapes.h"
#include "../stream.h"
#include "../terrain.h"

#include "compound.h"
#include "core.h"
#include "math_internal.h"

static void PutCast( Writer* w, const char* name, b3CastOutput c )
{
	Begin( w, name );
	PutBool( w, "hit", c.hit );
	PutVec3( w, "normal", c.normal );
	PutVec3( w, "point", c.point );
	PutF32( w, "fraction", c.fraction );
	PutI32( w, "iterations", c.iterations );
	PutI32( w, "triangle", c.triangleIndex );
	PutI32( w, "child", c.childIndex );
	PutI32( w, "material", c.materialIndex );
	End( w );
}

static bool PutFound( const b3CompoundData* c, int child, void* context )
{
	(void)c;
	Writer* w = context;
	Begin( w, "found" );
	PutI32( w, "child", child );
	End( w );
	return true;
}

static b3Vec3 PlaceIn( Random* r, const b3CompoundData* c, float beyond )
{
	b3Vec3 p = RandomVec3In( r, -beyond, beyond );
	return b3Add( b3AABB_Center( c->bounds ), b3Mul( b3AABB_Extents( c->bounds ), p ) );
}

void CaseCompound( Writer* w, Random* r )
{
	b3CompoundData* c = RandomCompound( r );
	Begin( w, "compound" );
	PutI32( w, "bytes", c->byteCount );
	PutAABB( w, "bounds", c->bounds );
	PutI32( w, "tree height", c->treeHeight );
	PutI32( w, "nodes", c->nodeCount );
	PutI32( w, "materials", c->materialCount );
	PutI32( w, "capsules", c->capsuleCount );
	PutI32( w, "hulls", c->hullCount );
	PutI32( w, "shared hulls", c->sharedHullCount );
	PutI32( w, "meshes", c->meshCount );
	PutI32( w, "shared meshes", c->sharedMeshCount );
	PutI32( w, "spheres", c->sphereCount );
	End( w );
	const b3TreeNode* nodes = (const b3TreeNode*)( (intptr_t)c + c->nodeOffset );
	for ( int i = 0; i < c->nodeCount; ++i )
	{
		Begin( w, "node" );
		PutAABB( w, "box", nodes[i].aabb );
		End( w );
	}
	int children = c->capsuleCount + c->hullCount + c->meshCount + c->sphereCount;
	for ( int i = 0; i < children; ++i )
	{
		b3ChildShape child = b3GetCompoundChild( c, i );
		Begin( w, "child" );
		PutI32( w, "kind", child.type == b3_capsuleShape ? 0 : child.type == b3_hullShape ? 1 : child.type == b3_meshShape ? 2 : 3 );
		PutTransform( w, "place", child.transform );
		PutI32( w, "material", child.materialIndices[0] );
		End( w );
	}
	Begin( w, "hash" );
	PutU64( w, "hash", b3Hash64NonZero( (const uint8_t*)c, c->byteCount ) );
	End( w );

	b3Transform place;
	place.p = RandomVec3In( r, -2.0f, 2.0f );
	place.q = RandomTurn( r );
	Begin( w, "bounds" );
	PutAABB( w, "bounds", b3ComputeCompoundAABB( c, place ) );
	End( w );

	float size = 0.5f + b3Length( b3AABB_Extents( c->bounds ) );
	for ( int i = 0; i < 8; ++i )
	{
		b3Vec3 from = PlaceIn( r, c, 1.0f );
		from = b3MulAdd( from, size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = PlaceIn( r, c, 1.0f );
		b3RayCastInput input = { from, b3MulSV( RandomRange( r, 0.5f, 3.0f ), b3Sub( to, from ) ), 1.0f };
		if ( RandomBelow( r, 4 ) == 0 )
		{
			input.maxFraction = RandomUnit( r );
		}
		if ( RandomBelow( r, 6 ) == 0 )
		{
			input.translation.x = 0.0f;
			input.translation.z = 0.0f;
		}
		PutCast( w, "ray", b3RayCastCompound( c, &input ) );
	}
	for ( int i = 0; i < 6; ++i )
	{
		Shape shape = RandomShape( r, (ShapeKind)( i % 3 ) );
		b3ShapeProxy proxy = ShapeAsProxy( &shape );
		b3Vec3 points[B3_MAX_SHAPE_CAST_POINTS];
		b3Vec3 from = PlaceIn( r, c, 1.0f );
		from = b3MulAdd( from, size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = PlaceIn( r, c, 1.0f );
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3Add( proxy.points[k], from );
		}
		b3ShapeCastInput input = { { points, proxy.count, proxy.radius }, b3MulSV( RandomRange( r, 0.5f, 2.0f ), b3Sub( to, from ) ), 1.0f, false };
		input.canEncroach = RandomBelow( r, 2 ) == 0;
		PutCast( w, "cast", b3ShapeCastCompound( c, &input ) );
		b3Vec3 near = PlaceIn( r, c, 1.3f );
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3TransformPoint( place, b3Add( proxy.points[k], near ) );
		}
		Begin( w, "overlap" );
		PutBool( w, "overlap", b3OverlapCompound( c, place, &input.proxy ) );
		End( w );
		FreeShape( &shape );
	}
	for ( int i = 0; i < 2; ++i )
	{
		b3Vec3 at = PlaceIn( r, c, 1.0f );
		b3Capsule mover = RandomCapsule( r );
		mover.center1 = b3Add( mover.center1, at );
		mover.center2 = b3Add( mover.center2, at );
		b3PlaneResult planes[64];
		int capacity = i == 0 ? 64 : 1 + (int)RandomBelow( r, 4 );
		int count = b3CollideMoverAndCompound( planes, capacity, c, &mover );
		for ( int k = 0; k < count; ++k )
		{
			Begin( w, "plane" );
			PutVec3( w, "normal", planes[k].plane.normal );
			PutF32( w, "offset", planes[k].plane.offset );
			PutVec3( w, "point", planes[k].point );
			PutI32( w, "triangle", planes[k].triangleIndex );
			PutI32( w, "child", planes[k].childIndex );
			PutI32( w, "material", planes[k].materialIndex );
			End( w );
		}
		b3AABB box;
		box.lowerBound = b3Sub( at, RandomVec3In( r, 0.0f, 1.5f ) );
		box.upperBound = b3Add( at, RandomVec3In( r, 0.0f, 1.5f ) );
		b3QueryCompound( c, box, PutFound, w );
	}
	b3DestroyCompound( c );
}
