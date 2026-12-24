// A mesh: all that it is made of, and what is asked of it.
#include "../meshes.h"
#include "../shapes.h"
#include "../stream.h"

#include "math_internal.h"
#include "shape.h"

static void PutMesh( Writer* w, const b3MeshData* m )
{
	Begin( w, "mesh" );
	PutU64( w, "hash", m->hash );
	PutI32( w, "bytes", m->byteCount );
	PutAABB( w, "bounds", m->bounds );
	PutF32( w, "area", m->surfaceArea );
	PutI32( w, "tree height", m->treeHeight );
	PutI32( w, "height", b3GetHeight( m ) );
	PutI32( w, "degenerate", m->degenerateCount );
	PutI32( w, "nodes", m->nodeCount );
	PutI32( w, "vertices", m->vertexCount );
	PutI32( w, "triangles", m->triangleCount );
	PutI32( w, "materials", m->materialCount );
	End( w );
	const b3MeshNode* nodes = b3GetMeshNodes( m );
	for ( int i = 0; i < m->nodeCount; ++i )
	{
		bool leaf = nodes[i].data.asLeaf.type == 3;
		Begin( w, "node" );
		PutVec3( w, "lower", nodes[i].lowerBound );
		PutVec3( w, "upper", nodes[i].upperBound );
		PutU32( w, "axis", nodes[i].data.asNode.axis );
		PutU32( w, "count", nodes[i].data.asNode.childOffset );
		PutU32( w, "first", leaf ? nodes[i].triangleOffset : 0 );
		End( w );
	}
	for ( int i = 0; i < m->vertexCount; ++i )
	{
		Begin( w, "vertex" );
		PutVec3( w, "vertex", b3GetMeshVertices( m )[i] );
		End( w );
	}
	const int8_t* angles = b3GetMeshEdgeAngles( m );
	for ( int i = 0; i < m->triangleCount; ++i )
	{
		b3MeshTriangle t = b3GetMeshTriangles( m )[i];
		Begin( w, "triangle" );
		PutI32( w, "a", t.index1 );
		PutI32( w, "b", t.index2 );
		PutI32( w, "c", t.index3 );
		PutI32( w, "material", b3GetMeshMaterialIndices( m )[i] );
		PutI32( w, "flags", b3GetMeshFlags( m )[i] );
		PutI32( w, "angle 1", angles == NULL ? 0 : angles[3 * i] );
		PutI32( w, "angle 2", angles == NULL ? 0 : angles[3 * i + 1] );
		PutI32( w, "angle 3", angles == NULL ? 0 : angles[3 * i + 2] );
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

void CaseMesh( Writer* w, Random* r )
{
	b3MeshData* data = RandomMesh( r );
	Begin( w, "made" );
	PutBool( w, "made", data != NULL );
	End( w );
	if ( data == NULL )
	{
		return;
	}
	PutMesh( w, data );
	b3Mesh mesh = { data, RandomScale( r ) };
	b3Transform place;
	place.p = RandomVec3In( r, -2.0f, 2.0f );
	place.q = RandomTurn( r );
	b3AABB bounds = b3ComputeMeshAABB( data, b3Transform_identity, mesh.scale );
	Begin( w, "bounds" );
	PutVec3( w, "scale", mesh.scale );
	PutAABB( w, "bounds", b3ComputeMeshAABB( data, place, mesh.scale ) );
	End( w );

	for ( int i = 0; i < 6; ++i )
	{
		int triangle = (int)RandomBelow( r, (uint32_t)data->triangleCount );
		int corner = (int)RandomBelow( r, 3 );
		b3Triangle t = b3GetMeshTriangle( &mesh, triangle );
		b3Vec3 up = b3MakeNormalFromPoints( t.vertices[0], t.vertices[1], t.vertices[2] );
		float tilt = RandomRange( r, 0.0f, 1.5f );
		b3Vec3 normal = b3Normalize( b3MulAdd( up, tilt, RandomVec3In( r, -1.0f, 1.0f ) ) );
		b3Vec3 neighbor = b3Vec3_zero;
		Begin( w, "corner" );
		PutI32( w, "triangle", triangle );
		PutI32( w, "corner", corner );
		PutVec3( w, "vertex", t.vertices[corner] );
		PutBool( w, "has neighbor", b3GetMeshNeighborNormal( &mesh, triangle, corner, &neighbor ) );
		PutVec3( w, "neighbor", neighbor );
		PutI32( w, "flag", b3GetMeshVertexFlag( &mesh, triangle, corner ) );
		PutVec3( w, "normal", normal );
		PutBool( w, "in ring", b3IsInMeshVertexRing( &mesh, triangle, corner, normal, 0.0175f ) );
		End( w );
	}

	b3Vec3 center = b3AABB_Center( bounds );
	b3Vec3 extents = b3AABB_Extents( bounds );
	float size = 0.5f + b3Length( extents );
	for ( int i = 0; i < 4; ++i )
	{
		// From outside to somewhere near the mesh, and further.
		b3Vec3 from = b3MulAdd( center, 1.5f * size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = b3Add( center, b3Mul( extents, RandomVec3In( r, -1.0f, 1.0f ) ) );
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
		PutCast( w, "ray", b3RayCastMesh( &mesh, &input ) );
	}
	for ( int i = 0; i < 3; ++i )
	{
		Shape shape = RandomShape( r, (ShapeKind)i );
		b3ShapeProxy proxy = ShapeAsProxy( &shape );
		b3Vec3 points[B3_MAX_SHAPE_CAST_POINTS];
		b3Vec3 from = b3MulAdd( center, 1.5f * size, RandomVec3In( r, -1.0f, 1.0f ) );
		b3Vec3 to = b3Add( center, b3Mul( extents, RandomVec3In( r, -1.0f, 1.0f ) ) );
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3Add( proxy.points[k], from );
		}
		b3ShapeCastInput input = { { points, proxy.count, proxy.radius }, b3MulSV( RandomRange( r, 0.5f, 2.0f ), b3Sub( to, from ) ), 1.0f, false };
		input.canEncroach = RandomBelow( r, 2 ) == 0;
		PutCast( w, "cast", b3ShapeCastMesh( &mesh, &input ) );
		float off = RandomUnit( r );
		b3Vec3 near = b3MulAdd( to, off, RandomVec3In( r, -0.5f, 0.5f ) );
		for ( int k = 0; k < proxy.count; ++k )
		{
			points[k] = b3TransformPoint( place, b3Add( proxy.points[k], near ) );
		}
		Begin( w, "overlap" );
		PutBool( w, "overlap", b3OverlapMesh( &mesh, place, &input.proxy ) );
		End( w );
		FreeShape( &shape );
	}
	{
		b3Vec3 at = b3Add( center, b3Mul( extents, RandomVec3In( r, -1.0f, 1.0f ) ) );
		b3Capsule mover = RandomCapsule( r );
		mover.center1 = b3Add( mover.center1, at );
		mover.center2 = b3Add( mover.center2, at );
		b3PlaneResult planes[8];
		int count = b3CollideMoverAndMesh( planes, 8, &mesh, &mover );
		for ( int i = 0; i < count; ++i )
		{
			Begin( w, "plane" );
			PutVec3( w, "normal", planes[i].plane.normal );
			PutF32( w, "offset", planes[i].plane.offset );
			PutVec3( w, "point", planes[i].point );
			PutI32( w, "triangle", planes[i].triangleIndex );
			PutI32( w, "material", planes[i].materialIndex );
			End( w );
		}
		b3AABB box;
		box.lowerBound = b3Sub( at, RandomVec3In( r, 0.0f, 0.7f ) );
		box.upperBound = b3Add( at, RandomVec3In( r, 0.0f, 0.7f ) );
		b3QueryMesh( &mesh, box, PutTriangle, w );
	}
	b3DestroyMesh( data );
}
