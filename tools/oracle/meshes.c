#include "meshes.h"

#include <string.h>

static MeshSource s_source;

static void AddVertex( MeshSource* s, b3Vec3 v )
{
	s->vertices[s->def.vertexCount++] = v;
}

static void AddTriangle( MeshSource* s, int a, int b, int c )
{
	int32_t* at = s->indices + 3 * s->def.triangleCount++;
	at[0] = a;
	at[1] = b;
	at[2] = c;
}

// Uneven ground. Some of its triangles are missing, face down, or have vertices of their own that are not quite where the others are.
static void MakeGround( MeshSource* s, Random* r )
{
	int nx = 1 + (int)RandomBelow( r, 7 );
	int nz = 1 + (int)RandomBelow( r, 7 );
	float cell = RandomRange( r, 0.2f, 1.0f );
	float height = RandomBelow( r, 4 ) == 0 ? 0.0f : RandomRange( r, 0.0f, 0.6f );
	uint32_t missing = RandomBelow( r, 3 ) == 0 ? 10 : 0;
	uint32_t turned = RandomBelow( r, 4 ) == 0 ? 10 : 0;
	bool apart = RandomBelow( r, 4 ) == 0;
	for ( int i = 0; i <= nx; ++i )
	{
		for ( int j = 0; j <= nz; ++j )
		{
			float y = RandomRange( r, -height, height );
			AddVertex( s, (b3Vec3){ cell * ( (float)i - 0.5f * (float)nx ), y, cell * ( (float)j - 0.5f * (float)nz ) } );
		}
	}
	for ( int i = 0; i < nx; ++i )
	{
		for ( int j = 0; j < nz; ++j )
		{
			int a = i * ( nz + 1 ) + j;
			int b = a + 1;
			int c = b + nz + 1;
			int d = a + nz + 1;
			int corners[6] = { a, b, c, c, d, a };
			if ( RandomBelow( r, 2 ) == 0 )
			{
				int others[6] = { a, b, d, b, c, d };
				memcpy( corners, others, sizeof( corners ) );
			}
			for ( int k = 0; k < 6; k += 3 )
			{
				if ( RandomBelow( r, 100 ) < missing )
				{
					continue;
				}
				int t[3] = { corners[k], corners[k + 1], corners[k + 2] };
				if ( RandomBelow( r, 100 ) < turned )
				{
					int swap = t[1];
					t[1] = t[2];
					t[2] = swap;
				}
				if ( apart )
				{
					for ( int m = 0; m < 3; ++m )
					{
						b3Vec3 near = b3MulAdd( s->vertices[t[m]], 0.001f, RandomVec3In( r, -1.0f, 1.0f ) );
						t[m] = s->def.vertexCount;
						AddVertex( s, near );
					}
				}
				AddTriangle( s, t[0], t[1], t[2] );
			}
		}
	}
	if ( apart )
	{
		s->def.weldVertices = RandomBelow( r, 4 ) != 0;
		s->def.weldTolerance = RandomRange( r, 0.0005f, 0.01f );
	}
}

// Two planes, one of them turned about the edge that they share, in strips.
static void MakeFold( MeshSource* s, Random* r )
{
	int strips = 1 + (int)RandomBelow( r, 6 );
	float angle = RandomBelow( r, 6 ) == 0 ? 0.0f : RandomRange( r, -3.0f, 3.0f );
	float width = RandomRange( r, 0.05f, 2.0f );
	float length = RandomRange( r, 0.2f, 3.0f );
	b3CosSin cs = b3ComputeCosSin( angle );
	for ( int i = 0; i <= strips; ++i )
	{
		float z = length * ( (float)i / (float)strips - 0.5f );
		AddVertex( s, (b3Vec3){ -width, 0.0f, z } );
		AddVertex( s, (b3Vec3){ 0.0f, 0.0f, z } );
		AddVertex( s, (b3Vec3){ width * cs.cosine, width * cs.sine, z } );
	}
	for ( int i = 0; i < strips; ++i )
	{
		for ( int j = 0; j < 2; ++j )
		{
			int a = 3 * i + j;
			AddTriangle( s, a, a + 3, a + 1 );
			AddTriangle( s, a + 1, a + 3, a + 4 );
		}
	}
}

// Long thin triangles around one vertex, and some with no area at all.
static void MakeFan( MeshSource* s, Random* r )
{
	int count = 2 + (int)RandomBelow( r, 20 );
	float width = RandomRange( r, 0.001f, 0.1f );
	AddVertex( s, RandomVec3In( r, -0.2f, 0.2f ) );
	for ( int i = 0; i <= count; ++i )
	{
		float x = RandomRange( r, 1.0f, 3.0f );
		float y = RandomRange( r, -0.05f, 0.05f );
		AddVertex( s, (b3Vec3){ x, y, -width * (float)i } );
	}
	for ( int i = 1; i <= count; ++i )
	{
		AddTriangle( s, 0, i, i + 1 );
	}
}

static void MakeSoup( MeshSource* s, Random* r )
{
	int vertices = 3 + (int)RandomBelow( r, 20 );
	int triangles = 1 + (int)RandomBelow( r, 40 );
	for ( int i = 0; i < vertices; ++i )
	{
		AddVertex( s, RandomVec3In( r, -1.5f, 1.5f ) );
	}
	for ( int i = 0; i < triangles; ++i )
	{
		int a = (int)RandomBelow( r, (uint32_t)vertices );
		int b = (int)RandomBelow( r, (uint32_t)vertices );
		int c = (int)RandomBelow( r, (uint32_t)vertices );
		AddTriangle( s, a, b, c );
	}
	s->def.weldVertices = RandomBelow( r, 2 ) == 0;
	s->def.weldTolerance = RandomRange( r, 0.0f, 0.4f );
}

b3MeshData* RandomMesh( Random* r )
{
	uint32_t kind = RandomBelow( r, 12 );
	bool identify = RandomBelow( r, 8 ) != 0;
	b3Vec3 center = RandomBelow( r, 2 ) == 0 ? b3Vec3_zero : RandomVec3In( r, -1.0f, 1.0f );
	b3Vec3 extent = RandomVec3In( r, 0.05f, 2.0f );
	switch ( kind )
	{
		case 0:
		{
			int nx = 1 + (int)RandomBelow( r, 9 );
			int nz = 1 + (int)RandomBelow( r, 9 );
			float cell = RandomRange( r, 0.1f, 1.5f );
			return b3CreateGridMesh( nx, nz, cell, (int)RandomBelow( r, 4 ), identify );
		}
		case 1:
		{
			int nx = 1 + (int)RandomBelow( r, 9 );
			int nz = 1 + (int)RandomBelow( r, 9 );
			float cell = RandomRange( r, 0.1f, 1.0f );
			float amplitude = RandomRange( r, 0.0f, 1.0f );
			float rows = RandomRange( r, 0.0f, 0.6f );
			return b3CreateWaveMesh( nx, nz, cell, amplitude, rows, RandomRange( r, 0.0f, 0.6f ) );
		}
		case 2:
		{
			int radial = 3 + (int)RandomBelow( r, 8 );
			int tubular = 3 + (int)RandomBelow( r, 8 );
			float radius = RandomRange( r, 0.5f, 2.0f );
			return b3CreateTorusMesh( radial, tubular, radius, RandomRange( r, 0.05f, 0.6f ) );
		}
		case 3:
			return b3CreateBoxMesh( center, extent, identify );
		case 4:
			return b3CreateHollowBoxMesh( center, extent );
		case 5:
			return b3CreatePlatformMesh( center, extent.x, extent.y, extent.z );
		default:
			break;
	}

	MeshSource* s = &s_source;
	s->def = (b3MeshDef){ 0 };
	s->def.vertices = s->vertices;
	s->def.indices = s->indices;
	s->def.identifyEdges = identify;
	if ( kind < 9 )
	{
		MakeGround( s, r );
	}
	else if ( kind == 9 )
	{
		MakeFold( s, r );
	}
	else if ( kind == 10 )
	{
		MakeFan( s, r );
	}
	else
	{
		MakeSoup( s, r );
	}
	s->def.useMedianSplit = RandomBelow( r, 2 ) == 0;
	s->def.clockWiseWinding = RandomBelow( r, 6 ) == 0;
	uint32_t materials = RandomBelow( r, 5 );
	if ( materials > 0 )
	{
		for ( int i = 0; i < s->def.triangleCount; ++i )
		{
			s->materials[i] = (uint8_t)RandomBelow( r, materials );
		}
		s->def.materialIndices = s->materials;
	}
	return b3CreateMesh( &s->def, NULL, 0 );
}

b3Vec3 RandomScale( Random* r )
{
	b3Vec3 scale = b3Vec3_one;
	uint32_t how = RandomBelow( r, 8 );
	if ( how >= 3 && how < 5 )
	{
		float s = RandomRange( r, 0.2f, 3.0f );
		scale = (b3Vec3){ s, s, s };
	}
	else if ( how >= 5 )
	{
		scale = RandomVec3In( r, 0.2f, 3.0f );
	}
	if ( RandomBelow( r, 3 ) == 0 )
	{
		uint32_t mirrored = RandomBelow( r, 8 );
		scale.x = mirrored & 1 ? -scale.x : scale.x;
		scale.y = mirrored & 2 ? -scale.y : scale.y;
		scale.z = mirrored & 4 ? -scale.z : scale.z;
	}
	return b3SafeScale( scale );
}
