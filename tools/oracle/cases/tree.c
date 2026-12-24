// The dynamic tree: proxies made, moved and destroyed in any order, with rebuilds and queries between. After each change the whole tree is hashed.
#include "../random.h"
#include "../stream.h"

#include "dynamic_tree.h"
#include "math_internal.h"

#include <string.h>

#define MAX_PROXIES 200

static uint64_t Add( uint64_t hash, uint32_t word )
{
	return ( hash ^ word ) * 0x100000001B3ull;
}

static uint64_t AddFloat( uint64_t hash, float f )
{
	uint32_t bits;
	memcpy( &bits, &f, 4 );
	return Add( hash, bits );
}

static void PutTree( Writer* w, const b3DynamicTree* tree )
{
	uint64_t hash = 0xCBF29CE484222325ull;
	for ( int i = 0; i < tree->nodeEnd; ++i )
	{
		const b3TreeNode* n = tree->nodes + i;
		hash = AddFloat( hash, n->aabb.lowerBound.x );
		hash = AddFloat( hash, n->aabb.lowerBound.y );
		hash = AddFloat( hash, n->aabb.lowerBound.z );
		hash = AddFloat( hash, n->aabb.upperBound.x );
		hash = AddFloat( hash, n->aabb.upperBound.y );
		hash = AddFloat( hash, n->aabb.upperBound.z );
		hash = Add( hash, n->flagIndex );
		hash = Add( hash, (uint32_t)n->height );
	}
	Begin( w, "tree" );
	PutI32( w, "proxies", b3DynamicTree_GetProxyCount( tree ) );
	PutI32( w, "node end", tree->nodeEnd );
	PutI32( w, "height", b3DynamicTree_GetHeight( tree ) );
	PutF32( w, "area ratio", b3DynamicTree_GetAreaRatio( tree ) );
	PutAABB( w, "root", b3DynamicTree_GetRootBounds( tree ) );
	PutBool( w, "needs rebuild", b3NeedsRebuild( tree ) );
	PutU64( w, "nodes", hash );
	End( w );
}

// Half of the times on a grid, where costs are often alike.
static b3AABB Box( Random* r, bool grid )
{
	b3Vec3 p = RandomVec3In( r, -10.0f, 10.0f );
	b3Vec3 h = RandomVec3In( r, 0.05f, 1.5f );
	if ( grid )
	{
		p = (b3Vec3){ (float)(int)p.x, (float)(int)p.y, (float)(int)p.z };
		h = (b3Vec3){ 0.5f, 0.5f, 0.5f };
	}
	return (b3AABB){ b3Sub( p, h ), b3Add( p, h ) };
}

typedef struct Found
{
	const b3DynamicTree* tree;
	uint64_t hash;
	int count, limit;
	b3Vec3 point;
} Found;

static void Note( Found* f, int proxy, uint64_t data )
{
	f->hash = Add( Add( f->hash, (uint32_t)proxy ), (uint32_t)( data >> 32 ) + (uint32_t)data );
	f->count += 1;
}

static bool OnQuery( int proxy, uint64_t data, void* context )
{
	Found* f = context;
	Note( f, proxy, data );
	return f->count < f->limit;
}

static float Answer( Found* f, int proxy, uint64_t data, float maxFraction )
{
	Note( f, proxy, data );
	f->hash = AddFloat( f->hash, maxFraction );
	if ( f->count == f->limit )
	{
		return 0.0f;
	}
	switch ( ( proxy + f->count ) % 5 )
	{
		case 0:
			return -1.0f;
		case 1:
			return 0.8f * maxFraction;
		case 2:
			return 0.95f * maxFraction;
		case 3:
			return 2.0f;
		default:
			return maxFraction;
	}
}

static float OnRay( const b3RayCastInput* input, int proxy, uint64_t data, void* context )
{
	return Answer( context, proxy, data, input->maxFraction );
}

static float OnBox( const b3BoxCastInput* input, int proxy, uint64_t data, void* context )
{
	return Answer( context, proxy, data, input->maxFraction );
}

static float OnClosest( float least, int proxy, uint64_t data, void* context )
{
	Found* f = context;
	Note( f, proxy, data );
	f->hash = AddFloat( f->hash, least );
	b3Vec3 d = b3Sub( f->point, b3ClosestPointToAABB( f->point, b3DynamicTree_GetAABB( f->tree, proxy ) ) );
	return b3Dot( d, d ) + 0.5f * (float)( proxy % 3 );
}

static void PutFound( Writer* w, const char* kind, const Found* f, b3TreeStats stats, float least )
{
	Begin( w, kind );
	PutI32( w, "count", f->count );
	PutU64( w, "found", f->hash );
	PutI32( w, "node visits", stats.nodeVisits );
	PutI32( w, "leaf visits", stats.leafVisits );
	PutF32( w, "least", least );
	End( w );
}

static void Query( Writer* w, Random* r, const b3DynamicTree* tree, bool grid )
{
	uint64_t mask = RandomBelow( r, 2 ) == 0 ? ~0ull : 1ull << RandomBelow( r, 4 );
	bool all = RandomBelow( r, 4 ) == 0;
	int limit = RandomBelow( r, 4 ) == 0 ? 3 : 1000000;
	Found f = { tree, 0, 0, limit, b3Vec3_zero };
	b3AABB box = Box( r, grid );
	PutFound( w, "query", &f, b3DynamicTree_Query( tree, b3AABB_Inflate( box, 2.0f ), mask, all, OnQuery, &f ), 0.0f );

	f = (Found){ tree, 0, 0, limit, b3Vec3_zero };
	b3RayCastInput ray;
	ray.origin = RandomVec3In( r, -15.0f, 15.0f );
	ray.translation = RandomVec3In( r, -30.0f, 30.0f );
	if ( RandomBelow( r, 4 ) == 0 )
	{
		// Along an axis.
		ray.origin = b3AABB_Center( box );
		ray.translation.x = 0.0f;
		ray.translation.y = 0.0f;
	}
	ray.maxFraction = 1.0f;
	b3TreeStats stats = b3DynamicTree_RayCast( tree, &ray, mask, all, OnRay, &f );
	PutFound( w, "ray", &f, stats, 0.0f );

	f = (Found){ tree, 0, 0, limit, b3Vec3_zero };
	b3BoxCastInput cast = { box, ray.translation, 1.0f };
	stats = b3DynamicTree_BoxCast( tree, &cast, mask, all, OnBox, &f );
	PutFound( w, "box cast", &f, stats, 0.0f );

	f = (Found){ tree, 0, 0, limit, ray.origin };
	float least = RandomBelow( r, 2 ) == 0 ? FLT_MAX : 9.0f;
	stats = b3DynamicTree_QueryClosest( tree, ray.origin, mask, all, OnClosest, &f, &least );
	PutFound( w, "closest", &f, stats, least );
}

void CaseTree( Writer* w, Random* r )
{
	b3DynamicTree tree = b3DynamicTree_Create( (int)RandomBelow( r, 40 ) );
	int proxies[MAX_PROXIES];
	int count = 0;
	bool grid = RandomBelow( r, 2 ) == 0;
	int steps = 20 + (int)RandomBelow( r, 180 );
	for ( int step = 0; step < steps; ++step )
	{
		uint32_t what = RandomBelow( r, 16 );
		if ( count == 0 || ( what < 7 && count < MAX_PROXIES ) )
		{
			b3AABB box = Box( r, grid );
			uint64_t bits = RandomBelow( r, 16 );
			uint64_t data = RandomU64( r );
			int proxy = b3CreateTreeProxyInternal( &tree, box, bits, data, RandomBelow( r, 2 ) == 0 );
			proxies[count++] = proxy;
			Begin( w, "made" );
			PutI32( w, "proxy", proxy );
			End( w );
		}
		else if ( what < 9 )
		{
			uint32_t i = RandomBelow( r, (uint32_t)count );
			b3DynamicTree_DestroyProxy( &tree, proxies[i] );
			proxies[i] = proxies[--count];
		}
		else if ( what < 11 )
		{
			uint32_t i = RandomBelow( r, (uint32_t)count );
			b3AABB box = Box( r, grid );
			b3DynamicTree_MoveProxyInternal( &tree, proxies[i], box, RandomBelow( r, 2 ) == 0 );
		}
		else if ( what == 11 )
		{
			uint32_t i = RandomBelow( r, (uint32_t)count );
			b3AABB box = b3AABB_Union( b3DynamicTree_GetAABB( &tree, proxies[i] ), Box( r, grid ) );
			b3DynamicTree_EnlargeProxy( &tree, proxies[i], box );
		}
		else if ( what == 12 )
		{
			// As a step of the world does.
			for ( int k = 0; k < 5; ++k )
			{
				uint32_t i = RandomBelow( r, (uint32_t)count );
				b3DynamicTree_MarkProxyMoved( &tree, proxies[i], Box( r, grid ) );
			}
			b3DynamicTree_Refit( &tree );
		}
		else if ( what == 13 )
		{
			int moved[MAX_PROXIES];
			int movedCount = b3DynamicTree_GatherMovedProxies( &tree, moved );
			uint64_t hash = 0;
			for ( int i = 0; i < movedCount; ++i )
			{
				hash = Add( hash, (uint32_t)moved[i] );
			}
			bool full = RandomBelow( r, 4 ) == 0;
			int sorted = b3DynamicTree_Rebuild( &tree, full );
			Begin( w, "rebuilt" );
			PutI32( w, "moved", movedCount );
			PutU64( w, "which", hash );
			PutI32( w, "sorted", sorted );
			End( w );
		}
		else if ( what == 14 )
		{
			if ( RandomBelow( r, 2 ) == 0 )
			{
				b3DynamicTree_ClearMoved( &tree );
			}
			else
			{
				b3DynamicTree_MarkProxyMovedSerial( &tree, proxies[RandomBelow( r, (uint32_t)count )] );
			}
		}
		else
		{
			Query( w, r, &tree, grid );
		}
		PutTree( w, &tree );
	}
	Query( w, r, &tree, grid );
	b3DynamicTree_Destroy( &tree );
}
