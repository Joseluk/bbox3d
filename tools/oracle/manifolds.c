#include "manifolds.h"

#include <stdlib.h>

void PutSurfaceManifold( Writer* w, const b3Manifold* m )
{
	Begin( w, "manifold" );
	PutI32( w, "points", m->pointCount );
	PutVec3( w, "normal", m->normal );
	PutF32( w, "twist impulse", m->twistImpulse );
	PutVec3( w, "friction impulse", m->frictionImpulse );
	PutVec3( w, "rolling impulse", m->rollingImpulse );
	End( w );
	for ( int j = 0; j < m->pointCount; ++j )
	{
		const b3ManifoldPoint* p = m->points + j;
		Begin( w, "manifold point" );
		PutVec3( w, "anchor a", p->anchorA );
		PutVec3( w, "anchor b", p->anchorB );
		PutF32( w, "separation", p->separation );
		PutF32( w, "base separation", p->baseSeparation );
		PutF32( w, "normal impulse", p->normalImpulse );
		PutF32( w, "total normal impulse", p->totalNormalImpulse );
		PutF32( w, "normal velocity", p->normalVelocity );
		PutU32( w, "feature", p->featureId );
		PutI32( w, "triangle", p->triangleIndex );
		PutU32( w, "triangle feature", p->triangleFeature );
		PutU32( w, "mesh flags", p->meshFlags );
		PutBool( w, "persisted", p->persisted );
		End( w );
	}
}

static void PutContact( Writer* w, const b3ContactData* c )
{
	Begin( w, "mesh contact" );
	PutI32( w, "contact", c->contactId.index1 );
	PutU32( w, "contact.generation", c->contactId.generation );
	PutI32( w, "shape a", c->shapeIdA.index1 );
	PutI32( w, "shape b", c->shapeIdB.index1 );
	PutI32( w, "manifolds", c->manifoldCount );
	End( w );
	for ( int i = 0; i < c->manifoldCount; ++i )
	{
		PutSurfaceManifold( w, c->manifolds + i );
	}
}

void PutManifolds( Writer* w, const b3ShapeId* shapes, int count, int step )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( b3Shape_IsValid( shapes[i] ) == false )
		{
			continue;
		}
		b3ShapeType type = b3Shape_GetType( shapes[i] );
		if ( type != b3_meshShape && type != b3_heightShape && type != b3_compoundShape )
		{
			continue;
		}
		int capacity = b3Shape_GetContactCapacity( shapes[i] );
		b3ContactData* contacts = malloc( ( capacity + 1 ) * sizeof( b3ContactData ) );
		int found = b3Shape_GetContactData( shapes[i], contacts, capacity );
		Begin( w, "mesh shape" );
		PutI32( w, "shape", shapes[i].index1 );
		PutI32( w, "contacts", found );
		End( w );
		if ( found <= 64 || step % 10 == 0 )
		{
			for ( int j = 0; j < found; ++j )
			{
				PutContact( w, contacts + j );
			}
		}
		free( contacts );
	}
}
