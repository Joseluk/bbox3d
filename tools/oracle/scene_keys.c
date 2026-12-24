#include "scene.h"

#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#define WORLD( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3WorldDef, FIELD ) }
#define BODY( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3BodyDef, FIELD ) }
#define SHAPE( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3ShapeDef, FIELD ) }

const Key g_worldKeys[] = {
	WORLD( "gravity", 'f', 3, gravity ),
	WORLD( "restitution-threshold", 'f', 1, restitutionThreshold ),
	WORLD( "restitution-iterations", 'i', 1, restitutionIterations ),
	WORLD( "restitution-propagation", 'b', 1, enableRestitutionPropagation ),
	WORLD( "hit-threshold", 'f', 1, hitEventThreshold ),
	WORLD( "contact-hertz", 'f', 1, contactHertz ),
	WORLD( "contact-damping", 'f', 1, contactDampingRatio ),
	WORLD( "contact-speed", 'f', 1, contactSpeed ),
	WORLD( "maximum-speed", 'f', 1, maximumLinearSpeed ),
	WORLD( "isotropic-tolerance", 'f', 1, isotropicInertiaTolerance ),
	WORLD( "sleep", 'b', 1, enableSleep ),
	WORLD( "continuous", 'b', 1, enableContinuous ),
	// Shapes that are static and not, bodies that are static and not, and contacts.
	WORLD( "capacity", 'i', 5, capacity ),
	{ 0 },
};

const Key g_bodyKeys[] = {
	BODY( "type", 'i', 1, type ),
	BODY( "at", 'f', 3, position ),
	BODY( "rotation", 'f', 4, rotation ),
	BODY( "velocity", 'f', 3, linearVelocity ),
	BODY( "spin", 'f', 3, angularVelocity ),
	BODY( "damping", 'f', 1, linearDamping ),
	BODY( "spin-damping", 'f', 1, angularDamping ),
	BODY( "gravity-scale", 'f', 1, gravityScale ),
	BODY( "sleep-threshold", 'f', 1, sleepThreshold ),
	BODY( "safety-factor", 'f', 1, safetyFactor ),
	BODY( "fixed-rotation", 'b', 1, fixedRotation ),
	BODY( "sleep", 'b', 1, enableSleep ),
	BODY( "awake", 'b', 1, isAwake ),
	BODY( "bullet", 'b', 1, isBullet ),
	BODY( "enabled", 'b', 1, isEnabled ),
	BODY( "fast-rotation", 'b', 1, allowFastRotation ),
	BODY( "recycling", 'b', 1, enableContactRecycling ),
	{ 0 },
};

const Key g_shapeKeys[] = {
	SHAPE( "friction", 'f', 1, baseMaterial.friction ),
	SHAPE( "restitution", 'f', 1, baseMaterial.restitution ),
	SHAPE( "rolling", 'f', 1, baseMaterial.rollingResistance ),
	SHAPE( "tangent", 'f', 3, baseMaterial.tangentVelocity ),
	SHAPE( "material", 'q', 1, baseMaterial.userMaterialId ),
	SHAPE( "materials", 'm', 1, materials ),
	SHAPE( "density", 'f', 1, density ),
	SHAPE( "category", 'q', 1, filter.categoryBits ),
	SHAPE( "mask", 'q', 1, filter.maskBits ),
	SHAPE( "group", 'i', 1, filter.groupIndex ),
	SHAPE( "contact-events", 'b', 1, enableContactEvents ),
	SHAPE( "hit-events", 'b', 1, enableHitEvents ),
	SHAPE( "sensor", 'b', 1, isSensor ),
	SHAPE( "sensor-events", 'b', 1, enableSensorEvents ),
	SHAPE( "make-contacts", 'b', 1, invokeContactCreation ),
	SHAPE( "update-mass", 'b', 1, updateBodyMass ),
	SHAPE( "speculative", 'b', 1, enableSpeculativeContact ),
	{ 0 },
};

static size_t SizeOf( char type )
{
	return type == 'q' ? 8 : type == 'b' ? sizeof( bool ) : 4;
}

static void WriteMaterials( FILE* file, const char* name, const b3ShapeDef* def )
{
	if ( def->materialCount == 0 )
	{
		return;
	}
	fprintf( file, " %s %d", name, def->materialCount );
	for ( int i = 0; i < def->materialCount; ++i )
	{
		const b3SurfaceMaterial* m = def->materials + i;
		float f[6] = { m->friction,			 m->restitution,		m->rollingResistance,
					   m->tangentVelocity.x, m->tangentVelocity.y, m->tangentVelocity.z };
		for ( int j = 0; j < 6; ++j )
		{
			uint32_t bits;
			memcpy( &bits, f + j, 4 );
			fprintf( file, " %08" PRIx32, bits );
		}
		fprintf( file, " %" PRIu64, m->userMaterialId );
	}
}

void WriteKeys( FILE* file, const Key* keys, const void* def, const void* defaults )
{
	for ( ; keys->name != NULL; ++keys )
	{
		if ( keys->type == 'm' )
		{
			WriteMaterials( file, keys->name, def );
			continue;
		}
		const uint8_t* at = (const uint8_t*)def + keys->offset;
		size_t size = SizeOf( keys->type );
		if ( memcmp( at, (const uint8_t*)defaults + keys->offset, size * keys->count ) == 0 )
		{
			continue;
		}
		fprintf( file, " %s", keys->name );
		for ( int i = 0; i < keys->count; ++i, at += size )
		{
			if ( keys->type == 'b' )
			{
				fprintf( file, " %d", *(const bool*)at ? 1 : 0 );
			}
			else if ( keys->type == 'q' )
			{
				fprintf( file, " %" PRIu64, *(const uint64_t*)at );
			}
			else
			{
				fprintf( file, keys->type == 'f' ? " %08" PRIx32 : " %" PRId32, *(const uint32_t*)at );
			}
		}
	}
}
