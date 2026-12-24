// A small world where most shapes are sensors, on bodies of every type, and all that changes what a sensor sees: shapes and bodies that
// come and go, that are turned off, teleported or put to sleep, other types, filters and geometries, and bodies fast enough to pass
// through a sensor in one step.
#include "../sensors.h"

#include "../shapes.h"

#define STEPS 12
#define MOST_BODIES 24
#define MOST_SHAPES 64

static b3BodyId s_bodies[MOST_BODIES];
static b3ShapeId s_shapes[MOST_SHAPES];
static int s_bodyCount, s_shapeCount;

static b3Filter RandomFilter( Random* r )
{
	b3Filter filter = b3DefaultFilter();
	uint32_t how = RandomBelow( r, 8 );
	if ( how == 0 )
	{
		filter.categoryBits = 1ull << RandomBelow( r, 2 );
	}
	else if ( how == 1 )
	{
		filter.maskBits = 1ull << RandomBelow( r, 2 );
	}
	else if ( how == 2 )
	{
		filter.groupIndex = (int)RandomBelow( r, 5 ) - 2;
	}
	return filter;
}

static void AddShape( Random* r, b3BodyId body )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.isSensor = RandomBelow( r, 2 ) == 0;
	def.enableSensorEvents = RandomBelow( r, 8 ) != 0;
	def.enableContactEvents = RandomBelow( r, 2 ) == 0;
	def.invokeContactCreation = RandomBelow( r, 2 ) == 0;
	def.filter = RandomFilter( r );
	b3ShapeId id;
	if ( RandomBelow( r, 4 ) == 0 )
	{
		// Thin, so that what is fast passes through.
		b3Transform transform = { b3Vec3_zero, RandomTurn( r ) };
		b3BoxHull wall = b3MakeTransformedBoxHull( 0.02f, 2.0f, 2.0f, transform );
		id = b3CreateHullShape( body, &def, &wall.base );
	}
	else
	{
		Shape s = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
		id = s.kind == SPHERE	 ? b3CreateSphereShape( body, &def, &s.sphere )
			 : s.kind == CAPSULE ? b3CreateCapsuleShape( body, &def, &s.capsule )
								 : b3CreateHullShape( body, &def, s.hull );
		FreeShape( &s );
	}
	s_shapes[s_shapeCount++] = id;
}

static void AddBody( Random* r, b3WorldId world )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = (b3BodyType)RandomBelow( r, 3 );
	def.position = RandomVec3In( r, -3.0f, 3.0f );
	def.rotation = RandomTurn( r );
	if ( def.type != b3_staticBody )
	{
		float speed = RandomBelow( r, 2 ) == 0 ? 3.0f : 150.0f;
		def.linearVelocity = RandomVec3In( r, -speed, speed );
		def.angularVelocity = RandomVec3In( r, -3.0f, 3.0f );
	}
	def.gravityScale = RandomBelow( r, 2 ) == 0 ? 0.0f : 1.0f;
	def.isBullet = RandomBelow( r, 3 ) == 0;
	def.isEnabled = RandomBelow( r, 8 ) != 0;
	def.isAwake = RandomBelow( r, 8 ) != 0;
	b3BodyId id = b3CreateBody( world, &def );
	s_bodies[s_bodyCount++] = id;
	uint32_t count = 1 + RandomBelow( r, 3 );
	for ( uint32_t i = 0; i < count && s_shapeCount < MOST_SHAPES; ++i )
	{
		AddShape( r, id );
	}
}

static void ActOnBody( Random* r, uint32_t what, b3BodyId body )
{
	switch ( what )
	{
		case 0:
			b3DestroyBody( body );
			break;
		case 1:
			b3Body_Disable( body );
			break;
		case 2:
			b3Body_Enable( body );
			break;
		case 3:
		{
			b3Vec3 p = RandomVec3In( r, -3.0f, 3.0f );
			b3Quat q = RandomTurn( r );
			b3Body_SetTransform( body, p, q );
			break;
		}
		case 4:
			b3Body_SetType( body, (b3BodyType)RandomBelow( r, 3 ) );
			break;
		case 5:
			b3Body_SetAwake( body, RandomBelow( r, 2 ) == 0 );
			break;
		case 6:
			if ( s_shapeCount < MOST_SHAPES )
			{
				AddShape( r, body );
			}
			break;
		default:
			b3Body_SetLinearVelocity( body, RandomVec3In( r, -200.0f, 200.0f ) );
			break;
	}
}

static void ActOnShape( Random* r, uint32_t what, b3ShapeId shape )
{
	switch ( what )
	{
		case 0:
			b3DestroyShape( shape, RandomBelow( r, 2 ) == 0 );
			break;
		case 1:
			b3Shape_EnableSensorEvents( shape, RandomBelow( r, 2 ) == 0 );
			break;
		case 2:
		{
			b3Filter filter = RandomFilter( r );
			b3Shape_SetFilter( shape, filter, RandomBelow( r, 2 ) == 0 );
			break;
		}
		default:
		{
			b3Sphere sphere = RandomSphere( r );
			b3Shape_SetSphere( shape, &sphere );
			break;
		}
	}
}

static void Act( Random* r, b3WorldId world )
{
	uint32_t what = RandomBelow( r, 16 );
	if ( what >= 12 )
	{
		if ( s_bodyCount < MOST_BODIES && s_shapeCount < MOST_SHAPES )
		{
			AddBody( r, world );
		}
	}
	else if ( what < 8 )
	{
		b3BodyId body = s_bodies[RandomBelow( r, (uint32_t)s_bodyCount )];
		if ( b3Body_IsValid( body ) )
		{
			ActOnBody( r, what, body );
		}
	}
	else
	{
		b3ShapeId shape = s_shapes[RandomBelow( r, (uint32_t)s_shapeCount )];
		if ( b3Shape_IsValid( shape ) )
		{
			ActOnShape( r, what - 8, shape );
		}
	}
}

void CaseSensors( Writer* w, Random* r )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	s_bodyCount = 0;
	s_shapeCount = 0;
	int count = 3 + (int)RandomBelow( r, 6 );
	for ( int i = 0; i < count; ++i )
	{
		AddBody( r, world );
	}
	for ( int step = 0; step < STEPS; ++step )
	{
		// None in the first ones, so that something is there before it changes.
		uint32_t acts = step < 2 ? 0 : RandomBelow( r, 4 );
		for ( uint32_t i = 0; i < acts; ++i )
		{
			Act( r, world );
		}
		// One without time, now and then.
		b3World_Step( world, RandomBelow( r, 10 ) == 0 ? 0.0f : 1.0f / 60.0f, 4 );
		PutSensors( w, world, s_shapes, s_shapeCount );
		for ( int i = 0; i < s_bodyCount; ++i )
		{
			if ( b3Body_IsValid( s_bodies[i] ) )
			{
				Begin( w, "body" );
				PutTransform( w, "transform", b3Body_GetTransform( s_bodies[i] ) );
				PutF32( w, "mass", b3Body_GetMass( s_bodies[i] ) );
				End( w );
			}
		}
	}
	b3DestroyWorld( world );
}
