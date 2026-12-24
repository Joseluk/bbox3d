// Scenes with joints, and joints for the random worlds.
#include "record.h"
#include "scenes.h"

#include "../joints.h"

#include "human.h"

#include "box3d/collision.h"

#include <float.h>
#include <string.h>

static bool Chance( Random* r, uint32_t one, uint32_t of )
{
	return RandomBelow( r, of ) < one;
}

b3JointId AddAnyJoint( b3WorldId world, Random* r, b3BodyId a, b3BodyId b )
{
	JointDefs def;
	b3JointType kind = (b3JointType)RandomBelow( r, 13 );
	RandomJoint( r, kind, a, b, true, &def );
	return RecordJoint( world, kind, &def );
}

// One frame, a flag, and so on: what any joint has, and now and then what only its kind does.
void ChangeAnyJoint( b3JointId joint, Random* r )
{
	float f[8] = { RandomRange( r, 0.0f, 10.0f ), RandomRange( r, 0.0f, 3.0f ) };
	uint32_t what = RandomBelow( r, 12 );
	if ( what < 2 )
	{
		b3Transform frame = RandomJointFrame( r );
		memcpy( f, &frame, sizeof( frame ) );
		SetJoint( joint, what == 0 ? "frame-a" : "frame-b", f );
		return;
	}
	if ( what < 6 )
	{
		static const char* const names[] = { "tuning", "force-threshold", "torque-threshold", "wake" };
		f[0] = what == 2 ? 10.0f * f[0] : 100.0f * f[0];
		SetJoint( joint, names[what - 2], f );
		return;
	}
	if ( what < 8 )
	{
		f[0] = Chance( r, 1, 2 ) ? 1.0f : 0.0f;
		SetJoint( joint, "collide", f );
		return;
	}
	switch ( b3Joint_GetType( joint ) )
	{
		case b3_revoluteJoint:
			SetJoint( joint, "revolute-speed", f );
			break;
		case b3_sphericalJoint:
			f[2] = -f[0];
			SetJoint( joint, "spherical-velocity", f );
			break;
		case b3_parallelJoint:
			SetJoint( joint, "parallel-hertz", f );
			break;
		case b3_distanceJoint:
			f[0] *= 0.2f;
			SetJoint( joint, "distance-length", f );
			break;
		case b3_motorJoint:
			f[0] *= -0.1f;
			SetJoint( joint, "motor-velocity", f );
			break;
		case b3_prismaticJoint:
			f[0] = 1.0f - f[1];
			SetJoint( joint, "prismatic-speed", f );
			break;
		case b3_weldJoint:
			SetJoint( joint, "weld-hertz", f );
			break;
		case b3_wheelJoint:
			f[0] = 0.5f * f[1] - 0.7f;
			SetJoint( joint, "wheel-angle", f );
			break;
		case b3_moverJoint:
			f[0] *= -0.2f;
			SetJoint( joint, "mover-velocity", f );
			break;
		case b3_pogoJoint:
			f[0] *= 0.1f;
			SetJoint( joint, "pogo-length", f );
			break;
		case b3_motionLockJoint:
			f[0] = f[1] < 1.5f ? 1.0f : 0.0f;
			SetJoint( joint, "lock-y", f );
			break;
		case b3_tireJoint:
		{
			b3Vec3 at = RandomVec3In( r, -0.5f, 0.5f );
			b3Vec3 normal = b3RotateVector( RandomRotation( r ), b3Vec3_axisY );
			memcpy( f, &at, sizeof( at ) );
			memcpy( f + 3, &normal, sizeof( normal ) );
			SetJoint( joint, "tire-contact", f );
			break;
		}
		default:
			break;
	}
}

// Whether a world runs away: some bodies go faster than Box3D lets any go for long, and soon their numbers are none. That is where a
// scene of random joints ends.
bool RunsAway( b3WorldId world )
{
	b3BodyEvents events = b3World_GetBodyEvents( world );
	for ( int i = 0; i < events.moveCount; ++i )
	{
		b3Vec3 v = b3Body_GetLinearVelocity( events.moveEvents[i].bodyId );
		b3Vec3 w = b3Body_GetAngularVelocity( events.moveEvents[i].bodyId );
		if ( b3LengthSquared( v ) > 2.5e5f || b3LengthSquared( w ) > 6.0e4f )
		{
			return true;
		}
	}
	return false;
}

// Bodies of all shapes on a floor, in chains and trees of joints of any kind, now and then with two between the same bodies.
void CreateContraptions( b3WorldId world, Random* r )
{
	enum { COUNT = 24 };
	b3BodyId bodies[COUNT];
	bodies[0] = AddGround( world, 20.0f );
	b3ShapeDef shape = b3DefaultShapeDef();
	for ( int i = 1; i < COUNT; ++i )
	{
		b3BodyDef def = b3DefaultBodyDef();
		def.type = Chance( r, 1, 12 ) ? b3_kinematicBody : b3_dynamicBody;
		def.position = RandomVec3In( r, -3.0f, 3.0f );
		def.position.y = RandomRange( r, 1.0f, 8.0f );
		def.rotation = RandomRotation( r );
		if ( def.type == b3_kinematicBody )
		{
			def.angularVelocity = RandomVec3In( r, -1.0f, 1.0f );
		}
		bodies[i] = b3CreateBody( world, &def );
		shape.density = RandomRange( r, 500.0f, 1500.0f );
		AddAnyShape( bodies[i], r, &shape, RandomRange( r, 0.2f, 0.4f ) );
		// Each four are a chain, or a tree, that hangs from the first body or falls.
		int start = ( i - 1 ) / 4 * 4;
		if ( i - 1 == start && Chance( r, 1, 2 ) )
		{
			continue;
		}
		int other = i - 1 == start ? 0 : start + 1 + (int)RandomBelow( r, (uint32_t)( i - 1 - start ) );
		bool first = Chance( r, 1, 2 );
		AddAnyJoint( world, r, first ? bodies[i] : bodies[other], first ? bodies[other] : bodies[i] );
		if ( Chance( r, 1, 12 ) )
		{
			AddAnyJoint( world, r, bodies[other], bodies[i] );
		}
	}
}

// A body with more joints than there are colors.
void CreateJointFan( b3WorldId world, Random* r )
{
	AddGround( world, 20.0f );
	b3BodyDef def = b3DefaultBodyDef();
	def.type = b3_dynamicBody;
	def.position = (b3Pos){ 0.0f, 6.0f, 0.0f };
	b3BodyId hub = b3CreateBody( world, &def );
	b3ShapeDef shape = b3DefaultShapeDef();
	b3Sphere sphere = { b3Vec3_zero, 1.0f };
	b3CreateSphereShape( hub, &shape, &sphere );
	for ( int i = 0; i < 40; ++i )
	{
		def.position = RandomVec3In( r, -4.0f, 4.0f );
		def.position.y += 6.0f;
		b3BodyId body = b3CreateBody( world, &def );
		AddAnyShape( body, r, &shape, 0.2f );
		AddAnyJoint( world, r, hub, body );
	}
}

// As the `rain` of Box3D's benchmarks, on boxes in place of its meshes.
#ifdef SCENES_LARGE
#define RAGDOLL_GRID 10
#define RAGDOLL_GROUP 3
#define RAGDOLL_DELAY 0x2F
#else
#define RAGDOLL_GRID 2
#define RAGDOLL_GROUP 2
#define RAGDOLL_DELAY 0x3F
#endif

static Human s_humans[RAGDOLL_GRID][RAGDOLL_GRID][RAGDOLL_GROUP];
static int s_column;

void CreateRagdollRain( b3WorldId world, Random* r )
{
	(void)r;
	memset( s_humans, 0, sizeof( s_humans ) );
	s_column = 0;
	b3BodyId ground = AddGround( world, 5.0f * RAGDOLL_GRID );
	b3ShapeDef shape = b3DefaultShapeDef();
	for ( int i = 0; i < RAGDOLL_GRID; ++i )
	{
		for ( int j = 0; j < RAGDOLL_GRID; ++j )
		{
			// Something to fall over.
			b3Vec3 at = { 6.0f * ( (float)i + 0.5f - 0.5f * RAGDOLL_GRID ), 1.5f, 6.0f * ( (float)j + 0.5f - 0.5f * RAGDOLL_GRID ) };
			b3BoxHull box = b3MakeTransformedBoxHull( 1.0f, 0.2f, 0.6f, (b3Transform){ at, b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 0.4f ) } );
			b3CreateHullShape( ground, &shape, &box.base );
		}
	}
}

void StepRagdollRain( b3WorldId world, Random* r, int step )
{
	(void)r;
	if ( ( step & RAGDOLL_DELAY ) != 0 )
	{
		return;
	}
	int column = s_column % RAGDOLL_GRID;
	for ( int row = 0; row < RAGDOLL_GRID; ++row )
	{
		b3Pos at = { 6.0f * ( (float)column + 0.5f - 0.5f * RAGDOLL_GRID ), 4.0f, 6.0f * ( (float)row + 0.5f - 0.5f * RAGDOLL_GRID ) };
		for ( int i = 0; i < RAGDOLL_GROUP; ++i )
		{
			Human* human = &s_humans[row][column][i];
			if ( s_column >= RAGDOLL_GRID )
			{
				DestroyHuman( human );
			}
			CreateHuman( human, world, at, 5.0f, 1.0f, 0.7f, row * RAGDOLL_GRID + column, NULL, false );
			at.x += 0.75f;
		}
	}
	s_column += 1;
}

// As the `spinner` of Box3D's benchmarks, with a ring of boxes for its mesh.
void CreateBoxSpinner( b3WorldId world, Random* r )
{
	(void)r;
	const float radius = 6.0f, depth = 1.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.1f;
	for ( int i = 0; i < 24; ++i )
	{
		b3Quat q = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 2.0f * B3_PI * (float)i / 24.0f );
		b3Vec3 at = b3RotateVector( q, (b3Vec3){ radius + 0.5f, 0.0f, 0.0f } );
		at.y += radius;
		b3BoxHull box = b3MakeTransformedBoxHull( 0.5f, 1.0f, depth, (b3Transform){ at, q } );
		b3CreateHullShape( ground, &shapeDef, &box.base );
	}
	for ( int i = 0; i < 2; ++i )
	{
		b3BoxHull wall = b3MakeOffsetBoxHull( radius, radius, 0.5f, (b3Vec3){ 0.0f, radius, i == 0 ? -depth - 0.6f : depth + 0.6f } );
		b3CreateHullShape( ground, &shapeDef, &wall.base );
	}

	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 0.0f, 0.5f * radius, 0.0f };
	bodyDef.enableSleep = false;
	b3BodyId paddle = b3CreateBody( world, &bodyDef );
	b3BoxHull box = b3MakeBoxHull( 0.2f, 0.5f * radius, depth );
	shapeDef.baseMaterial.friction = 0.0f;
	b3CreateHullShape( paddle, &shapeDef, &box.base );
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = paddle;
	jointDef.base.localFrameA.p = bodyDef.position;
	jointDef.enableMotor = true;
	jointDef.motorSpeed = 8.0f;
	jointDef.maxMotorTorque = FLT_MAX;
	b3CreateRevoluteJoint( world, &jointDef );

	b3Sphere sphere = { b3Vec3_zero, 0.2f };
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	shapeDef.baseMaterial.friction = 0.1f;
	shapeDef.baseMaterial.restitution = 0.1f;
	shapeDef.density = 0.25f;
	for ( int i = 0; i < 300; ++i )
	{
		bodyDef.position = (b3Pos){ -3.5f + 0.55f * (float)( i % 12 ), 2.0f + 0.55f * (float)( i / 36 ), -0.55f + 0.55f * (float)( i / 12 % 3 ) };
		b3BodyId body = b3CreateBody( world, &bodyDef );
		b3CreateSphereShape( body, &shapeDef, &sphere );
	}
}
