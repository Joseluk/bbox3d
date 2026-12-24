// Scenes with joints, and joints for the random worlds.
#include "record.h"
#include "scenes.h"

#include "human.h"

#include "box3d/collision.h"

#include <float.h>
#include <string.h>

static bool Chance( Random* r, uint32_t one, uint32_t of )
{
	return RandomBelow( r, of ) < one;
}

// Mostly near the middle of a body, and turned any way.
static b3Transform RandomFrame( Random* r )
{
	b3Transform frame;
	frame.p = Chance( r, 1, 4 ) ? b3Vec3_zero : RandomVec3In( r, -0.6f, 0.6f );
	frame.q = Chance( r, 1, 3 ) ? b3Quat_identity : RandomRotation( r );
	return frame;
}

static b3JointDef RandomBase( Random* r, b3JointDef base, b3BodyId a, b3BodyId b )
{
	base.bodyIdA = a;
	base.bodyIdB = b;
	base.localFrameA = RandomFrame( r );
	base.localFrameB = RandomFrame( r );
	if ( Chance( r, 15, 16 ) )
	{
		// Where the bodies are now. With too many that have to jump, Box3D's own numbers grow until they are none.
		b3WorldTransform ta = b3Body_GetTransform( a );
		b3WorldTransform tb = b3Body_GetTransform( b );
		base.localFrameA = b3InvMulWorldTransforms( ta, b3MulWorldTransforms( tb, base.localFrameB ) );
		base.localFrameA.q = b3NormalizeQuat( base.localFrameA.q );
	}
	if ( Chance( r, 1, 3 ) )
	{
		base.forceThreshold = RandomRange( r, 0.0f, 20000.0f );
	}
	if ( Chance( r, 1, 3 ) )
	{
		base.torqueThreshold = RandomRange( r, 0.0f, 5000.0f );
	}
	if ( Chance( r, 1, 4 ) )
	{
		base.constraintHertz = RandomRange( r, 0.0f, 120.0f );
		base.constraintDampingRatio = RandomRange( r, 0.0f, 5.0f );
	}
	base.collideConnected = Chance( r, 1, 3 );
	return base;
}

b3JointId AddAnyJoint( b3WorldId world, Random* r, b3BodyId a, b3BodyId b )
{
	bool spring = Chance( r, 1, 2 );
	bool motor = Chance( r, 1, 2 );
	bool limit = Chance( r, 1, 2 );
	// Some limits only hold against something that stands still. Between two bodies that fall, Box3D's own numbers grow without end. The
	// cases of tools/oracle/cases/joints.c have these too, for a few steps.
	bool anchored = b3Body_GetType( a ) != b3_dynamicBody || b3Body_GetType( b ) != b3_dynamicBody;
	float hertz = RandomRange( r, 0.0f, 10.0f );
	float damping = RandomRange( r, 0.0f, 2.0f );
	float strength = RandomRange( r, 0.0f, 3000.0f );
	float lower = RandomRange( r, -1.5f, 0.5f );
	float upper = RandomRange( r, -0.5f, 1.5f );
	float strong = RandomRange( r, 0.0f, 20000.0f );
	switch ( RandomBelow( r, 13 ) )
	{
		case 0:
		{
			b3FilterJointDef def = b3DefaultFilterJointDef();
			def.base = RandomBase( r, def.base, a, b );
			return b3CreateFilterJoint( world, &def );
		}
		case 1:
		{
			b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.targetAngle = RandomRange( r, -3.0f, 3.0f );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.maxSpringTorque = Chance( r, 1, 2 ) ? FLT_MAX : strength;
			def.enableLimit = limit;
			def.lowerAngle = lower;
			def.upperAngle = upper;
			def.enableMotor = motor;
			def.maxMotorTorque = strength;
			def.motorSpeed = RandomRange( r, -5.0f, 5.0f );
			return b3CreateRevoluteJoint( world, &def );
		}
		case 2:
		{
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.targetRotation = Chance( r, 7, 8 ) ? b3Quat_identity : RandomRotation( r );
			def.enableConeLimit = Chance( r, 1, 2 );
			def.coneAngle = RandomRange( r, 0.0f, 2.0f );
			def.enableTwistLimit = limit;
			def.lowerTwistAngle = lower;
			def.upperTwistAngle = upper;
			def.enableMotor = motor;
			def.maxMotorTorque = strength;
			def.motorVelocity = RandomVec3In( r, -3.0f, 3.0f );
			return b3CreateSphericalJoint( world, &def );
		}
		case 3:
		{
			b3ParallelJointDef def = b3DefaultParallelJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.maxTorque = Chance( r, 1, 2 ) ? FLT_MAX : strength;
			return b3CreateParallelJoint( world, &def );
		}
		case 4:
		{
			b3DistanceJointDef def = b3DefaultDistanceJointDef();
			def.base = RandomBase( r, def.base, a, b );
			// Two points in one place have no line between them.
			b3Vec3 apart = b3MulSV( RandomRange( r, 0.5f, 1.5f ), b3RotateVector( RandomRotation( r ), b3Vec3_axisX ) );
			def.base.localFrameA.p = b3Add( def.base.localFrameA.p, apart );
			def.base.collideConnected = true;
			def.length = RandomRange( r, 0.7f, 1.3f ) * b3Length( apart );
			def.enableSpring = Chance( r, 3, 4 );
			def.hertz = hertz;
			def.dampingRatio = damping;
			if ( spring )
			{
				def.lowerSpringForce = -strong;
				def.upperSpringForce = strength;
			}
			// What goes away without end has long levers, and too much of that ends as too much jumping does.
			def.enableLimit = limit || motor;
			def.hertz = def.enableLimit && anchored == false ? 0.0f : hertz;
			def.minLength = RandomRange( r, 0.5f, 1.0f ) * def.length;
			def.maxLength = RandomRange( r, 1.0f, 2.0f ) * def.length;
			def.enableMotor = motor;
			def.maxMotorForce = strong;
			def.motorSpeed = RandomRange( r, -2.0f, 2.0f );
			return b3CreateDistanceJoint( world, &def );
		}
		case 5:
		{
			b3MotorJointDef def = b3DefaultMotorJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.linearVelocity = RandomVec3In( r, -1.0f, 1.0f );
			def.angularVelocity = RandomVec3In( r, -1.0f, 1.0f );
			def.maxVelocityForce = motor ? strong : 0.0f;
			def.maxVelocityTorque = Chance( r, 1, 2 ) ? strength : 0.0f;
			def.linearHertz = hertz;
			def.linearDampingRatio = damping;
			def.maxSpringForce = spring ? strong : 0.0f;
			def.angularHertz = limit ? hertz : 0.0f;
			def.angularDampingRatio = damping;
			def.maxSpringTorque = strength;
			return b3CreateMotorJoint( world, &def );
		}
		case 6:
		{
			b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.targetTranslation = RandomRange( r, -1.0f, 1.0f );
			def.enableLimit = limit || Chance( r, 7, 8 );
			def.lowerTranslation = b3MinFloat( lower, upper );
			def.upperTranslation = b3MaxFloat( lower, upper );
			def.enableMotor = motor;
			def.maxMotorForce = strong;
			def.motorSpeed = RandomRange( r, -2.0f, 2.0f );
			return b3CreatePrismaticJoint( world, &def );
		}
		case 7:
		{
			b3WeldJointDef def = b3DefaultWeldJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.linearHertz = spring ? hertz : 0.0f;
			def.linearDampingRatio = damping;
			def.angularHertz = motor ? hertz : 0.0f;
			def.angularDampingRatio = damping;
			return b3CreateWeldJoint( world, &def );
		}
		case 8:
		{
			b3WheelJointDef def = b3DefaultWheelJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.enableSuspensionSpring = spring;
			def.suspensionHertz = hertz;
			def.suspensionDampingRatio = damping;
			def.enableSuspensionLimit = limit && anchored;
			def.lowerSuspensionLimit = b3MinFloat( lower, upper );
			def.upperSuspensionLimit = b3MaxFloat( lower, upper );
			def.enableSpinMotor = motor;
			def.maxSpinTorque = strength;
			def.spinSpeed = RandomRange( r, -5.0f, 5.0f );
			def.enableSteering = Chance( r, 1, 2 );
			def.steeringHertz = hertz;
			def.steeringDampingRatio = damping;
			def.targetSteeringAngle = RandomRange( r, -1.0f, 1.0f );
			def.maxSteeringTorque = strength;
			def.enableSteeringLimit = anchored && Chance( r, 1, 2 );
			def.lowerSteeringLimit = RandomRange( r, -1.0f, 0.0f );
			def.upperSteeringLimit = RandomRange( r, 0.0f, 1.0f );
			return b3CreateWheelJoint( world, &def );
		}
		case 9:
		{
			b3MoverJointDef def = b3DefaultMoverJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.linearVelocity = RandomVec3In( r, -2.0f, 2.0f );
			def.maxForce = strong;
			return b3CreateMoverJoint( world, &def );
		}
		case 10:
		{
			b3PogoJointDef def = b3DefaultPogoJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.normal = b3RotateVector( RandomRotation( r ), b3Vec3_axisY );
			def.restLength = RandomRange( r, 0.0f, 1.0f );
			def.hertz = Chance( r, 7, 8 ) ? hertz : 0.0f;
			def.dampingRatio = damping;
			def.maxTensionForce = strength;
			def.maxCompressionForce = strong;
			def.impulse = RandomRange( r, -1.0f, 1.0f );
			def.velocity = RandomRange( r, -1.0f, 1.0f );
			return b3CreatePogoJoint( world, &def );
		}
		case 11:
		{
			b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.lockLinearX = spring || motor;
			def.lockLinearY = spring || limit;
			def.lockLinearZ = motor || limit;
			def.lockAngularXY = Chance( r, 1, 2 );
			return b3CreateMotionLockJoint( world, &def );
		}
		default:
		{
			b3TireJointDef def = b3DefaultTireJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.normal = b3RotateVector( RandomRotation( r ), b3Vec3_axisY );
			def.radius = RandomRange( r, 0.1f, 0.5f );
			def.halfWidth = spring ? 0.0f : RandomUnit( r ) * def.radius;
			def.maxSuspensionLength = RandomRange( r, 0.0f, 0.5f );
			def.restLength = def.maxSuspensionLength + ( motor ? 0.0f : RandomRange( r, 0.0f, 0.2f ) );
			def.suspensionHertz = Chance( r, 7, 8 ) ? hertz : 0.0f;
			def.suspensionDampingRatio = damping;
			def.bumpDampingRatio = RandomRange( r, 0.0f, 2.0f );
			def.maxSuspensionForce = Chance( r, 1, 2 ) ? FLT_MAX : strong;
			def.bumpStopHertz = limit ? 10.0f * hertz : 0.0f;
			def.lateralFriction = RandomRange( r, 0.0f, 1.0f );
			def.rollingFriction = RandomRange( r, 0.0f, 1.0f );
			def.rollingResistance = RandomRange( r, 0.0f, 0.1f );
			def.brakeForce = Chance( r, 1, 2 ) ? strength : 0.0f;
			def.tireForceHeight = RandomRange( r, -0.1f, 0.3f );
			return b3CreateTireJoint( world, &def );
		}
	}
}

// One frame, a flag, and so on: what any joint has, and now and then what only its kind does.
void ChangeAnyJoint( b3JointId joint, Random* r )
{
	float f[8] = { RandomRange( r, 0.0f, 10.0f ), RandomRange( r, 0.0f, 3.0f ) };
	uint32_t what = RandomBelow( r, 12 );
	if ( what < 2 )
	{
		b3Transform frame = RandomFrame( r );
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
		if ( b3LengthSquared( v ) > 1.0e6f || b3LengthSquared( w ) > 1.0e6f )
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
