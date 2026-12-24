#include "joints.h"

#include <float.h>

static bool Chance( Random* r, uint32_t one, uint32_t of )
{
	return RandomBelow( r, of ) < one;
}

// Mostly near the middle of a body, and turned any way.
b3Transform RandomJointFrame( Random* r )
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
	base.localFrameA = RandomJointFrame( r );
	base.localFrameB = RandomJointFrame( r );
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

void RandomJoint( Random* r, b3JointType kind, b3BodyId a, b3BodyId b, bool tame, JointDefs* out )
{
	bool spring = Chance( r, 1, 2 );
	bool motor = Chance( r, 1, 2 );
	bool limit = Chance( r, 1, 2 );
	// Some limits only hold against something that stands still. Between two bodies that fall, Box3D's own numbers grow without end.
	bool anchored = tame == false || b3Body_GetType( a ) != b3_dynamicBody || b3Body_GetType( b ) != b3_dynamicBody;
	float hertz = RandomRange( r, 0.0f, 10.0f );
	float damping = RandomRange( r, 0.0f, 2.0f );
	float strength = RandomRange( r, 0.0f, 3000.0f );
	float lower = RandomRange( r, -1.5f, 0.5f );
	float upper = RandomRange( r, -0.5f, 1.5f );
	float strong = RandomRange( r, 0.0f, 20000.0f );
	switch ( kind )
	{
		case b3_filterJoint:
		{
			b3FilterJointDef def = b3DefaultFilterJointDef();
			def.base = RandomBase( r, def.base, a, b );
			out->filter = def;
			break;
		}
		case b3_revoluteJoint:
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
			out->revolute = def;
			break;
		}
		case b3_sphericalJoint:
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
			out->spherical = def;
			break;
		}
		case b3_parallelJoint:
		{
			b3ParallelJointDef def = b3DefaultParallelJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.maxTorque = Chance( r, 1, 2 ) ? FLT_MAX : strength;
			out->parallel = def;
			break;
		}
		case b3_distanceJoint:
		{
			b3DistanceJointDef def = b3DefaultDistanceJointDef();
			def.base = RandomBase( r, def.base, a, b );
			// Two points in one place have no line between them.
			float reach = RandomRange( r, 0.5f, 1.5f );
			b3Vec3 apart = b3MulSV( reach, b3RotateVector( RandomRotation( r ), b3Vec3_axisX ) );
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
			out->distance = def;
			break;
		}
		case b3_motorJoint:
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
			out->motor = def;
			break;
		}
		case b3_prismaticJoint:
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
			out->prismatic = def;
			break;
		}
		case b3_weldJoint:
		{
			b3WeldJointDef def = b3DefaultWeldJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.linearHertz = spring ? hertz : 0.0f;
			def.linearDampingRatio = damping;
			def.angularHertz = motor ? hertz : 0.0f;
			def.angularDampingRatio = damping;
			out->weld = def;
			break;
		}
		case b3_wheelJoint:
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
			out->wheel = def;
			break;
		}
		case b3_moverJoint:
		{
			b3MoverJointDef def = b3DefaultMoverJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.linearVelocity = RandomVec3In( r, -2.0f, 2.0f );
			def.maxForce = strong;
			out->mover = def;
			break;
		}
		case b3_pogoJoint:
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
			out->pogo = def;
			break;
		}
		case b3_motionLockJoint:
		{
			b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
			def.base = RandomBase( r, def.base, a, b );
			def.lockLinearX = spring || motor;
			def.lockLinearY = spring || limit;
			def.lockLinearZ = motor || limit;
			def.lockAngularXY = Chance( r, 1, 2 );
			out->motionLock = def;
			break;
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
			out->tire = def;
			break;
		}
	}
}

// Whether a world runs away: some bodies go faster than Box3D lets any go for long, and soon their numbers are none. What
// has random joints ends there.
bool RunsAway( b3WorldId world )
{
	b3BodyEvents events = b3World_GetBodyEvents( world );
	for ( int i = 0; i < events.moveCount; ++i )
	{
		b3Vec3 v = b3Body_GetLinearVelocity( events.moveEvents[i].bodyId );
		b3Vec3 w = b3Body_GetAngularVelocity( events.moveEvents[i].bodyId );
		// Also where they are none already.
		if ( ( b3LengthSquared( v ) <= 2.5e5f && b3LengthSquared( w ) <= 6.0e4f ) == false )
		{
			return true;
		}
	}
	return false;
}
