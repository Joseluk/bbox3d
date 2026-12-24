// Each kind of joint between two bodies with random frames, limits and masses: what it does in a few steps, with everything that can be set
// set to something else on the way, and everything that can be asked.
#include "../joints.h"
#include "../shapes.h"
#include "../stream.h"

#include "box3d/box3d.h"

// Numbers for a setting, whichever it is.
typedef struct Values
{
	uint32_t what;
	bool on;
	float x, y, z, s, big;
	b3Vec3 v, n;
	b3Quat q;
} Values;

static Values RandomValues( Random* r )
{
	Values t;
	t.what = RandomU32( r );
	t.on = RandomBelow( r, 2 ) != 0;
	t.x = RandomRange( r, 0.0f, 10.0f );
	t.y = RandomRange( r, 0.0f, 2.0f );
	t.z = RandomRange( r, -1.0f, 3.0f );
	t.s = RandomRange( r, -2.0f, 2.0f );
	t.big = RandomRange( r, 0.0f, 5000.0f );
	t.v = RandomVec3In( r, -2.0f, 2.0f );
	t.n = b3RotateVector( RandomRotation( r ), b3Vec3_axisY );
	t.q = RandomRotation( r );
	return t;
}

static void SetParallel( b3JointId joint, Values t )
{
	switch ( t.what % 3 )
	{
		case 0:
			b3ParallelJoint_SetSpringHertz( joint, t.x );
			break;
		case 1:
			b3ParallelJoint_SetSpringDampingRatio( joint, t.y );
			break;
		default:
			b3ParallelJoint_SetMaxTorque( joint, t.big );
			break;
	}
}

static void PutParallel( Writer* w, b3JointId joint )
{
	Begin( w, "parallel" );
	PutF32( w, "parallel spring hertz", b3ParallelJoint_GetSpringHertz( joint ) );
	PutF32( w, "parallel spring damping ratio", b3ParallelJoint_GetSpringDampingRatio( joint ) );
	PutF32( w, "max parallel torque", b3ParallelJoint_GetMaxTorque( joint ) );
	End( w );
}

static void SetDistance( b3JointId joint, Values t )
{
	switch ( t.what % 10 )
	{
		case 0:
			b3DistanceJoint_SetLength( joint, t.y );
			break;
		case 1:
			b3DistanceJoint_EnableSpring( joint, t.on );
			break;
		case 2:
			b3DistanceJoint_SetSpringForceRange( joint, -t.big, t.x );
			break;
		case 3:
			b3DistanceJoint_SetSpringHertz( joint, t.x );
			break;
		case 4:
			b3DistanceJoint_SetSpringDampingRatio( joint, t.y );
			break;
		case 5:
			b3DistanceJoint_EnableLimit( joint, t.on );
			break;
		case 6:
			b3DistanceJoint_SetLengthRange( joint, t.y, t.z );
			break;
		case 7:
			b3DistanceJoint_EnableMotor( joint, t.on );
			break;
		case 8:
			b3DistanceJoint_SetMotorSpeed( joint, t.s );
			break;
		default:
			b3DistanceJoint_SetMaxMotorForce( joint, t.big );
			break;
	}
}

static void PutDistance( Writer* w, b3JointId joint )
{
	float lower, upper;
	b3DistanceJoint_GetSpringForceRange( joint, &lower, &upper );
	Begin( w, "distance" );
	PutF32( w, "distance length", b3DistanceJoint_GetLength( joint ) );
	PutBool( w, "is distance spring enabled", b3DistanceJoint_IsSpringEnabled( joint ) );
	PutF32( w, "distance spring force range lower", lower );
	PutF32( w, "distance spring force range upper", upper );
	PutF32( w, "distance spring hertz", b3DistanceJoint_GetSpringHertz( joint ) );
	PutF32( w, "distance spring damping ratio", b3DistanceJoint_GetSpringDampingRatio( joint ) );
	PutBool( w, "is distance limit enabled", b3DistanceJoint_IsLimitEnabled( joint ) );
	PutF32( w, "distance min length", b3DistanceJoint_GetMinLength( joint ) );
	PutF32( w, "distance max length", b3DistanceJoint_GetMaxLength( joint ) );
	PutF32( w, "distance current length", b3DistanceJoint_GetCurrentLength( joint ) );
	PutBool( w, "is distance motor enabled", b3DistanceJoint_IsMotorEnabled( joint ) );
	PutF32( w, "distance motor speed", b3DistanceJoint_GetMotorSpeed( joint ) );
	PutF32( w, "max distance motor force", b3DistanceJoint_GetMaxMotorForce( joint ) );
	PutF32( w, "distance motor force", b3DistanceJoint_GetMotorForce( joint ) );
	End( w );
}

static void SetMotor( b3JointId joint, Values t )
{
	switch ( t.what % 10 )
	{
		case 0:
			b3MotorJoint_SetLinearVelocity( joint, t.v );
			break;
		case 1:
			b3MotorJoint_SetAngularVelocity( joint, t.v );
			break;
		case 2:
			b3MotorJoint_SetMaxVelocityForce( joint, t.big );
			break;
		case 3:
			b3MotorJoint_SetMaxVelocityTorque( joint, t.big );
			break;
		case 4:
			b3MotorJoint_SetLinearHertz( joint, t.x );
			break;
		case 5:
			b3MotorJoint_SetLinearDampingRatio( joint, t.y );
			break;
		case 6:
			b3MotorJoint_SetAngularHertz( joint, t.x );
			break;
		case 7:
			b3MotorJoint_SetAngularDampingRatio( joint, t.y );
			break;
		case 8:
			b3MotorJoint_SetMaxSpringForce( joint, 100.0f * t.z );
			break;
		default:
			b3MotorJoint_SetMaxSpringTorque( joint, 100.0f * t.z );
			break;
	}
}

static void PutMotor( Writer* w, b3JointId joint )
{
	Begin( w, "motor" );
	PutVec3( w, "motor linear velocity", b3MotorJoint_GetLinearVelocity( joint ) );
	PutVec3( w, "motor angular velocity", b3MotorJoint_GetAngularVelocity( joint ) );
	PutF32( w, "max motor velocity force", b3MotorJoint_GetMaxVelocityForce( joint ) );
	PutF32( w, "max motor velocity torque", b3MotorJoint_GetMaxVelocityTorque( joint ) );
	PutF32( w, "motor linear hertz", b3MotorJoint_GetLinearHertz( joint ) );
	PutF32( w, "motor linear damping ratio", b3MotorJoint_GetLinearDampingRatio( joint ) );
	PutF32( w, "motor angular hertz", b3MotorJoint_GetAngularHertz( joint ) );
	PutF32( w, "motor angular damping ratio", b3MotorJoint_GetAngularDampingRatio( joint ) );
	PutF32( w, "max motor spring force", b3MotorJoint_GetMaxSpringForce( joint ) );
	PutF32( w, "max motor spring torque", b3MotorJoint_GetMaxSpringTorque( joint ) );
	End( w );
}

static void SetPrismatic( b3JointId joint, Values t )
{
	switch ( t.what % 9 )
	{
		case 0:
			b3PrismaticJoint_EnableSpring( joint, t.on );
			break;
		case 1:
			b3PrismaticJoint_SetSpringHertz( joint, t.x );
			break;
		case 2:
			b3PrismaticJoint_SetSpringDampingRatio( joint, t.y );
			break;
		case 3:
			b3PrismaticJoint_SetTargetTranslation( joint, t.s );
			break;
		case 4:
			b3PrismaticJoint_EnableLimit( joint, t.on );
			break;
		case 5:
			b3PrismaticJoint_SetLimits( joint, t.s, t.z );
			break;
		case 6:
			b3PrismaticJoint_EnableMotor( joint, t.on );
			break;
		case 7:
			b3PrismaticJoint_SetMotorSpeed( joint, t.s );
			break;
		default:
			b3PrismaticJoint_SetMaxMotorForce( joint, t.big );
			break;
	}
}

static void PutPrismatic( Writer* w, b3JointId joint )
{
	Begin( w, "prismatic" );
	PutBool( w, "is prismatic spring enabled", b3PrismaticJoint_IsSpringEnabled( joint ) );
	PutF32( w, "prismatic spring hertz", b3PrismaticJoint_GetSpringHertz( joint ) );
	PutF32( w, "prismatic spring damping ratio", b3PrismaticJoint_GetSpringDampingRatio( joint ) );
	PutF32( w, "prismatic target translation", b3PrismaticJoint_GetTargetTranslation( joint ) );
	PutBool( w, "is prismatic limit enabled", b3PrismaticJoint_IsLimitEnabled( joint ) );
	PutF32( w, "prismatic lower limit", b3PrismaticJoint_GetLowerLimit( joint ) );
	PutF32( w, "prismatic upper limit", b3PrismaticJoint_GetUpperLimit( joint ) );
	PutBool( w, "is prismatic motor enabled", b3PrismaticJoint_IsMotorEnabled( joint ) );
	PutF32( w, "prismatic motor speed", b3PrismaticJoint_GetMotorSpeed( joint ) );
	PutF32( w, "max prismatic motor force", b3PrismaticJoint_GetMaxMotorForce( joint ) );
	PutF32( w, "prismatic motor force", b3PrismaticJoint_GetMotorForce( joint ) );
	PutF32( w, "prismatic translation", b3PrismaticJoint_GetTranslation( joint ) );
	PutF32( w, "prismatic speed", b3PrismaticJoint_GetSpeed( joint ) );
	End( w );
}

static void SetRevolute( b3JointId joint, Values t )
{
	switch ( t.what % 10 )
	{
		case 0:
			b3RevoluteJoint_EnableSpring( joint, t.on );
			break;
		case 1:
			b3RevoluteJoint_SetSpringHertz( joint, t.x );
			break;
		case 2:
			b3RevoluteJoint_SetSpringDampingRatio( joint, t.y );
			break;
		case 3:
			b3RevoluteJoint_SetMaxSpringTorque( joint, t.big );
			break;
		case 4:
			b3RevoluteJoint_SetTargetAngle( joint, t.s );
			break;
		case 5:
			b3RevoluteJoint_EnableLimit( joint, t.on );
			break;
		case 6:
			b3RevoluteJoint_SetLimits( joint, t.s, 2.0f * t.z );
			break;
		case 7:
			b3RevoluteJoint_EnableMotor( joint, t.on );
			break;
		case 8:
			b3RevoluteJoint_SetMotorSpeed( joint, t.s );
			break;
		default:
			b3RevoluteJoint_SetMaxMotorTorque( joint, t.big );
			break;
	}
}

static void PutRevolute( Writer* w, b3JointId joint )
{
	Begin( w, "revolute" );
	PutBool( w, "is revolute spring enabled", b3RevoluteJoint_IsSpringEnabled( joint ) );
	PutF32( w, "revolute spring hertz", b3RevoluteJoint_GetSpringHertz( joint ) );
	PutF32( w, "revolute spring damping ratio", b3RevoluteJoint_GetSpringDampingRatio( joint ) );
	PutF32( w, "max revolute spring torque", b3RevoluteJoint_GetMaxSpringTorque( joint ) );
	PutF32( w, "revolute target angle", b3RevoluteJoint_GetTargetAngle( joint ) );
	PutF32( w, "revolute angle", b3RevoluteJoint_GetAngle( joint ) );
	PutBool( w, "is revolute limit enabled", b3RevoluteJoint_IsLimitEnabled( joint ) );
	PutF32( w, "revolute lower limit", b3RevoluteJoint_GetLowerLimit( joint ) );
	PutF32( w, "revolute upper limit", b3RevoluteJoint_GetUpperLimit( joint ) );
	PutBool( w, "is revolute motor enabled", b3RevoluteJoint_IsMotorEnabled( joint ) );
	PutF32( w, "revolute motor speed", b3RevoluteJoint_GetMotorSpeed( joint ) );
	PutF32( w, "revolute motor torque", b3RevoluteJoint_GetMotorTorque( joint ) );
	PutF32( w, "max revolute motor torque", b3RevoluteJoint_GetMaxMotorTorque( joint ) );
	End( w );
}

static void SetSpherical( b3JointId joint, Values t )
{
	switch ( t.what % 11 )
	{
		case 0:
			b3SphericalJoint_EnableConeLimit( joint, t.on );
			break;
		case 1:
			b3SphericalJoint_SetConeLimit( joint, 0.5f * t.y );
			break;
		case 2:
			b3SphericalJoint_EnableTwistLimit( joint, t.on );
			break;
		case 3:
			b3SphericalJoint_SetTwistLimits( joint, t.s, 2.0f * t.z );
			break;
		case 4:
			b3SphericalJoint_EnableSpring( joint, t.on );
			break;
		case 5:
			b3SphericalJoint_SetSpringHertz( joint, t.x );
			break;
		case 6:
			b3SphericalJoint_SetSpringDampingRatio( joint, t.y );
			break;
		case 7:
			b3SphericalJoint_SetTargetRotation( joint, t.q );
			break;
		case 8:
			b3SphericalJoint_EnableMotor( joint, t.on );
			break;
		case 9:
			b3SphericalJoint_SetMotorVelocity( joint, t.v );
			break;
		default:
			b3SphericalJoint_SetMaxMotorTorque( joint, t.big );
			break;
	}
}

static void PutSpherical( Writer* w, b3JointId joint )
{
	Begin( w, "spherical" );
	PutBool( w, "is spherical cone limit enabled", b3SphericalJoint_IsConeLimitEnabled( joint ) );
	PutF32( w, "spherical cone limit", b3SphericalJoint_GetConeLimit( joint ) );
	PutF32( w, "spherical cone angle", b3SphericalJoint_GetConeAngle( joint ) );
	PutBool( w, "is spherical twist limit enabled", b3SphericalJoint_IsTwistLimitEnabled( joint ) );
	PutF32( w, "spherical lower twist limit", b3SphericalJoint_GetLowerTwistLimit( joint ) );
	PutF32( w, "spherical upper twist limit", b3SphericalJoint_GetUpperTwistLimit( joint ) );
	PutF32( w, "spherical twist angle", b3SphericalJoint_GetTwistAngle( joint ) );
	PutBool( w, "is spherical spring enabled", b3SphericalJoint_IsSpringEnabled( joint ) );
	PutF32( w, "spherical spring hertz", b3SphericalJoint_GetSpringHertz( joint ) );
	PutF32( w, "spherical spring damping ratio", b3SphericalJoint_GetSpringDampingRatio( joint ) );
	PutQuat( w, "spherical target rotation", b3SphericalJoint_GetTargetRotation( joint ) );
	PutBool( w, "is spherical motor enabled", b3SphericalJoint_IsMotorEnabled( joint ) );
	PutVec3( w, "spherical motor velocity", b3SphericalJoint_GetMotorVelocity( joint ) );
	PutVec3( w, "spherical motor torque", b3SphericalJoint_GetMotorTorque( joint ) );
	PutF32( w, "max spherical motor torque", b3SphericalJoint_GetMaxMotorTorque( joint ) );
	End( w );
}

static void SetWeld( b3JointId joint, Values t )
{
	switch ( t.what % 4 )
	{
		case 0:
			b3WeldJoint_SetLinearHertz( joint, t.on ? t.x : 0.0f );
			break;
		case 1:
			b3WeldJoint_SetLinearDampingRatio( joint, t.y );
			break;
		case 2:
			b3WeldJoint_SetAngularHertz( joint, t.on ? t.x : 0.0f );
			break;
		default:
			b3WeldJoint_SetAngularDampingRatio( joint, t.y );
			break;
	}
}

static void PutWeld( Writer* w, b3JointId joint )
{
	Begin( w, "weld" );
	PutF32( w, "weld linear hertz", b3WeldJoint_GetLinearHertz( joint ) );
	PutF32( w, "weld linear damping ratio", b3WeldJoint_GetLinearDampingRatio( joint ) );
	PutF32( w, "weld angular hertz", b3WeldJoint_GetAngularHertz( joint ) );
	PutF32( w, "weld angular damping ratio", b3WeldJoint_GetAngularDampingRatio( joint ) );
	End( w );
}

static void SetWheel( b3JointId joint, Values t )
{
	switch ( t.what % 15 )
	{
		case 0:
			b3WheelJoint_EnableSuspension( joint, t.on );
			break;
		case 1:
			b3WheelJoint_SetSuspensionHertz( joint, t.x );
			break;
		case 2:
			b3WheelJoint_SetSuspensionDampingRatio( joint, t.y );
			break;
		case 3:
			b3WheelJoint_EnableSuspensionLimit( joint, t.on );
			break;
		case 4:
			b3WheelJoint_SetSuspensionLimits( joint, -t.y, t.y );
			break;
		case 5:
			b3WheelJoint_EnableSpinMotor( joint, t.on );
			break;
		case 6:
			b3WheelJoint_SetSpinMotorSpeed( joint, t.s );
			break;
		case 7:
			b3WheelJoint_SetMaxSpinTorque( joint, t.big );
			break;
		case 8:
			b3WheelJoint_EnableSteering( joint, t.on );
			break;
		case 9:
			b3WheelJoint_SetSteeringHertz( joint, t.x );
			break;
		case 10:
			b3WheelJoint_SetSteeringDampingRatio( joint, t.y );
			break;
		case 11:
			b3WheelJoint_SetMaxSteeringTorque( joint, t.big );
			break;
		case 12:
			b3WheelJoint_EnableSteeringLimit( joint, t.on );
			break;
		case 13:
			b3WheelJoint_SetSteeringLimits( joint, -t.y, t.y );
			break;
		default:
			b3WheelJoint_SetTargetSteeringAngle( joint, t.s );
			break;
	}
}

static void PutWheel( Writer* w, b3JointId joint )
{
	Begin( w, "wheel" );
	PutBool( w, "is wheel suspension enabled", b3WheelJoint_IsSuspensionEnabled( joint ) );
	PutF32( w, "wheel suspension hertz", b3WheelJoint_GetSuspensionHertz( joint ) );
	PutF32( w, "wheel suspension damping ratio", b3WheelJoint_GetSuspensionDampingRatio( joint ) );
	PutBool( w, "is wheel suspension limit enabled", b3WheelJoint_IsSuspensionLimitEnabled( joint ) );
	PutF32( w, "wheel lower suspension limit", b3WheelJoint_GetLowerSuspensionLimit( joint ) );
	PutF32( w, "wheel upper suspension limit", b3WheelJoint_GetUpperSuspensionLimit( joint ) );
	PutBool( w, "is wheel spin motor enabled", b3WheelJoint_IsSpinMotorEnabled( joint ) );
	PutF32( w, "wheel spin motor speed", b3WheelJoint_GetSpinMotorSpeed( joint ) );
	PutF32( w, "max wheel spin torque", b3WheelJoint_GetMaxSpinTorque( joint ) );
	PutF32( w, "wheel spin speed", b3WheelJoint_GetSpinSpeed( joint ) );
	PutF32( w, "wheel spin torque", b3WheelJoint_GetSpinTorque( joint ) );
	PutBool( w, "is wheel steering enabled", b3WheelJoint_IsSteeringEnabled( joint ) );
	PutF32( w, "wheel steering hertz", b3WheelJoint_GetSteeringHertz( joint ) );
	PutF32( w, "wheel steering damping ratio", b3WheelJoint_GetSteeringDampingRatio( joint ) );
	PutF32( w, "max wheel steering torque", b3WheelJoint_GetMaxSteeringTorque( joint ) );
	PutBool( w, "is wheel steering limit enabled", b3WheelJoint_IsSteeringLimitEnabled( joint ) );
	PutF32( w, "wheel lower steering limit", b3WheelJoint_GetLowerSteeringLimit( joint ) );
	PutF32( w, "wheel upper steering limit", b3WheelJoint_GetUpperSteeringLimit( joint ) );
	PutF32( w, "wheel target steering angle", b3WheelJoint_GetTargetSteeringAngle( joint ) );
	PutF32( w, "wheel steering angle", b3WheelJoint_GetSteeringAngle( joint ) );
	PutF32( w, "wheel steering torque", b3WheelJoint_GetSteeringTorque( joint ) );
	End( w );
}

static void SetMover( b3JointId joint, Values t )
{
	switch ( t.what % 2 )
	{
		case 0:
			b3MoverJoint_SetLinearVelocity( joint, t.v );
			break;
		default:
			b3MoverJoint_SetMaxVelocityForce( joint, t.big );
			break;
	}
}

static void PutMover( Writer* w, b3JointId joint )
{
	Begin( w, "mover" );
	PutVec3( w, "mover linear velocity", b3MoverJoint_GetLinearVelocity( joint ) );
	PutF32( w, "max mover velocity force", b3MoverJoint_GetMaxVelocityForce( joint ) );
	End( w );
}

static void SetPogo( b3JointId joint, Values t )
{
	switch ( t.what % 6 )
	{
		case 0:
			b3PogoJoint_SetRestLength( joint, t.y );
			break;
		case 1:
			b3PogoJoint_SetSpringHertz( joint, t.on ? t.x : 0.0f );
			break;
		case 2:
			b3PogoJoint_SetSpringDampingRatio( joint, t.y );
			break;
		case 3:
			b3PogoJoint_SetMaxTensionForce( joint, t.big );
			break;
		case 4:
			b3PogoJoint_SetMaxCompressionForce( joint, t.big );
			break;
		default:
			b3PogoJoint_SetNormal( joint, t.n );
			break;
	}
}

static void PutPogo( Writer* w, b3JointId joint )
{
	Begin( w, "pogo" );
	PutF32( w, "pogo rest length", b3PogoJoint_GetRestLength( joint ) );
	PutF32( w, "pogo spring hertz", b3PogoJoint_GetSpringHertz( joint ) );
	PutF32( w, "pogo spring damping ratio", b3PogoJoint_GetSpringDampingRatio( joint ) );
	PutF32( w, "max pogo tension force", b3PogoJoint_GetMaxTensionForce( joint ) );
	PutF32( w, "max pogo compression force", b3PogoJoint_GetMaxCompressionForce( joint ) );
	PutVec3( w, "pogo normal", b3PogoJoint_GetNormal( joint ) );
	PutF32( w, "pogo current length", b3PogoJoint_GetCurrentLength( joint ) );
	PutF32( w, "pogo current speed", b3PogoJoint_GetCurrentSpeed( joint ) );
	PutF32( w, "pogo impulse", b3PogoJoint_GetImpulse( joint ) );
	End( w );
}

static void SetMotionLock( b3JointId joint, Values t )
{
	switch ( t.what % 4 )
	{
		case 0:
			b3MotionLockJoint_EnableLinearLock( joint, 0, t.on );
			break;
		case 1:
			b3MotionLockJoint_EnableLinearLock( joint, 1, t.on );
			break;
		case 2:
			b3MotionLockJoint_EnableLinearLock( joint, 2, t.on );
			break;
		default:
			b3MotionLockJoint_EnableAngularLock( joint, t.on );
			break;
	}
}

static void PutMotionLock( Writer* w, b3JointId joint )
{
	Begin( w, "motion-lock" );
	PutBool( w, "is motion lock linear enabled 0", b3MotionLockJoint_IsLinearLockEnabled( joint, 0 ) );
	PutBool( w, "is motion lock linear enabled 1", b3MotionLockJoint_IsLinearLockEnabled( joint, 1 ) );
	PutBool( w, "is motion lock linear enabled 2", b3MotionLockJoint_IsLinearLockEnabled( joint, 2 ) );
	PutBool( w, "is motion lock angular enabled", b3MotionLockJoint_IsAngularLockEnabled( joint ) );
	End( w );
}

static void SetTire( b3JointId joint, Values t )
{
	switch ( t.what % 2 )
	{
		case 0:
			b3TireJoint_SetContact( joint, t.v, t.n );
			break;
		default:
			b3TireJoint_SetBrakeForce( joint, t.big );
			break;
	}
}

static void PutTire( Writer* w, b3JointId joint )
{
	Begin( w, "tire" );
	PutVec3( w, "tire normal", b3TireJoint_GetNormal( joint ) );
	PutF32( w, "tire brake force", b3TireJoint_GetBrakeForce( joint ) );
	PutF32( w, "tire suspension length", b3TireJoint_GetSuspensionLength( joint ) );
	PutF32( w, "tire normal force", b3TireJoint_GetNormalForce( joint ) );
	PutF32( w, "tire lateral force", b3TireJoint_GetLateralForce( joint ) );
	PutF32( w, "tire rolling force", b3TireJoint_GetRollingForce( joint ) );
	PutBool( w, "is tire saturated", b3TireJoint_IsSaturated( joint ) );
	PutF32( w, "tire suspension impulse", b3TireJoint_GetSuspensionImpulse( joint ) );
	PutF32( w, "tire stop impulse", b3TireJoint_GetStopImpulse( joint ) );
	PutF32( w, "tire lateral impulse", b3TireJoint_GetLateralImpulse( joint ) );
	PutF32( w, "tire rolling impulse", b3TireJoint_GetRollingImpulse( joint ) );
	End( w );
}

static void SetAnyJoint( b3JointId joint, Values t )
{
	switch ( t.what % 8 )
	{
		case 0:
			b3Joint_SetLocalFrameA( joint, (b3Transform){ b3MulSV( 0.3f, t.v ), t.q } );
			break;
		case 1:
			b3Joint_SetLocalFrameB( joint, (b3Transform){ b3MulSV( 0.3f, t.v ), t.q } );
			break;
		case 2:
			b3Joint_SetCollideConnected( joint, t.on );
			break;
		case 3:
			b3Joint_SetConstraintTuning( joint, 12.0f * t.x, t.y );
			break;
		case 4:
			b3Joint_SetForceThreshold( joint, t.big );
			break;
		case 5:
			b3Joint_SetTorqueThreshold( joint, t.big );
			break;
		case 6:
			b3Joint_SetUserData( joint, (void*)(intptr_t)( t.what >> 16 ) );
			break;
		default:
			b3Joint_WakeBodies( joint );
	}
}

static void PutBody( Writer* w, b3BodyId body )
{
	Begin( w, "body" );
	b3WorldTransform t = b3Body_GetTransform( body );
	PutVec3( w, "p", b3ToVec3( t.p ) );
	PutQuat( w, "q", t.q );
	PutVec3( w, "v", b3Body_GetLinearVelocity( body ) );
	PutVec3( w, "omega", b3Body_GetAngularVelocity( body ) );
	PutBool( w, "awake", b3Body_IsAwake( body ) );
	PutI32( w, "joints", b3Body_GetJointCount( body ) );
	End( w );
}

static void PutJoint( Writer* w, b3WorldId world, b3JointId joint )
{
	b3JointEvents events = b3World_GetJointEvents( world );
	b3Transform a = b3Joint_GetLocalFrameA( joint );
	b3Transform b = b3Joint_GetLocalFrameB( joint );
	float hertz, damping;
	b3Joint_GetConstraintTuning( joint, &hertz, &damping );
	b3JointId last;
	b3Body_GetJoints( b3Joint_GetBodyA( joint ), &last, 1 );
	Begin( w, "joint" );
	PutU32( w, "type", (uint32_t)b3Joint_GetType( joint ) );
	PutI32( w, "a", b3Joint_GetBodyA( joint ).index1 );
	PutI32( w, "b", b3Joint_GetBodyB( joint ).index1 );
	PutTransform( w, "frame a", a );
	PutTransform( w, "frame b", b );
	PutBool( w, "collide", b3Joint_GetCollideConnected( joint ) );
	PutF32( w, "hertz", hertz );
	PutF32( w, "damping", damping );
	PutF32( w, "force threshold", b3Joint_GetForceThreshold( joint ) );
	PutF32( w, "torque threshold", b3Joint_GetTorqueThreshold( joint ) );
	PutU64( w, "user data", (uint64_t)(intptr_t)b3Joint_GetUserData( joint ) );
	PutBool( w, "awake", b3Joint_IsAwake( joint ) );
	PutVec3( w, "force", b3Joint_GetConstraintForce( joint ) );
	PutVec3( w, "torque", b3Joint_GetConstraintTorque( joint ) );
	PutF32( w, "linear separation", b3Joint_GetLinearSeparation( joint ) );
	// Box3D does not tell it of a wheel.
	PutF32( w, "angular separation", b3Joint_GetType( joint ) == b3_wheelJoint ? 0.0f : b3Joint_GetAngularSeparation( joint ) );
	PutBool( w, "first of its body", B3_ID_EQUALS( last, joint ) );
	PutI32( w, "events", events.count );
	PutU64( w, "event data", events.count == 0 ? 0 : (uint64_t)(intptr_t)events.jointEvents[0].userData );
	End( w );
}

static b3BodyId AddBody( Random* r, b3WorldId world, b3BodyType type )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = type;
	def.position = RandomVec3In( r, -1.0f, 1.0f );
	def.rotation = RandomTurn( r );
	if ( type != b3_staticBody )
	{
		def.linearVelocity = RandomVec3In( r, -2.0f, 2.0f );
		def.angularVelocity = RandomVec3In( r, -2.0f, 2.0f );
	}
	def.fixedRotation = RandomBelow( r, 12 ) == 0;
	b3BodyId body = b3CreateBody( world, &def );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = RandomRange( r, 1.0f, 2000.0f );
	Shape shape = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
	if ( shape.kind == SPHERE )
	{
		b3CreateSphereShape( body, &shapeDef, &shape.sphere );
	}
	else if ( shape.kind == CAPSULE )
	{
		b3CreateCapsuleShape( body, &shapeDef, &shape.capsule );
	}
	else
	{
		b3CreateHullShape( body, &shapeDef, shape.hull );
	}
	FreeShape( &shape );
	return body;
}

static void CaseJoint( Writer* w, Random* r, b3JointType kind, void ( *set )( b3JointId, Values ), void ( *put )( Writer*, b3JointId ) )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	b3World_EnableWarmStarting( world, RandomBelow( r, 8 ) != 0 );
	uint32_t types = RandomBelow( r, 6 );
	b3BodyId a = AddBody( r, world, types < 2 ? b3_staticBody : types == 2 ? b3_kinematicBody : b3_dynamicBody );
	b3BodyId b = AddBody( r, world, types == 3 ? b3_kinematicBody : b3_dynamicBody );
	JointDefs def;
	RandomJoint( r, kind, a, b, false, &def );
	b3JointId joint = g_jointKinds[kind].create( world, &def );
	for ( int i = 0; i < 6; ++i )
	{
		int count = 1 + (int)RandomBelow( r, 3 );
		int subSteps = 1 + (int)RandomBelow( r, 4 );
		for ( int j = 0; j < count; ++j )
		{
			b3World_Step( world, 1.0f / 60.0f, subSteps );
		}
		PutBody( w, a );
		PutBody( w, b );
		PutJoint( w, world, joint );
		if ( put != NULL )
		{
			put( w, joint );
		}
		// Too fast to mean anything.
		b3Vec3 v = b3Body_GetLinearVelocity( b );
		b3Vec3 omega = b3Body_GetAngularVelocity( b );
		if ( ( b3LengthSquared( v ) < 1.0e6f && b3LengthSquared( omega ) < 1.0e6f ) == false )
		{
			break;
		}
		Values t = RandomValues( r );
		if ( set != NULL && i % 3 != 2 )
		{
			set( joint, t );
		}
		else
		{
			SetAnyJoint( joint, t );
		}
	}
	bool wake = RandomBelow( r, 2 ) != 0;
	b3DestroyJoint( joint, wake );
	Begin( w, "destroyed" );
	PutBool( w, "valid", b3Joint_IsValid( joint ) );
	End( w );
	b3World_Step( world, 1.0f / 60.0f, 4 );
	PutBody( w, b );
	b3DestroyWorld( world );
}

void CaseFilterJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_filterJoint, NULL, NULL );
}

void CaseParallelJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_parallelJoint, SetParallel, PutParallel );
}

void CaseDistanceJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_distanceJoint, SetDistance, PutDistance );
}

void CaseMotorJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_motorJoint, SetMotor, PutMotor );
}

void CasePrismaticJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_prismaticJoint, SetPrismatic, PutPrismatic );
}

void CaseRevoluteJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_revoluteJoint, SetRevolute, PutRevolute );
}

void CaseSphericalJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_sphericalJoint, SetSpherical, PutSpherical );
}

void CaseWeldJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_weldJoint, SetWeld, PutWeld );
}

void CaseWheelJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_wheelJoint, SetWheel, PutWheel );
}

void CaseMoverJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_moverJoint, SetMover, PutMover );
}

void CasePogoJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_pogoJoint, SetPogo, PutPogo );
}

void CaseMotionLockJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_motionLockJoint, SetMotionLock, PutMotionLock );
}

void CaseTireJoint( Writer* w, Random* r )
{
	CaseJoint( w, r, b3_tireJoint, SetTire, PutTire );
}
