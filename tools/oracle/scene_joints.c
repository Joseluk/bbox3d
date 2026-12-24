#include "scene_joints.h"

#include <stddef.h>
#include <string.h>

#define BASE( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3JointDef, FIELD ) }

const Key g_jointKeys[] = {
	BASE( "frame-a", 'f', 7, localFrameA ),
	BASE( "frame-b", 'f', 7, localFrameB ),
	BASE( "force-threshold", 'f', 1, forceThreshold ),
	BASE( "torque-threshold", 'f', 1, torqueThreshold ),
	BASE( "constraint-hertz", 'f', 1, constraintHertz ),
	BASE( "constraint-damping", 'f', 1, constraintDampingRatio ),
	BASE( "collide", 'b', 1, collideConnected ),
	{ 0 },
};

#define KEY( KIND, NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3##KIND##JointDef, FIELD ) }

static const Key s_filterKeys[] = { { 0 } };

static const Key s_parallelKeys[] = {
	KEY( Parallel, "hertz", 'f', 1, hertz ),
	KEY( Parallel, "damping", 'f', 1, dampingRatio ),
	KEY( Parallel, "max-torque", 'f', 1, maxTorque ),
	{ 0 },
};

static const Key s_distanceKeys[] = {
	KEY( Distance, "length", 'f', 1, length ),
	KEY( Distance, "spring", 'b', 1, enableSpring ),
	KEY( Distance, "lower-force", 'f', 1, lowerSpringForce ),
	KEY( Distance, "upper-force", 'f', 1, upperSpringForce ),
	KEY( Distance, "hertz", 'f', 1, hertz ),
	KEY( Distance, "damping", 'f', 1, dampingRatio ),
	KEY( Distance, "limit", 'b', 1, enableLimit ),
	KEY( Distance, "min", 'f', 1, minLength ),
	KEY( Distance, "max", 'f', 1, maxLength ),
	KEY( Distance, "motor", 'b', 1, enableMotor ),
	KEY( Distance, "max-motor-force", 'f', 1, maxMotorForce ),
	KEY( Distance, "motor-speed", 'f', 1, motorSpeed ),
	{ 0 },
};

static const Key s_motorKeys[] = {
	KEY( Motor, "velocity", 'f', 3, linearVelocity ),
	KEY( Motor, "max-velocity-force", 'f', 1, maxVelocityForce ),
	KEY( Motor, "spin", 'f', 3, angularVelocity ),
	KEY( Motor, "max-velocity-torque", 'f', 1, maxVelocityTorque ),
	KEY( Motor, "hertz", 'f', 1, linearHertz ),
	KEY( Motor, "damping", 'f', 1, linearDampingRatio ),
	KEY( Motor, "max-spring-force", 'f', 1, maxSpringForce ),
	KEY( Motor, "spin-hertz", 'f', 1, angularHertz ),
	KEY( Motor, "spin-damping", 'f', 1, angularDampingRatio ),
	KEY( Motor, "max-spring-torque", 'f', 1, maxSpringTorque ),
	{ 0 },
};

static const Key s_prismaticKeys[] = {
	KEY( Prismatic, "spring", 'b', 1, enableSpring ),
	KEY( Prismatic, "hertz", 'f', 1, hertz ),
	KEY( Prismatic, "damping", 'f', 1, dampingRatio ),
	KEY( Prismatic, "target", 'f', 1, targetTranslation ),
	KEY( Prismatic, "limit", 'b', 1, enableLimit ),
	KEY( Prismatic, "lower", 'f', 1, lowerTranslation ),
	KEY( Prismatic, "upper", 'f', 1, upperTranslation ),
	KEY( Prismatic, "motor", 'b', 1, enableMotor ),
	KEY( Prismatic, "max-motor-force", 'f', 1, maxMotorForce ),
	KEY( Prismatic, "motor-speed", 'f', 1, motorSpeed ),
	{ 0 },
};

static const Key s_revoluteKeys[] = {
	KEY( Revolute, "target", 'f', 1, targetAngle ),
	KEY( Revolute, "spring", 'b', 1, enableSpring ),
	KEY( Revolute, "hertz", 'f', 1, hertz ),
	KEY( Revolute, "damping", 'f', 1, dampingRatio ),
	KEY( Revolute, "max-spring-torque", 'f', 1, maxSpringTorque ),
	KEY( Revolute, "limit", 'b', 1, enableLimit ),
	KEY( Revolute, "lower", 'f', 1, lowerAngle ),
	KEY( Revolute, "upper", 'f', 1, upperAngle ),
	KEY( Revolute, "motor", 'b', 1, enableMotor ),
	KEY( Revolute, "max-motor-torque", 'f', 1, maxMotorTorque ),
	KEY( Revolute, "motor-speed", 'f', 1, motorSpeed ),
	{ 0 },
};

static const Key s_sphericalKeys[] = {
	KEY( Spherical, "spring", 'b', 1, enableSpring ),
	KEY( Spherical, "hertz", 'f', 1, hertz ),
	KEY( Spherical, "damping", 'f', 1, dampingRatio ),
	KEY( Spherical, "target", 'f', 4, targetRotation ),
	KEY( Spherical, "cone-limit", 'b', 1, enableConeLimit ),
	KEY( Spherical, "cone", 'f', 1, coneAngle ),
	KEY( Spherical, "twist-limit", 'b', 1, enableTwistLimit ),
	KEY( Spherical, "lower", 'f', 1, lowerTwistAngle ),
	KEY( Spherical, "upper", 'f', 1, upperTwistAngle ),
	KEY( Spherical, "motor", 'b', 1, enableMotor ),
	KEY( Spherical, "max-motor-torque", 'f', 1, maxMotorTorque ),
	KEY( Spherical, "motor-velocity", 'f', 3, motorVelocity ),
	{ 0 },
};

static const Key s_weldKeys[] = {
	KEY( Weld, "hertz", 'f', 1, linearHertz ),
	KEY( Weld, "spin-hertz", 'f', 1, angularHertz ),
	KEY( Weld, "damping", 'f', 1, linearDampingRatio ),
	KEY( Weld, "spin-damping", 'f', 1, angularDampingRatio ),
	{ 0 },
};

static const Key s_wheelKeys[] = {
	KEY( Wheel, "spring", 'b', 1, enableSuspensionSpring ),
	KEY( Wheel, "hertz", 'f', 1, suspensionHertz ),
	KEY( Wheel, "damping", 'f', 1, suspensionDampingRatio ),
	KEY( Wheel, "limit", 'b', 1, enableSuspensionLimit ),
	KEY( Wheel, "lower", 'f', 1, lowerSuspensionLimit ),
	KEY( Wheel, "upper", 'f', 1, upperSuspensionLimit ),
	KEY( Wheel, "spin", 'b', 1, enableSpinMotor ),
	KEY( Wheel, "max-spin-torque", 'f', 1, maxSpinTorque ),
	KEY( Wheel, "spin-speed", 'f', 1, spinSpeed ),
	KEY( Wheel, "steering", 'b', 1, enableSteering ),
	KEY( Wheel, "steering-hertz", 'f', 1, steeringHertz ),
	KEY( Wheel, "steering-damping", 'f', 1, steeringDampingRatio ),
	KEY( Wheel, "steering-angle", 'f', 1, targetSteeringAngle ),
	KEY( Wheel, "max-steering-torque", 'f', 1, maxSteeringTorque ),
	KEY( Wheel, "steering-limit", 'b', 1, enableSteeringLimit ),
	KEY( Wheel, "steering-lower", 'f', 1, lowerSteeringLimit ),
	KEY( Wheel, "steering-upper", 'f', 1, upperSteeringLimit ),
	{ 0 },
};

static const Key s_moverKeys[] = {
	KEY( Mover, "velocity", 'f', 3, linearVelocity ),
	KEY( Mover, "max-force", 'f', 1, maxForce ),
	{ 0 },
};

static const Key s_pogoKeys[] = {
	KEY( Pogo, "normal", 'f', 3, normal ),
	KEY( Pogo, "hertz", 'f', 1, hertz ),
	KEY( Pogo, "damping", 'f', 1, dampingRatio ),
	KEY( Pogo, "rest", 'f', 1, restLength ),
	KEY( Pogo, "max-tension", 'f', 1, maxTensionForce ),
	KEY( Pogo, "max-compression", 'f', 1, maxCompressionForce ),
	KEY( Pogo, "impulse", 'f', 1, impulse ),
	KEY( Pogo, "speed", 'f', 1, velocity ),
	{ 0 },
};

static const Key s_motionLockKeys[] = {
	KEY( MotionLock, "x", 'b', 1, lockLinearX ),
	KEY( MotionLock, "y", 'b', 1, lockLinearY ),
	KEY( MotionLock, "z", 'b', 1, lockLinearZ ),
	KEY( MotionLock, "xy", 'b', 1, lockAngularXY ),
	{ 0 },
};

static const Key s_tireKeys[] = {
	KEY( Tire, "normal", 'f', 3, normal ),
	KEY( Tire, "radius", 'f', 1, radius ),
	KEY( Tire, "half-width", 'f', 1, halfWidth ),
	KEY( Tire, "max-length", 'f', 1, maxSuspensionLength ),
	KEY( Tire, "rest", 'f', 1, restLength ),
	KEY( Tire, "hertz", 'f', 1, suspensionHertz ),
	KEY( Tire, "damping", 'f', 1, suspensionDampingRatio ),
	KEY( Tire, "bump-damping", 'f', 1, bumpDampingRatio ),
	KEY( Tire, "max-force", 'f', 1, maxSuspensionForce ),
	KEY( Tire, "stop-hertz", 'f', 1, bumpStopHertz ),
	KEY( Tire, "stop-damping", 'f', 1, bumpStopDampingRatio ),
	KEY( Tire, "lateral", 'f', 1, lateralFriction ),
	KEY( Tire, "rolling", 'f', 1, rollingFriction ),
	KEY( Tire, "resistance", 'f', 1, rollingResistance ),
	KEY( Tire, "brake", 'f', 1, brakeForce ),
	KEY( Tire, "height", 'f', 1, tireForceHeight ),
	KEY( Tire, "suspension-impulse", 'f', 1, suspensionImpulse ),
	KEY( Tire, "stop-impulse", 'f', 1, stopImpulse ),
	KEY( Tire, "lateral-impulse", 'f', 1, lateralImpulse ),
	KEY( Tire, "rolling-impulse", 'f', 1, rollingImpulse ),
	{ 0 },
};

// The two functions of each kind.
#define KIND( NAME, FIELD )                                                                                                          \
	static void Default##NAME( JointDefs* def )                                                                                      \
	{                                                                                                                                \
		def->FIELD = b3Default##NAME##JointDef();                                                                                    \
	}                                                                                                                                \
	static b3JointId Create##NAME( b3WorldId world, const JointDefs* def )                                                           \
	{                                                                                                                                \
		return b3Create##NAME##Joint( world, &def->FIELD );                                                                          \
	}
KIND( Parallel, parallel )
KIND( Distance, distance )
KIND( Filter, filter )
KIND( Motor, motor )
KIND( Prismatic, prismatic )
KIND( Revolute, revolute )
KIND( Spherical, spherical )
KIND( Weld, weld )
KIND( Wheel, wheel )
KIND( Mover, mover )
KIND( Pogo, pogo )
KIND( MotionLock, motionLock )
KIND( Tire, tire )

const JointKind g_jointKinds[] = {
	[b3_parallelJoint] = { "parallel", s_parallelKeys, DefaultParallel, CreateParallel },
	[b3_distanceJoint] = { "distance", s_distanceKeys, DefaultDistance, CreateDistance },
	[b3_filterJoint] = { "filter", s_filterKeys, DefaultFilter, CreateFilter },
	[b3_motorJoint] = { "motor", s_motorKeys, DefaultMotor, CreateMotor },
	[b3_prismaticJoint] = { "prismatic", s_prismaticKeys, DefaultPrismatic, CreatePrismatic },
	[b3_revoluteJoint] = { "revolute", s_revoluteKeys, DefaultRevolute, CreateRevolute },
	[b3_sphericalJoint] = { "spherical", s_sphericalKeys, DefaultSpherical, CreateSpherical },
	[b3_weldJoint] = { "weld", s_weldKeys, DefaultWeld, CreateWeld },
	[b3_wheelJoint] = { "wheel", s_wheelKeys, DefaultWheel, CreateWheel },
	[b3_moverJoint] = { "mover", s_moverKeys, DefaultMover, CreateMover },
	[b3_pogoJoint] = { "pogo", s_pogoKeys, DefaultPogo, CreatePogo },
	[b3_motionLockJoint] = { "motion-lock", s_motionLockKeys, DefaultMotionLock, CreateMotionLock },
	[b3_tireJoint] = { "tire", s_tireKeys, DefaultTire, CreateTire },
};

const JointKind* FindJointKind( const char* name )
{
	for ( size_t i = 0; i < sizeof( g_jointKinds ) / sizeof( g_jointKinds[0] ); ++i )
	{
		if ( strcmp( g_jointKinds[i].name, name ) == 0 )
		{
			return g_jointKinds + i;
		}
	}
	return NULL;
}

static b3Vec3 Vec( const float* f )
{
	return (b3Vec3){ f[0], f[1], f[2] };
}

static b3Transform Frame( const float* f )
{
	return (b3Transform){ Vec( f ), { Vec( f + 3 ), f[6] } };
}

// One for each name: the arguments are made of `f`.
#define SETTING( FUNCTION, ... )                                                                                                     \
	static void Set_##FUNCTION( b3JointId joint, const float* f )                                                                    \
	{                                                                                                                                \
		(void)f;                                                                                                                     \
		b3##FUNCTION( joint, ##__VA_ARGS__ );                                                                                        \
	}
SETTING( Joint_SetLocalFrameA, Frame( f ) )
SETTING( Joint_SetLocalFrameB, Frame( f ) )
SETTING( Joint_SetCollideConnected, f[0] != 0.0f )
SETTING( Joint_SetConstraintTuning, f[0], f[1] )
SETTING( Joint_SetForceThreshold, f[0] )
SETTING( Joint_SetTorqueThreshold, f[0] )
SETTING( Joint_WakeBodies )
SETTING( ParallelJoint_SetSpringHertz, f[0] )
SETTING( ParallelJoint_SetSpringDampingRatio, f[0] )
SETTING( ParallelJoint_SetMaxTorque, f[0] )
SETTING( DistanceJoint_SetLength, f[0] )
SETTING( MotorJoint_SetLinearVelocity, Vec( f ) )
SETTING( PrismaticJoint_SetMotorSpeed, f[0] )
SETTING( RevoluteJoint_SetSpringHertz, f[0] )
SETTING( RevoluteJoint_SetSpringDampingRatio, f[0] )
SETTING( RevoluteJoint_SetMotorSpeed, f[0] )
SETTING( RevoluteJoint_SetMaxMotorTorque, f[0] )
SETTING( SphericalJoint_SetSpringHertz, f[0] )
SETTING( SphericalJoint_SetSpringDampingRatio, f[0] )
SETTING( SphericalJoint_SetMotorVelocity, Vec( f ) )
SETTING( SphericalJoint_SetMaxMotorTorque, f[0] )
SETTING( WeldJoint_SetLinearHertz, f[0] )
SETTING( WheelJoint_SetTargetSteeringAngle, f[0] )
SETTING( MoverJoint_SetLinearVelocity, Vec( f ) )
SETTING( PogoJoint_SetRestLength, f[0] )
SETTING( MotionLockJoint_EnableLinearLock, 1, f[0] != 0.0f )
SETTING( TireJoint_SetContact, Vec( f ), Vec( f + 3 ) )
SETTING( TireJoint_SetBrakeForce, f[0] )

static const JointSetting s_settings[] = {
	{ "frame-a", 7, Set_Joint_SetLocalFrameA },
	{ "frame-b", 7, Set_Joint_SetLocalFrameB },
	{ "collide", 1, Set_Joint_SetCollideConnected },
	{ "tuning", 2, Set_Joint_SetConstraintTuning },
	{ "force-threshold", 1, Set_Joint_SetForceThreshold },
	{ "torque-threshold", 1, Set_Joint_SetTorqueThreshold },
	{ "wake", 0, Set_Joint_WakeBodies },
	{ "parallel-hertz", 1, Set_ParallelJoint_SetSpringHertz },
	{ "parallel-damping", 1, Set_ParallelJoint_SetSpringDampingRatio },
	{ "parallel-torque", 1, Set_ParallelJoint_SetMaxTorque },
	{ "distance-length", 1, Set_DistanceJoint_SetLength },
	{ "motor-velocity", 3, Set_MotorJoint_SetLinearVelocity },
	{ "prismatic-speed", 1, Set_PrismaticJoint_SetMotorSpeed },
	{ "revolute-hertz", 1, Set_RevoluteJoint_SetSpringHertz },
	{ "revolute-damping", 1, Set_RevoluteJoint_SetSpringDampingRatio },
	{ "revolute-speed", 1, Set_RevoluteJoint_SetMotorSpeed },
	{ "revolute-torque", 1, Set_RevoluteJoint_SetMaxMotorTorque },
	{ "spherical-hertz", 1, Set_SphericalJoint_SetSpringHertz },
	{ "spherical-damping", 1, Set_SphericalJoint_SetSpringDampingRatio },
	{ "spherical-velocity", 3, Set_SphericalJoint_SetMotorVelocity },
	{ "spherical-torque", 1, Set_SphericalJoint_SetMaxMotorTorque },
	{ "weld-hertz", 1, Set_WeldJoint_SetLinearHertz },
	{ "wheel-angle", 1, Set_WheelJoint_SetTargetSteeringAngle },
	{ "mover-velocity", 3, Set_MoverJoint_SetLinearVelocity },
	{ "pogo-length", 1, Set_PogoJoint_SetRestLength },
	{ "lock-y", 1, Set_MotionLockJoint_EnableLinearLock },
	{ "tire-contact", 6, Set_TireJoint_SetContact },
	{ "tire-brake", 1, Set_TireJoint_SetBrakeForce },
};

const JointSetting* FindJointSetting( const char* name )
{
	for ( size_t i = 0; i < sizeof( s_settings ) / sizeof( s_settings[0] ); ++i )
	{
		if ( strcmp( s_settings[i].name, name ) == 0 )
		{
			return s_settings + i;
		}
	}
	return NULL;
}
