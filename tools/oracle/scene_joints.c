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

#define REVOLUTE( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3RevoluteJointDef, FIELD ) }
#define SPHERICAL( NAME, TYPE, COUNT, FIELD ) { NAME, TYPE, COUNT, offsetof( b3SphericalJointDef, FIELD ) }

static const Key s_noKeys[] = { { 0 } };

static const Key s_revoluteKeys[] = {
	REVOLUTE( "target", 'f', 1, targetAngle ),
	REVOLUTE( "spring", 'b', 1, enableSpring ),
	REVOLUTE( "hertz", 'f', 1, hertz ),
	REVOLUTE( "damping", 'f', 1, dampingRatio ),
	REVOLUTE( "max-spring-torque", 'f', 1, maxSpringTorque ),
	REVOLUTE( "limit", 'b', 1, enableLimit ),
	REVOLUTE( "lower", 'f', 1, lowerAngle ),
	REVOLUTE( "upper", 'f', 1, upperAngle ),
	REVOLUTE( "motor", 'b', 1, enableMotor ),
	REVOLUTE( "max-motor-torque", 'f', 1, maxMotorTorque ),
	REVOLUTE( "motor-speed", 'f', 1, motorSpeed ),
	{ 0 },
};

static const Key s_sphericalKeys[] = {
	SPHERICAL( "spring", 'b', 1, enableSpring ),
	SPHERICAL( "hertz", 'f', 1, hertz ),
	SPHERICAL( "damping", 'f', 1, dampingRatio ),
	SPHERICAL( "target", 'f', 4, targetRotation ),
	SPHERICAL( "cone-limit", 'b', 1, enableConeLimit ),
	SPHERICAL( "cone", 'f', 1, coneAngle ),
	SPHERICAL( "twist-limit", 'b', 1, enableTwistLimit ),
	SPHERICAL( "lower", 'f', 1, lowerTwistAngle ),
	SPHERICAL( "upper", 'f', 1, upperTwistAngle ),
	SPHERICAL( "motor", 'b', 1, enableMotor ),
	SPHERICAL( "max-motor-torque", 'f', 1, maxMotorTorque ),
	SPHERICAL( "motor-velocity", 'f', 3, motorVelocity ),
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
	[b3_filterJoint] = { "filter", s_noKeys, DefaultFilter, CreateFilter },
	[b3_revoluteJoint] = { "revolute", s_revoluteKeys, DefaultRevolute, CreateRevolute },
	[b3_sphericalJoint] = { "spherical", s_sphericalKeys, DefaultSpherical, CreateSpherical },
};

const JointKind* FindJointKind( const char* name )
{
	for ( size_t i = 0; i < sizeof( g_jointKinds ) / sizeof( g_jointKinds[0] ); ++i )
	{
		if ( g_jointKinds[i].name != NULL && strcmp( g_jointKinds[i].name, name ) == 0 )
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
SETTING( RevoluteJoint_SetSpringHertz, f[0] )
SETTING( RevoluteJoint_SetSpringDampingRatio, f[0] )
SETTING( RevoluteJoint_SetTargetAngle, f[0] )
SETTING( RevoluteJoint_SetLimits, f[0], f[1] )
SETTING( RevoluteJoint_EnableMotor, f[0] != 0.0f )
SETTING( RevoluteJoint_SetMotorSpeed, f[0] )
SETTING( RevoluteJoint_SetMaxMotorTorque, f[0] )
SETTING( SphericalJoint_SetSpringHertz, f[0] )
SETTING( SphericalJoint_SetSpringDampingRatio, f[0] )
SETTING( SphericalJoint_SetConeLimit, f[0] )
SETTING( SphericalJoint_SetMotorVelocity, Vec( f ) )
SETTING( SphericalJoint_SetMaxMotorTorque, f[0] )

static const JointSetting s_settings[] = {
	{ "frame-a", 7, Set_Joint_SetLocalFrameA },
	{ "frame-b", 7, Set_Joint_SetLocalFrameB },
	{ "collide", 1, Set_Joint_SetCollideConnected },
	{ "tuning", 2, Set_Joint_SetConstraintTuning },
	{ "force-threshold", 1, Set_Joint_SetForceThreshold },
	{ "torque-threshold", 1, Set_Joint_SetTorqueThreshold },
	{ "wake", 0, Set_Joint_WakeBodies },
	{ "revolute-hertz", 1, Set_RevoluteJoint_SetSpringHertz },
	{ "revolute-damping", 1, Set_RevoluteJoint_SetSpringDampingRatio },
	{ "revolute-target", 1, Set_RevoluteJoint_SetTargetAngle },
	{ "revolute-limits", 2, Set_RevoluteJoint_SetLimits },
	{ "revolute-motor", 1, Set_RevoluteJoint_EnableMotor },
	{ "revolute-speed", 1, Set_RevoluteJoint_SetMotorSpeed },
	{ "revolute-torque", 1, Set_RevoluteJoint_SetMaxMotorTorque },
	{ "spherical-hertz", 1, Set_SphericalJoint_SetSpringHertz },
	{ "spherical-damping", 1, Set_SphericalJoint_SetSpringDampingRatio },
	{ "spherical-cone", 1, Set_SphericalJoint_SetConeLimit },
	{ "spherical-velocity", 3, Set_SphericalJoint_SetMotorVelocity },
	{ "spherical-torque", 1, Set_SphericalJoint_SetMaxMotorTorque },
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
