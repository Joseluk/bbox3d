// The joints of a scene: how each kind is written and made, and what can be changed in one between steps.
#pragma once

#include "scene.h"

typedef union JointDefs
{
	// Every definition begins with it.
	b3JointDef base;
	b3ParallelJointDef parallel;
	b3DistanceJointDef distance;
	b3FilterJointDef filter;
	b3MotorJointDef motor;
	b3PrismaticJointDef prismatic;
	b3RevoluteJointDef revolute;
	b3SphericalJointDef spherical;
	b3WeldJointDef weld;
	b3WheelJointDef wheel;
	b3MoverJointDef mover;
	b3PogoJointDef pogo;
	b3MotionLockJointDef motionLock;
	b3TireJointDef tire;
} JointDefs;

typedef struct JointKind
{
	const char* name;
	const Key* keys;
	void ( *defaults )( JointDefs* def );
	b3JointId ( *create )( b3WorldId world, const JointDefs* def );
} JointKind;

// By b3JointType.
extern const JointKind g_jointKinds[];
extern const Key g_jointKeys[];

// Null if there is none with this name.
const JointKind* FindJointKind( const char* name );

typedef struct JointSetting
{
	const char* name;
	int count;
	// A flag is 0 or 1.
	void ( *set )( b3JointId joint, const float* f );
} JointSetting;

// Null if there is none with this name.
const JointSetting* FindJointSetting( const char* name );
