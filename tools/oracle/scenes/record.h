#pragma once

#include "../scene_joints.h"

// From here on, what the code of a scene calls goes to a file.
void StartRecording( const char* path, const char* name );

// Ends it, and destroys the world.
void StopRecording( b3WorldId world );

// Of the bodies there are, in the order in which they were made.
uint32_t RecordedHash( void );

// Makes a joint of any kind.
b3JointId RecordJoint( b3WorldId world, b3JointType kind, const JointDefs* def );

// Changes something in a joint, by the name that it has in ../scene_joints.c.
void SetJoint( b3JointId joint, const char* what, const float* f );
