// Joints at random, for scenes and for cases. pkg/bbox3d-parity/joints.blood makes the same ones.
#pragma once

#include "random.h"
#include "scene_joints.h"

// Mostly near the middle of a body, and turned any way.
b3Transform RandomJointFrame( Random* r );

// All that a joint of this kind is made with. A tame one leaves out what makes a world run away.
void RandomJoint( Random* r, b3JointType kind, b3BodyId a, b3BodyId b, bool tame, JointDefs* out );

bool RunsAway( b3WorldId world );
