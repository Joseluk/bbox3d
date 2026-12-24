// What the sensors of a world tell after a step, for scenes and for cases.
#pragma once

#include "stream.h"

#include "box3d/box3d.h"

// The events, and then who is in each of the shapes that is a sensor and still there.
void PutSensors( Writer* w, b3WorldId world, const b3ShapeId* shapes, int count );
