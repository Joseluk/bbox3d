#pragma once

#include "stream.h"

#include "box3d/box3d.h"

// All that is known of the contacts of the shapes that are meshes. If there are many, only in some steps.
void PutManifolds( Writer* w, const b3ShapeId* shapes, int count, int step );

// One of a mesh.
void PutSurfaceManifold( Writer* w, const b3Manifold* m );
