// Meshes at random. pkg/bbox3d-parity/meshes.blood makes the same ones.
#pragma once

#include "random.h"

#include "box3d/collision.h"

#define MOST_VERTICES 1024
#define MOST_TRIANGLES 512

// What a mesh is made of.
typedef struct MeshSource
{
	b3Vec3 vertices[MOST_VERTICES];
	int32_t indices[3 * MOST_TRIANGLES];
	uint8_t materials[MOST_TRIANGLES];
	b3MeshDef def;
} MeshSource;

// Flat ones, waves, rings, boxes from outside and inside, uneven ground with holes and with triangles that face the wrong way, folds, long thin
// triangles, and triangles between any vertices. NULL if Box3D makes no mesh of it.
b3MeshData* RandomMesh( Random* r );

// None, the same along every axis, or not, and mirrored in some.
b3Vec3 RandomScale( Random* r );
