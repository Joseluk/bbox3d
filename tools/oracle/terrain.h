// Height fields and compounds at random. pkg/bbox3d-parity/terrain.blood makes the same ones.
#pragma once

#include "random.h"

#include "box3d/collision.h"

#define MOST_POINTS 16

// What a height field is made of.
typedef struct FieldSource
{
	float heights[MOST_POINTS * MOST_POINTS];
	uint8_t materials[MOST_POINTS * MOST_POINTS];
	b3HeightFieldDef def;
} FieldSource;

// Flat ground, waves, rubble, stairs, and spikes; with holes and materials or without, at any scale, facing up or down, and some with heights outside of
// their range or with no range at all.
b3HeightFieldData* RandomField( Random* r );

// Capsules, hulls, meshes and spheres in one place, some of them alike, with few materials or many. Now and then a crowd of small ones. Never NULL.
b3CompoundData* RandomCompound( Random* r );
