// The random numbers that inputs are made of. pkg/bbox3d-parity/random.blood makes the same ones.
#pragma once

#include "box3d/math_functions.h"

#include <stdint.h>

// SplitMix64.
typedef struct Random
{
	uint64_t state;
} Random;

// Each input has numbers of its own, so that one can be made again without those before it.
Random RandomFor( uint64_t seed, uint64_t input );

uint64_t RandomU64( Random* r );
uint32_t RandomU32( Random* r );

// In [0, n).
uint32_t RandomBelow( Random* r, uint32_t n );

// In [0, 1), with 24 bits.
float RandomUnit( Random* r );

// lo + (hi - lo) * unit.
float RandomRange( Random* r, float lo, float hi );
b3Vec3 RandomVec3In( Random* r, float lo, float hi );

// A rotation: four numbers in [-1, 1) made one long, or none if they are too short for that.
b3Quat RandomRotation( Random* r );

// Awkward ones: zeros, ones, denormals, the largest, whole numbers, any size of either sign. Never infinite, nor NaN.
float RandomFinite( Random* r );
b3Vec3 RandomFiniteVec3( Random* r );

// The same, and also infinities, NaN, and any bits at all.
float RandomAny( Random* r );
