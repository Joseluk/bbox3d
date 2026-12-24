#include "random.h"

#include <math.h>
#include <string.h>

static float FromBits( uint32_t bits )
{
	float f;
	memcpy( &f, &bits, 4 );
	return f;
}

Random RandomFor( uint64_t seed, uint64_t input )
{
	Random r = { seed * 0xD1342543DE82EF95ull + input };
	r.state = RandomU64( &r );
	return r;
}

uint64_t RandomU64( Random* r )
{
	r->state += 0x9E3779B97F4A7C15ull;
	uint64_t z = r->state;
	z = ( z ^ ( z >> 30 ) ) * 0xBF58476D1CE4E5B9ull;
	z = ( z ^ ( z >> 27 ) ) * 0x94D049BB133111EBull;
	return z ^ ( z >> 31 );
}

uint32_t RandomU32( Random* r )
{
	return (uint32_t)( RandomU64( r ) >> 32 );
}

uint32_t RandomBelow( Random* r, uint32_t n )
{
	return RandomU32( r ) % n;
}

float RandomUnit( Random* r )
{
	return (float)( RandomU32( r ) >> 8 ) * 0x1p-24f;
}

float RandomRange( Random* r, float lo, float hi )
{
	float span = hi - lo;
	float part = span * RandomUnit( r );
	return lo + part;
}

b3Vec3 RandomVec3In( Random* r, float lo, float hi )
{
	b3Vec3 v;
	v.x = RandomRange( r, lo, hi );
	v.y = RandomRange( r, lo, hi );
	v.z = RandomRange( r, lo, hi );
	return v;
}

b3Quat RandomRotation( Random* r )
{
	float x = RandomRange( r, -1.0f, 1.0f );
	float y = RandomRange( r, -1.0f, 1.0f );
	float z = RandomRange( r, -1.0f, 1.0f );
	float s = RandomRange( r, -1.0f, 1.0f );
	float length = sqrtf( ( ( x * x + y * y ) + z * z ) + s * s );
	if ( length < 0.01f )
	{
		return (b3Quat){ { 0.0f, 0.0f, 0.0f }, 1.0f };
	}
	return (b3Quat){ { x / length, y / length, z / length }, s / length };
}

float RandomFinite( Random* r )
{
	static const uint32_t special[16] = {
		0x00000000, 0x80000000, 0x3F800000, 0xBF800000, // 0, -0, 1, -1
		0x00000001, 0x80000001, 0x007FFFFF, 0x00800000, // the least, minus that, the largest denormal, the least normal
		0x7F7FFFFF, 0xFF7FFFFF, 0x34000000, 0x3F7FFFFF, // the largest, minus that, epsilon, just under 1
		0x3F800001, 0x3F000000, 0x40490FDB, 0x3FC90FDB, // just over 1, a half, pi, pi / 2
	};
	uint32_t how = RandomBelow( r, 8 );
	uint32_t bits = RandomU32( r );
	switch ( how )
	{
		case 0:
			return FromBits( special[bits & 15] );
		case 1:
			// Any size.
			return FromBits( ( bits & 0x7F800000 ) == 0x7F800000 ? bits & 0xBFFFFFFF : bits );
		case 2:
			// Whole, and small.
			return (float)(int32_t)( bits % 33 ) - 16.0f;
		case 3:
		case 4:
			return ( (float)( bits >> 8 ) * 0x1p-23f - 1.0f ) * 1000.0f;
		default:
			return (float)( bits >> 8 ) * 0x1p-23f - 1.0f;
	}
}

b3Vec3 RandomFiniteVec3( Random* r )
{
	b3Vec3 v;
	v.x = RandomFinite( r );
	v.y = RandomFinite( r );
	v.z = RandomFinite( r );
	return v;
}

float RandomAny( Random* r )
{
	static const uint32_t special[4] = { 0x7F800000, 0xFF800000, 0x7FC00000, 0xFFC00000 };
	uint32_t how = RandomBelow( r, 16 );
	if ( how == 0 )
	{
		return FromBits( special[RandomBelow( r, 4 )] );
	}
	if ( how == 1 )
	{
		return FromBits( RandomU32( r ) );
	}
	return RandomFinite( r );
}
