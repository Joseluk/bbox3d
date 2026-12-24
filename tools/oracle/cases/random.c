// The random numbers themselves, and the arithmetic that everything rests on. If this differs, nothing else means anything.
#include "../random.h"
#include "../stream.h"

#include <math.h>

void CaseRandom( Writer* w, Random* r )
{
	Begin( w, "numbers" );
	PutU64( w, "u64", RandomU64( r ) );
	PutU32( w, "u32", RandomU32( r ) );
	PutU32( w, "below", RandomBelow( r, 1000 ) );
	PutF32( w, "unit", RandomUnit( r ) );
	PutF32( w, "range", RandomRange( r, -10.0f, 30.0f ) );
	PutVec3( w, "vec3", RandomVec3In( r, -1.0f, 1.0f ) );
	PutQuat( w, "rotation", RandomRotation( r ) );
	PutVec3( w, "finite", RandomFiniteVec3( r ) );
	End( w );

	float a = RandomAny( r );
	float b = RandomAny( r );
	Begin( w, "arithmetic" );
	PutF32( w, "a", a );
	PutF32( w, "b", b );
	PutF32( w, "sum", a + b );
	PutF32( w, "difference", a - b );
	PutF32( w, "product", a * b );
	PutF32( w, "quotient", a / b );
	PutF32( w, "root", sqrtf( a ) );
	PutBool( w, "less", a < b );
	PutBool( w, "equal", a == b );
	End( w );
}
