// The mathematics: every function of math_functions.h and math_internal.h, but for those that only put others together.
// A quarter of the inputs has any numbers at all, a quarter awkward ones, and the rest are like those of a game.
#include "../random.h"
#include "../stream.h"

#include "aabb.h"
#include "math_internal.h"
#include "simd.h"

static uint32_t s_how;

static void Choose( Random* r )
{
	s_how = RandomBelow( r, 4 );
}

static float Number( Random* r )
{
	return s_how == 0 ? RandomAny( r ) : s_how == 1 ? RandomFinite( r ) : RandomRange( r, -10.0f, 10.0f );
}

static b3Vec3 Vector( Random* r )
{
	b3Vec3 v;
	v.x = Number( r );
	v.y = Number( r );
	v.z = Number( r );
	return v;
}

static b3Quat Rotation( Random* r )
{
	if ( s_how == 0 )
	{
		b3Quat q;
		q.v = Vector( r );
		q.s = Number( r );
		return q;
	}
	return RandomRotation( r );
}

static b3Transform Frame( Random* r )
{
	b3Transform t;
	t.p = Vector( r );
	t.q = Rotation( r );
	return t;
}

static b3Matrix3 Matrix( Random* r )
{
	b3Matrix3 m;
	m.cx = Vector( r );
	m.cy = Vector( r );
	m.cz = Vector( r );
	return m;
}

static b3AABB Box( Random* r )
{
	b3AABB a;
	a.lowerBound = Vector( r );
	a.upperBound = Vector( r );
	// One in four stays as it came, and may be inside out.
	if ( RandomBelow( r, 4 ) != 0 )
	{
		b3Vec3 lower = b3Min( a.lowerBound, a.upperBound );
		a.upperBound = b3Max( a.lowerBound, a.upperBound );
		a.lowerBound = lower;
	}
	return a;
}

// Another vector, that now and then is the same one, its opposite or nearly along it.
static b3Vec3 Near( Random* r, b3Vec3 v )
{
	switch ( RandomBelow( r, 8 ) )
	{
		case 0:
			return v;
		case 1:
			return b3Neg( v );
		case 2:
			return b3MulAdd( v, 1.0e-4f, Vector( r ) );
		default:
			return Vector( r );
	}
}

void CaseScalar( Writer* w, Random* r )
{
	Choose( r );
	float a = Number( r );
	float b = Number( r );
	float c = Number( r );
	float d = Number( r );
	Begin( w, "scalar" );
	PutF32( w, "a", a );
	PutF32( w, "b", b );
	PutF32( w, "c", c );
	PutF32( w, "min", b3MinFloat( a, b ) );
	PutF32( w, "max", b3MaxFloat( a, b ) );
	PutF32( w, "abs", b3AbsFloat( a ) );
	PutF32( w, "clamp", b3ClampFloat( a, b, c ) );
	PutF32( w, "lerp", b3LerpFloat( a, b, c ) );
	PutF32( w, "atan2", b3Atan2( a, b ) );
	PutF32( w, "unwind", b3UnwindAngle( a ) );
	b3CosSin cs = b3ComputeCosSin( a );
	PutF32( w, "cosine", cs.cosine );
	PutF32( w, "sine", cs.sine );
	PutF32( w, "spring", b3SpringDamper( a, b, c, d, 0.25f ) );
	PutBool( w, "valid", b3IsValidFloat( a ) );
	End( w );

	b3Vec2 u = { a, b };
	b3Vec2 v = { c, d };
	b3Matrix2 m = { u, v };
	b3Vec2 x = { Number( r ), 0.5f };
	Begin( w, "plane vectors" );
	PutF32( w, "length", b3Length2( u ) );
	PutF32( w, "cross", b3Cross2( u, v ) );
	PutF32( w, "distance", b3DistanceSquared2( u, v ) );
	PutVec2( w, "min", b3MinVec2( u, v ) );
	PutVec2( w, "max", b3MaxVec2( u, v ) );
	PutVec2( w, "mul add", b3MulAdd2( u, x.x, v ) );
	PutVec2( w, "mul sub", b3MulSub2( u, x.x, v ) );
	PutVec2( w, "solve", b3Solve2( m, x ) );
	b3Matrix2 inverse = b3Invert2( m );
	PutVec2( w, "inverse.cx", inverse.cx );
	PutVec2( w, "inverse.cy", inverse.cy );
	b3Matrix2 product = b3MulMM2( m, inverse );
	PutVec2( w, "product.cx", product.cx );
	PutVec2( w, "product.cy", product.cy );
	End( w );
}

void CaseVector( Writer* w, Random* r )
{
	Choose( r );
	b3Vec3 a = Vector( r );
	b3Vec3 b = Near( r, a );
	b3Vec3 c = Vector( r );
	float s = Number( r );
	float t = Number( r );
	float alpha = RandomUnit( r );
	Begin( w, "vector" );
	PutVec3( w, "a", a );
	PutVec3( w, "b", b );
	PutVec3( w, "c", c );
	PutF32( w, "dot", b3Dot( a, b ) );
	PutVec3( w, "cross", b3Cross( a, b ) );
	PutVec3( w, "modified cross", b3ModifiedCross( a, b ) );
	PutF32( w, "triple", b3ScalarTripleProduct( a, b, c ) );
	PutF32( w, "length", b3Length( a ) );
	PutF32( w, "distance", b3Distance( a, b ) );
	PutF32( w, "distance squared", b3DistanceSquared( a, b ) );
	PutVec3( w, "normal", b3Normalize( a ) );
	float length;
	PutVec3( w, "normal too", b3GetLengthAndNormalize( &length, a ) );
	PutF32( w, "its length", length );
	PutVec3( w, "perp", b3Perp( b3Normalize( a ) ) );
	PutVec3( w, "arbitrary perp", b3ArbitraryPerp( b3Normalize( a ) ) );
	PutBool( w, "normalized", b3IsNormalized( b3Normalize( a ) ) );
	PutVec3( w, "mul add", b3MulAdd( a, s, b ) );
	PutVec3( w, "mul sub", b3MulSub( a, s, b ) );
	PutVec3( w, "lerp", b3Lerp( a, b, alpha ) );
	PutVec3( w, "blend2", b3Blend2( s, a, t, b ) );
	PutVec3( w, "blend3", b3Blend3( s, a, t, b, alpha, c ) );
	PutVec3( w, "min", b3Min( a, b ) );
	PutVec3( w, "max", b3Max( a, b ) );
	PutVec3( w, "clamp", b3Clamp( a, b, c ) );
	PutVec3( w, "safe scale", b3SafeScale( a ) );
	PutVec3( w, "clamp length", b3ClampLength( a, t ) );
	PutI32( w, "major", b3MajorAxis( a ) );
	PutF32( w, "min element", b3MinElement( a ) );
	PutF32( w, "max element", b3MaxElement( a ) );
	PutBool( w, "valid", b3IsValidVec3( a ) );
	b3Plane plane = b3MakePlaneFromPoints( a, b, c );
	PutVec3( w, "plane.normal", plane.normal );
	PutF32( w, "plane.offset", plane.offset );
	PutBool( w, "plane valid", b3IsValidPlane( plane ) );
	b3Plane other = b3NormalizePlane( (b3Plane){ b, s } );
	PutVec3( w, "other.normal", other.normal );
	PutF32( w, "other.offset", other.offset );
	PutF32( w, "separation", b3PlaneSeparation( plane, b ) );
	PutF32( w, "volume", b3SignedVolume( a, b, c, b3MulSV( s, a ) ) );
	End( w );
}

void CaseRotation( Writer* w, Random* r )
{
	Choose( r );
	b3Transform a = Frame( r );
	b3Transform b = Frame( r );
	b3Vec3 v = Vector( r );
	b3Vec3 u = b3Normalize( Vector( r ) );
	b3Vec3 u2 = b3Normalize( Near( r, u ) );
	float angle = Number( r );
	float alpha = RandomUnit( r );
	Begin( w, "rotation" );
	PutTransform( w, "a", a );
	PutTransform( w, "b", b );
	PutVec3( w, "v", v );
	PutVec3( w, "rotate", b3RotateVector( a.q, v ) );
	PutVec3( w, "inv rotate", b3InvRotateVector( a.q, v ) );
	PutQuat( w, "mul", b3MulQuat( a.q, b.q ) );
	PutQuat( w, "inv mul", b3InvMulQuat( a.q, b.q ) );
	PutQuat( w, "normalize", b3NormalizeQuat( (b3Quat){ v, angle } ) );
	PutQuat( w, "axis angle", b3MakeQuatFromAxisAngle( u, angle ) );
	float radians;
	PutVec3( w, "axis", b3GetAxisAngle( &radians, a.q ) );
	PutF32( w, "radians", radians );
	PutF32( w, "angle", b3GetQuatAngle( a.q ) );
	b3Matrix3 m = b3MakeMatrixFromQuat( a.q );
	PutMatrix3( w, "matrix", m );
	PutQuat( w, "from matrix", b3MakeQuatFromMatrix( &m ) );
	PutQuat( w, "between", b3ComputeQuatBetweenUnitVectors( u, u2 ) );
	PutF32( w, "twist", b3GetTwistAngle( a.q ) );
	PutF32( w, "swing", b3GetSwingAngle( a.q ) );
	PutQuat( w, "nlerp", b3NLerp( a.q, b.q, alpha ) );
	PutQuat( w, "exponential", b3QuatFromExponentialMap( b3MulSV( RandomBelow( r, 2 ) == 0 ? 0.001f : 1.0f, v ) ) );
	PutQuat( w, "integrate", b3IntegrateRotation( a.q, v ) );
	PutVec3( w, "delta", b3DeltaQuatToRotation( a.q, b.q ) );
	PutBool( w, "valid", b3IsValidQuat( a.q ) );
	PutBool( w, "valid transform", b3IsValidTransform( a ) );
	End( w );

	b3WorldTransform wa = b3MakeWorldTransform( a );
	b3WorldTransform wb = b3MakeWorldTransform( b );
	b3Pos p = b3ToPos( v );
	Begin( w, "transform" );
	PutTransform( w, "mul", b3MulTransforms( a, b ) );
	PutTransform( w, "inv mul", b3InvMulTransforms( a, b ) );
	PutTransform( w, "invert", b3InvertTransform( a ) );
	PutVec3( w, "point", b3TransformPoint( a, v ) );
	PutVec3( w, "inv point", b3InvTransformPoint( a, v ) );
	PutVec3( w, "world point", b3ToVec3( b3TransformWorldPoint( wa, v ) ) );
	PutVec3( w, "inv world point", b3InvTransformWorldPoint( wa, p ) );
	b3WorldTransform product = b3MulWorldTransforms( wa, b );
	PutTransform( w, "world mul", b3ToRelativeTransform( product, b3Pos_zero ) );
	PutTransform( w, "world inv mul", b3InvMulWorldTransforms( wa, wb ) );
	PutTransform( w, "relative", b3ToRelativeTransform( wa, p ) );
	PutVec3( w, "lerp", b3ToVec3( b3LerpPosition( wa.p, wb.p, alpha ) ) );
	PutVec3( w, "offset", b3ToVec3( b3OffsetPos( wa.p, v ) ) );
	b3Plane plane = b3TransformPlane( a, (b3Plane){ u, angle } );
	PutVec3( w, "plane.normal", plane.normal );
	PutF32( w, "plane.offset", plane.offset );
	End( w );
}

void CaseMatrix( Writer* w, Random* r )
{
	Choose( r );
	b3Matrix3 a = Matrix( r );
	b3Matrix3 b = Matrix( r );
	// Now and then one with no inverse.
	if ( RandomBelow( r, 8 ) == 0 )
	{
		a.cz = b3Add( a.cx, a.cy );
	}
	b3Vec3 v = Vector( r );
	float s = Number( r );
	b3Transform t = Frame( r );
	Begin( w, "matrix" );
	PutMatrix3( w, "a", a );
	PutVec3( w, "v", v );
	PutF32( w, "det", b3Det( a ) );
	PutVec3( w, "mul vec", b3MulMV( a, v ) );
	PutMatrix3( w, "add", b3AddMM( a, b ) );
	PutMatrix3( w, "sub", b3SubMM( a, b ) );
	PutMatrix3( w, "scale", b3MulSM( s, a ) );
	PutMatrix3( w, "mul", b3MulMM( a, b ) );
	PutMatrix3( w, "invert", b3InvertMatrix( a ) );
	PutVec3( w, "solve", b3Solve3( a, v ) );
	PutF32( w, "row sum", b3MaxAbsRowSum( a ) );
	PutBool( w, "valid", b3IsValidMatrix3( a ) );
	End( w );

	Begin( w, "inertia" );
	PutMatrix3( w, "steiner", b3Steiner( s, v ) );
	PutMatrix3( w, "sphere", b3SphereInertia( s, v.x ) );
	PutMatrix3( w, "cylinder", b3CylinderInertia( s, v.x, v.y ) );
	PutMatrix3( w, "box", b3BoxInertia( s, v, a.cx ) );
	PutMatrix3( w, "rotated", b3RotateInertia( t.q, a ) );
	PutMatrix3( w, "transformed", b3TransformInertia( t, a, s ) );
	End( w );
}

void CaseBox( Writer* w, Random* r )
{
	Choose( r );
	b3AABB a = Box( r );
	b3AABB b = Box( r );
	b3Transform t = Frame( r );
	b3Vec3 p = Vector( r );
	b3Vec3 q = Near( r, p );
	float s = Number( r );
	Begin( w, "box" );
	PutAABB( w, "a", a );
	PutAABB( w, "b", b );
	PutBool( w, "contains", b3AABB_Contains( a, b ) );
	PutBool( w, "overlaps", b3AABB_Overlaps( a, b ) );
	PutF32( w, "area", b3AABB_Area( a ) );
	PutF32( w, "perimeter", b3Perimeter( a ) );
	PutVec3( w, "center", b3AABB_Center( a ) );
	PutVec3( w, "extents", b3AABB_Extents( a ) );
	PutAABB( w, "union", b3AABB_Union( a, b ) );
	PutAABB( w, "inflate", b3AABB_Inflate( a, s ) );
	b3AABB grown = a;
	PutBool( w, "enlarge", b3EnlargeAABB( &grown, b ) );
	PutAABB( w, "enlarged", grown );
	PutAABB( w, "transform", b3AABB_Transform( t, a ) );
	PutAABB( w, "offset", b3OffsetAABB( a, b3ToPos( p ) ) );
	PutAABB( w, "add point", b3AABB_AddPoint( a, p ) );
	b3Vec3 points[3] = { p, q, t.p };
	PutAABB( w, "of points", b3MakeAABB( points, 3, s ) );
	PutVec3( w, "closest", b3ClosestPointToAABB( p, a ) );
	PutVec3( w, "farthest", b3FarthestPointOnAABB( a, p ) );
	PutBool( w, "valid", b3IsValidAABB( a ) );
	PutBool( w, "bounded", b3IsBoundedAABB( a ) );
	PutBool( w, "sane", b3IsSaneAABB( a ) );
	float lower = -1.0f, upper = -1.0f;
	bool hit = b3RayCastAABB( a, p, q, &lower, &upper );
	PutBool( w, "ray", hit );
	PutF32( w, "ray.enter", hit ? lower : -1.0f );
	PutF32( w, "ray.leave", hit ? upper : -1.0f );
	End( w );
}

static void PutSegments( Writer* w, const char* kind, b3SegmentDistanceResult d )
{
	Begin( w, kind );
	PutVec3( w, "point1", d.point1 );
	PutF32( w, "fraction1", d.fraction1 );
	PutVec3( w, "point2", d.point2 );
	PutF32( w, "fraction2", d.fraction2 );
	PutBool( w, "within", b3IsWithinSegments( &d ) );
	End( w );
}

void CaseSegment( Writer* w, Random* r )
{
	Choose( r );
	b3Vec3 p1 = Vector( r );
	b3Vec3 d1 = Vector( r );
	b3Vec3 p2 = Near( r, p1 );
	b3Vec3 d2 = Near( r, d1 );
	// Now and then a segment that is nearly a point.
	uint32_t shape = RandomBelow( r, 8 );
	d1 = b3MulSV( shape == 0 || shape == 1 ? 1.0e-4f : 1.0f, d1 );
	d2 = b3MulSV( shape == 0 || shape == 2 ? 1.0e-4f : 1.0f, d2 );
	Begin( w, "segments" );
	PutVec3( w, "p1", p1 );
	PutVec3( w, "d1", d1 );
	PutVec3( w, "p2", p2 );
	PutVec3( w, "d2", d2 );
	PutVec3( w, "to segment", b3PointToSegmentDistance( p1, b3Add( p1, d1 ), p2 ) );
	b3Vec3 p = Vector( r );
	b3TrianglePoint t = b3ClosestPointOnTriangle( p1, b3Add( p1, d1 ), p2, p );
	PutVec3( w, "on triangle", t.point );
	PutU32( w, "feature", (uint32_t)t.feature );
	End( w );
	PutSegments( w, "segment distance", b3SegmentDistance( p1, b3Add( p1, d1 ), p2, b3Add( p2, d2 ) ) );
	PutSegments( w, "line distance", b3LineDistance( p1, d1, p2, d2 ) );
}

static b3V32 Load( b3Vec3 v )
{
	return b3LoadV( &v.x );
}

void CaseWide( Writer* w, Random* r )
{
	Choose( r );
	float f[7][8];
	for ( int i = 0; i < 7; ++i )
	{
		for ( int j = 0; j < 8; ++j )
		{
			f[i][j] = Number( r );
		}
	}
	float out[8][8];
	// Eight at once is only in the build for AVX2: twice four gives the same.
	for ( int half = 0; half < 8; half += 4 )
	{
		b3Vec3W4 a = b3LoadVW4( f[0] + half, f[1] + half, f[2] + half );
		b3Vec3W4 b = b3LoadVW4( f[3] + half, f[4] + half, f[5] + half );
		b3FloatW4 s = b3LoadW4( f[6] + half );
		b3Vec3W4 c = b3MulSubSVW4( b3MulAddSVW4( b3CrossW4( a, b ), s, a ), s, b );
		b3StoreVW4( out[0] + half, out[1] + half, out[2] + half, b3NegVW4( c ) );
		b3StoreW4( out[3] + half, b3DotW4( a, b ) );
		b3FloatW4 less = b3LessThanW4( a.X, b.X );
		b3StoreW4( out[4] + half, b3BlendW4( a.Y, b3SqrtW4( b.Y ), less ) );
		b3StoreW4( out[5] + half, b3MinW4( a.Z, b.Z ) );
		b3StoreW4( out[6] + half, b3MaxW4( b3AbsW4( a.Z ), b.Z ) );
		b3StoreW4( out[7] + half, b3Atan2W4( a.X, b.X ) );
	}
	for ( int j = 0; j < 8; ++j )
	{
		Begin( w, "lane" );
		PutVec3( w, "a", (b3Vec3){ f[0][j], f[1][j], f[2][j] } );
		PutVec3( w, "b", (b3Vec3){ f[3][j], f[4][j], f[5][j] } );
		PutVec3( w, "vector", (b3Vec3){ out[0][j], out[1][j], out[2][j] } );
		PutF32( w, "dot", out[3][j] );
		PutF32( w, "blend", out[4][j] );
		PutF32( w, "min", out[5][j] );
		PutF32( w, "max", out[6][j] );
		PutF32( w, "atan2", out[7][j] );
		End( w );
	}

	b3Vec3 v[5];
	for ( int j = 0; j < 5; ++j )
	{
		v[j] = (b3Vec3){ f[0][j], f[1][j], f[2][j] };
	}
	b3Vec3 half = b3Abs( v[1] );
	Begin( w, "bounds" );
	PutBool( w, "overlap", b3TestBoundsOverlap( Load( v[0] ), Load( v[1] ), Load( v[2] ), Load( v[3] ) ) );
	PutBool( w, "ray", b3TestBoundsRayOverlap( Load( v[0] ), Load( v[1] ), Load( v[2] ), Load( v[3] ) ) );
	PutBool( w, "triangle", b3TestBoundsTriangleOverlap( Load( v[0] ), Load( half ), Load( v[2] ), Load( v[3] ), Load( v[4] ) ) );
	PutF32( w, "hit", b3IntersectRayTriangle( Load( v[0] ), Load( v[1] ), Load( v[2] ), Load( v[3] ), Load( v[4] ) ) );
	End( w );
}
