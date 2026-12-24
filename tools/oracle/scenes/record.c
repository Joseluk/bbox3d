// Writes down what the code of a scene calls, as ../scene.h says, and calls Box3D. Each function here goes before one of its own.
#include "record.h"

#include "../scene.h"
#include "../scene_joints.h"
#include "../stream.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

static FILE* s_file;
static b3BodyId* s_bodies;
static int s_bodyCount;
static int s_shapeCount;
// By their own hash.
static uint64_t* s_hulls;
static int s_hullCount;
static int s_jointCount;

void StartRecording( const char* path, const char* name )
{
	s_file = fopen( path, "wb" );
	if ( s_file == NULL )
	{
		Fail( "cannot write %s", path );
	}
	s_bodyCount = 0;
	s_shapeCount = 0;
	s_jointCount = 0;
	s_hullCount = 0;
	fprintf( s_file, "# %s\n", name );
}

uint32_t RecordedHash( void )
{
	return HashBodies( s_bodies, s_bodyCount );
}

void StopRecording( b3WorldId world )
{
	fprintf( s_file, "end %08" PRIx32 "\n", RecordedHash() );
	if ( fclose( s_file ) != 0 )
	{
		Fail( "cannot write a scene" );
	}
	b3DestroyWorld( world );
}

static void Floats( const float* f, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		uint32_t bits;
		memcpy( &bits, f + i, 4 );
		fprintf( s_file, " %08" PRIx32, bits );
	}
}

static void Vec( b3Vec3 v )
{
	Floats( &v.x, 3 );
}

static void Quat( b3Quat q )
{
	Vec( q.v );
	Floats( &q.s, 1 );
}

static void Line( void )
{
	fputc( '\n', s_file );
}

// A number that goes in the user data, where 0 is nothing.
static int BodyNumber( b3BodyId id )
{
	return (int)(intptr_t)b3Body_GetUserData( id ) - 1;
}

b3WorldId Record_CreateWorld( const b3WorldDef* def )
{
	b3WorldDef defaults = b3DefaultWorldDef();
	fprintf( s_file, "world" );
	WriteKeys( s_file, g_worldKeys, def, &defaults );
	Line();
	return b3CreateWorld( def );
}

void Record_Step( b3WorldId world, float timeStep, int subStepCount )
{
	fprintf( s_file, "step" );
	Floats( &timeStep, 1 );
	fprintf( s_file, " %d\n", subStepCount );
	b3World_Step( world, timeStep, subStepCount );
}

void Record_SetGravity( b3WorldId world, b3Vec3 gravity )
{
	fprintf( s_file, "gravity" );
	Vec( gravity );
	Line();
	b3World_SetGravity( world, gravity );
}

void Record_EnableSleeping( b3WorldId world, bool flag )
{
	fprintf( s_file, "sleeping %d\n", flag );
	b3World_EnableSleeping( world, flag );
}

void Record_SetHitEventThreshold( b3WorldId world, float value )
{
	fprintf( s_file, "hit-threshold" );
	Floats( &value, 1 );
	Line();
	b3World_SetHitEventThreshold( world, value );
}

// A scene can say no filter for a query. One with a filter changes nothing in the world, so it is not written.
static bool IsPlain( b3QueryFilter filter )
{
	b3QueryFilter defaults = b3DefaultQueryFilter();
	return filter.categoryBits == defaults.categoryBits && filter.maskBits == defaults.maskBits;
}

b3RayResult Record_CastRayClosest( b3WorldId world, b3Pos origin, b3Vec3 translation, b3QueryFilter filter )
{
	if ( IsPlain( filter ) )
	{
		fprintf( s_file, "ray" );
		Vec( origin );
		Vec( translation );
		Line();
	}
	return b3World_CastRayClosest( world, origin, translation, filter );
}

b3TreeStats Record_OverlapAABB( b3WorldId world, b3AABB aabb, b3QueryFilter filter, b3OverlapResultFcn* fcn, void* context )
{
	if ( IsPlain( filter ) )
	{
		fprintf( s_file, "overlap" );
		Vec( aabb.lowerBound );
		Vec( aabb.upperBound );
		Line();
	}
	return b3World_OverlapAABB( world, aabb, filter, fcn, context );
}

b3TreeStats Record_CastShape( b3WorldId world, b3Pos origin, const b3ShapeProxy* proxy, b3Vec3 translation, b3QueryFilter filter,
							  b3CastResultFcn* fcn, void* context )
{
	// Nor can it say more than a sphere.
	bool sphere = proxy->count == 1 && b3LengthSquared( proxy->points[0] ) == 0.0f;
	if ( sphere && IsPlain( filter ) )
	{
		fprintf( s_file, "cast" );
		Vec( origin );
		Vec( translation );
		Floats( &proxy->radius, 1 );
		Line();
	}
	return b3World_CastShape( world, origin, proxy, translation, filter, fcn, context );
}

static int FindHull( const b3HullData* hull )
{
	for ( int i = s_hullCount - 1; i >= 0; --i )
	{
		if ( s_hulls[i] == hull->hash )
		{
			return i;
		}
	}
	return -1;
}

// Whether this one is new, and goes to the file.
static bool AddHull( const b3HullData* hull )
{
	if ( hull == NULL || FindHull( hull ) >= 0 )
	{
		return false;
	}
	s_hulls = realloc( s_hulls, ( s_hullCount + 1 ) * sizeof( uint64_t ) );
	s_hulls[s_hullCount++] = hull->hash;
	return true;
}

b3BoxHull Record_MakeTransformedBoxHull( float hx, float hy, float hz, b3Transform transform )
{
	b3BoxHull hull = b3MakeTransformedBoxHull( hx, hy, hz, transform );
	if ( AddHull( &hull.base ) )
	{
		fprintf( s_file, "box" );
		Vec( (b3Vec3){ hx, hy, hz } );
		Vec( transform.p );
		Quat( transform.q );
		Line();
	}
	return hull;
}

b3BoxHull Record_MakeOffsetBoxHull( float hx, float hy, float hz, b3Vec3 offset )
{
	return Record_MakeTransformedBoxHull( hx, hy, hz, (b3Transform){ offset, b3Quat_identity } );
}

b3BoxHull Record_MakeBoxHull( float hx, float hy, float hz )
{
	return Record_MakeTransformedBoxHull( hx, hy, hz, b3Transform_identity );
}

b3HullData* Record_CreateRock( float radius )
{
	b3HullData* hull = b3CreateRock( radius );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "rock" );
		Floats( &radius, 1 );
		Line();
	}
	return hull;
}

b3HullData* Record_CreateComplexHull( float radius )
{
	b3HullData* hull = b3CreateComplexHull( radius );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "complex" );
		Floats( &radius, 1 );
		Line();
	}
	return hull;
}

b3HullData* Record_CreateCylinder( float height, float radius, float yOffset, int sides )
{
	b3HullData* hull = b3CreateCylinder( height, radius, yOffset, sides );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "cylinder" );
		Vec( (b3Vec3){ height, radius, yOffset } );
		fprintf( s_file, " %d\n", sides );
	}
	return hull;
}

b3HullData* Record_CreateHull( const b3Vec3* points, int pointCount, int maxVertexCount )
{
	b3HullData* hull = b3CreateHull( points, pointCount, maxVertexCount );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "points %d %d", maxVertexCount, pointCount );
		for ( int i = 0; i < pointCount; ++i )
		{
			Vec( points[i] );
		}
		Line();
	}
	return hull;
}

b3BodyId Record_CreateBody( b3WorldId world, const b3BodyDef* def )
{
	b3BodyDef defaults = b3DefaultBodyDef();
	fprintf( s_file, "body" );
	WriteKeys( s_file, g_bodyKeys, def, &defaults );
	Line();
	b3BodyDef own = *def;
	own.userData = (void*)(intptr_t)( s_bodyCount + 1 );
	b3BodyId id = b3CreateBody( world, &own );
	s_bodies = realloc( s_bodies, ( s_bodyCount + 1 ) * sizeof( b3BodyId ) );
	s_bodies[s_bodyCount++] = id;
	return id;
}

static b3ShapeDef ShapeDef( const b3ShapeDef* def )
{
	b3ShapeDef defaults = b3DefaultShapeDef();
	if ( def->materialCount > 0 || def->enableCustomFiltering || def->enablePreSolveEvents )
	{
		Fail( "a scene cannot say this of a shape" );
	}
	WriteKeys( s_file, g_shapeKeys, def, &defaults );
	Line();
	b3ShapeDef own = *def;
	own.userData = (void*)(intptr_t)( ++s_shapeCount );
	return own;
}

b3ShapeId Record_CreateSphereShape( b3BodyId body, const b3ShapeDef* def, const b3Sphere* sphere )
{
	fprintf( s_file, "sphere %d", BodyNumber( body ) );
	Vec( sphere->center );
	Floats( &sphere->radius, 1 );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateSphereShape( body, &own, sphere );
}

b3ShapeId Record_CreateCapsuleShape( b3BodyId body, const b3ShapeDef* def, const b3Capsule* capsule )
{
	fprintf( s_file, "capsule %d", BodyNumber( body ) );
	Vec( capsule->center1 );
	Vec( capsule->center2 );
	Floats( &capsule->radius, 1 );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateCapsuleShape( body, &own, capsule );
}

b3ShapeId Record_CreateHullShape( b3BodyId body, const b3ShapeDef* def, const b3HullData* hull )
{
	int number = FindHull( hull );
	if ( number < 0 )
	{
		Fail( "a hull that was not made in a way that a scene can say" );
	}
	fprintf( s_file, "hull %d %d", BodyNumber( body ), number );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateHullShape( body, &own, hull );
}

void Record_DestroyBody( b3BodyId body )
{
	fprintf( s_file, "destroy %d\n", BodyNumber( body ) );
	b3DestroyBody( body );
}

void Record_DestroyShape( b3ShapeId shape, bool updateBodyMass )
{
	fprintf( s_file, "destroy-shape %d %d\n", (int)(intptr_t)b3Shape_GetUserData( shape ) - 1, updateBodyMass );
	b3DestroyShape( shape, updateBodyMass );
}

void Record_EnableSensorEvents( b3ShapeId shape, bool flag )
{
	fprintf( s_file, "sensor-events %d %d\n", (int)(intptr_t)b3Shape_GetUserData( shape ) - 1, flag );
	b3Shape_EnableSensorEvents( shape, flag );
}

void Record_SetTransform( b3BodyId body, b3Pos position, b3Quat rotation )
{
	fprintf( s_file, "move %d", BodyNumber( body ) );
	Vec( position );
	Quat( rotation );
	Line();
	b3Body_SetTransform( body, position, rotation );
}

void Record_SetTargetTransform( b3BodyId body, b3WorldTransform target, float timeStep, bool wake )
{
	fprintf( s_file, "target %d", BodyNumber( body ) );
	Vec( target.p );
	Quat( target.q );
	Floats( &timeStep, 1 );
	fprintf( s_file, " %d\n", wake );
	b3Body_SetTargetTransform( body, target, timeStep, wake );
}

void Record_SetLinearVelocity( b3BodyId body, b3Vec3 v )
{
	fprintf( s_file, "velocity %d", BodyNumber( body ) );
	Vec( v );
	Line();
	b3Body_SetLinearVelocity( body, v );
}

void Record_SetAngularVelocity( b3BodyId body, b3Vec3 v )
{
	fprintf( s_file, "spin %d", BodyNumber( body ) );
	Vec( v );
	Line();
	b3Body_SetAngularVelocity( body, v );
}

// The kinds of push: with a point, and without.
static void Push( const char* name, b3BodyId body, b3Vec3 v, const b3Pos* point, bool wake )
{
	fprintf( s_file, "%s %d", name, BodyNumber( body ) );
	Vec( v );
	if ( point != NULL )
	{
		Vec( *point );
	}
	fprintf( s_file, " %d\n", wake );
}

void Record_ApplyForce( b3BodyId body, b3Vec3 force, b3Pos point, bool wake )
{
	Push( "force", body, force, &point, wake );
	b3Body_ApplyForce( body, force, point, wake );
}

void Record_ApplyTorque( b3BodyId body, b3Vec3 torque, bool wake )
{
	Push( "torque", body, torque, NULL, wake );
	b3Body_ApplyTorque( body, torque, wake );
}

void Record_ApplyLinearImpulse( b3BodyId body, b3Vec3 impulse, b3Pos point, bool wake )
{
	Push( "impulse", body, impulse, &point, wake );
	b3Body_ApplyLinearImpulse( body, impulse, point, wake );
}

void Record_ApplyLinearImpulseToCenter( b3BodyId body, b3Vec3 impulse, bool wake )
{
	Push( "center-impulse", body, impulse, NULL, wake );
	b3Body_ApplyLinearImpulseToCenter( body, impulse, wake );
}

void Record_ApplyAngularImpulse( b3BodyId body, b3Vec3 impulse, bool wake )
{
	Push( "angular-impulse", body, impulse, NULL, wake );
	b3Body_ApplyAngularImpulse( body, impulse, wake );
}

void Record_SetAwake( b3BodyId body, bool awake )
{
	fprintf( s_file, "awake %d %d\n", BodyNumber( body ), awake );
	b3Body_SetAwake( body, awake );
}

void Record_Enable( b3BodyId body )
{
	fprintf( s_file, "enable %d 1\n", BodyNumber( body ) );
	b3Body_Enable( body );
}

void Record_Disable( b3BodyId body )
{
	fprintf( s_file, "enable %d 0\n", BodyNumber( body ) );
	b3Body_Disable( body );
}

void Record_SetType( b3BodyId body, b3BodyType type )
{
	fprintf( s_file, "type %d %d\n", BodyNumber( body ), type );
	b3Body_SetType( body, type );
}

void Record_SetMassData( b3BodyId body, b3MassData mass )
{
	fprintf( s_file, "mass %d", BodyNumber( body ) );
	Floats( &mass.mass, 1 );
	Vec( mass.center );
	Vec( mass.inertia.cx );
	Vec( mass.inertia.cy );
	Vec( mass.inertia.cz );
	Line();
	b3Body_SetMassData( body, mass );
}

static int JointNumber( b3JointId id )
{
	return (int)(intptr_t)b3Joint_GetUserData( id ) - 1;
}

b3JointId RecordJoint( b3WorldId world, b3JointType type, const JointDefs* def )
{
	const JointKind* kind = g_jointKinds + type;
	JointDefs defaults;
	kind->defaults( &defaults );
	fprintf( s_file, "joint %s %d %d", kind->name, BodyNumber( def->base.bodyIdA ), BodyNumber( def->base.bodyIdB ) );
	WriteKeys( s_file, g_jointKeys, def, &defaults );
	WriteKeys( s_file, kind->keys, def, &defaults );
	Line();
	JointDefs own = *def;
	own.base.userData = (void*)(intptr_t)( ++s_jointCount );
	return kind->create( world, &own );
}

#define CREATE_JOINT( NAME, FIELD, TYPE )                                                                                            \
	b3JointId Record_Create##NAME##Joint( b3WorldId world, const b3##NAME##JointDef* def )                                           \
	{                                                                                                                                \
		return RecordJoint( world, TYPE, &(JointDefs){ .FIELD = *def } );                                                            \
	}
CREATE_JOINT( Parallel, parallel, b3_parallelJoint )
CREATE_JOINT( Distance, distance, b3_distanceJoint )
CREATE_JOINT( Filter, filter, b3_filterJoint )
CREATE_JOINT( Motor, motor, b3_motorJoint )
CREATE_JOINT( Prismatic, prismatic, b3_prismaticJoint )
CREATE_JOINT( Revolute, revolute, b3_revoluteJoint )
CREATE_JOINT( Spherical, spherical, b3_sphericalJoint )
CREATE_JOINT( Weld, weld, b3_weldJoint )
CREATE_JOINT( Wheel, wheel, b3_wheelJoint )
CREATE_JOINT( Mover, mover, b3_moverJoint )
CREATE_JOINT( Pogo, pogo, b3_pogoJoint )
CREATE_JOINT( MotionLock, motionLock, b3_motionLockJoint )
CREATE_JOINT( Tire, tire, b3_tireJoint )

void Record_DestroyJoint( b3JointId joint, bool wakeAttached )
{
	fprintf( s_file, "destroy-joint %d %d\n", JointNumber( joint ), wakeAttached );
	b3DestroyJoint( joint, wakeAttached );
}

void SetJoint( b3JointId joint, const char* what, const float* f )
{
	const JointSetting* setting = FindJointSetting( what );
	if ( setting == NULL )
	{
		Fail( "no setting of a joint is called %s", what );
	}
	fprintf( s_file, "set-joint %d %s", JointNumber( joint ), what );
	Floats( f, setting->count );
	Line();
	setting->set( joint, f );
}

#define SET_JOINT( FUNCTION, WHAT )                                                                                                  \
	void Record_##FUNCTION( b3JointId joint, float f )                                                                               \
	{                                                                                                                                \
		SetJoint( joint, WHAT, &f );                                                                                                 \
	}
SET_JOINT( RevoluteJoint_SetSpringHertz, "revolute-hertz" )
SET_JOINT( RevoluteJoint_SetSpringDampingRatio, "revolute-damping" )
SET_JOINT( RevoluteJoint_SetMaxMotorTorque, "revolute-torque" )
SET_JOINT( SphericalJoint_SetSpringHertz, "spherical-hertz" )
SET_JOINT( SphericalJoint_SetSpringDampingRatio, "spherical-damping" )
SET_JOINT( SphericalJoint_SetMaxMotorTorque, "spherical-torque" )
SET_JOINT( TireJoint_SetBrakeForce, "tire-brake" )

static void SetFrame( b3JointId joint, const char* what, b3Transform frame )
{
	float f[7] = { frame.p.x, frame.p.y, frame.p.z, frame.q.v.x, frame.q.v.y, frame.q.v.z, frame.q.s };
	SetJoint( joint, what, f );
}

void Record_SetLocalFrameA( b3JointId joint, b3Transform frame )
{
	SetFrame( joint, "frame-a", frame );
}

void Record_SetLocalFrameB( b3JointId joint, b3Transform frame )
{
	SetFrame( joint, "frame-b", frame );
}

void Record_TireJoint_SetContact( b3JointId joint, b3Vec3 point, b3Vec3 normal )
{
	float f[6] = { point.x, point.y, point.z, normal.x, normal.y, normal.z };
	SetJoint( joint, "tire-contact", f );
}
