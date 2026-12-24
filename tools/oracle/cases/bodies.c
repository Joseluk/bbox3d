// A body of a few shapes on a floor, and all that can be done to one between steps: forces, impulses, wind, water, blasts, other types,
// masses and shapes. What its shapes have under water, too.
#include "../shapes.h"
#include "../stream.h"

#include "shape.h"

#include "box3d/box3d.h"

#include <stddef.h>

#define STEPS 6

static b3ShapeId AddShape( b3BodyId body, const b3ShapeDef* def, const Shape* s )
{
	switch ( s->kind )
	{
		case SPHERE:
			return b3CreateSphereShape( body, def, &s->sphere );
		case CAPSULE:
			return b3CreateCapsuleShape( body, def, &s->capsule );
		default:
			return b3CreateHullShape( body, def, s->hull );
	}
}

static void PutSubmerged( Writer* w, Random* r, const Shape* s )
{
	b3Plane plane;
	plane.normal = b3RotateVector( RandomTurn( r ), b3Vec3_axisY );
	plane.offset = RandomRange( r, -1.5f, 1.5f );
	b3SubmergedVolume v;
	switch ( s->kind )
	{
		case SPHERE:
			v = b3ComputeSubmergedSphere( &s->sphere, plane );
			break;
		case CAPSULE:
			v = b3ComputeSubmergedCapsule( &s->capsule, plane );
			break;
		default:
			v = b3ComputeSubmergedHull( s->hull, plane );
			break;
	}
	Begin( w, "submerged" );
	PutVec3( w, "normal", plane.normal );
	PutF32( w, "offset", plane.offset );
	PutF32( w, "volume", v.volume );
	PutVec3( w, "center", v.center );
	End( w );
}

static void PutBody( Writer* w, b3BodyId id, b3ShapeId shape, uint32_t did )
{
	Begin( w, "body" );
	PutU32( w, "did", did );
	PutU32( w, "type", (uint32_t)b3Body_GetType( id ) );
	PutBool( w, "awake", b3Body_IsAwake( id ) );
	PutBool( w, "enabled", b3Body_IsEnabled( id ) );
	b3WorldTransform t = b3Body_GetTransform( id );
	PutVec3( w, "p", b3ToVec3( t.p ) );
	PutQuat( w, "q", t.q );
	PutVec3( w, "v", b3Body_GetLinearVelocity( id ) );
	PutVec3( w, "omega", b3Body_GetAngularVelocity( id ) );
	b3MassData m = b3Body_GetMassData( id );
	PutF32( w, "mass", m.mass );
	PutVec3( w, "center", m.center );
	PutMatrix3( w, "inertia", m.inertia );
	PutMatrix3( w, "inverse inertia", b3Body_GetWorldInverseRotationalInertia( id ) );
	PutF32( w, "min extent", b3Body_GetMinExtent( id ) );
	PutVec3( w, "max extent", b3Body_GetMaxExtent( id ) );
	PutAABB( w, "aabb", b3Body_ComputeAABB( id ) );
	PutVec3( w, "local point velocity", b3Body_GetLocalPointVelocity( id, b3Vec3_axisX ) );
	PutVec3( w, "world point velocity", b3Body_GetWorldPointVelocity( id, b3Pos_zero ) );
	PutVec3( w, "closest", b3Shape_GetClosestPoint( shape, b3Vec3_axisY ) );
	End( w );
}

static uint32_t Act( Random* r, b3WorldId world, b3BodyId body, b3ShapeId shape, const Shape* other )
{
	uint32_t what = RandomBelow( r, 24 );
	bool wake = RandomBelow( r, 4 ) != 0;
	b3Vec3 v = RandomVec3In( r, -10.0f, 10.0f );
	b3Vec3 u = RandomVec3In( r, -2.0f, 2.0f );
	b3Quat q = RandomTurn( r );
	float x = RandomUnit( r );
	float mass = b3Body_GetMass( body );
	switch ( what )
	{
		case 0:
			b3Body_ApplyForce( body, b3MulSV( mass, v ), b3ToPos( u ), wake );
			break;
		case 1:
			b3Body_ApplyForceToCenter( body, b3MulSV( mass, v ), wake );
			break;
		case 2:
			b3Body_ApplyTorque( body, b3MulSV( mass, v ), wake );
			break;
		case 3:
			b3Body_ApplyLinearImpulse( body, b3MulSV( mass, u ), b3ToPos( v ), wake );
			break;
		case 4:
			b3Body_ApplyLinearImpulseToCenter( body, b3MulSV( mass, v ), wake );
			break;
		case 5:
			b3Body_ApplyAngularImpulse( body, b3MulSV( mass, u ), wake );
			break;
		case 6:
		case 7:
		case 8:
			b3Shape_ApplyWind( shape, b3MulSV( 5.0f, v ), what == 6 ? 0.0f : 2.0f * x, u.x, wake );
			break;
		case 9:
		case 10:
		case 11:
		case 12:
			b3Shape_ApplyBuoyancy( shape, b3RotateVector( q, b3Vec3_axisY ), (b3Pos){ v.x, 2.0f + u.y, v.z }, 2000.0f * x, u,
								   what == 9 ? 0.0f : 3.0f * x, what == 10 ? 0.0f : 2.0f, wake );
			break;
		case 13:
			b3Body_SetTargetTransform( body, (b3WorldTransform){ b3ToPos( u ), q }, x < 0.1f ? 0.0f : x, wake );
			break;
		case 14:
			b3Body_SetTransform( body, b3ToPos( u ), q );
			break;
		case 15:
			b3Body_SetLinearVelocity( body, v );
			b3Body_SetAngularVelocity( body, u );
			break;
		case 16:
		{
			b3ExplosionDef def = b3DefaultExplosionDef();
			def.position = b3ToPos( u );
			def.radius = 2.0f * x;
			def.falloff = 2.0f;
			def.impulsePerArea = 100.0f * v.x;
			b3World_Explode( world, &def );
		}
		break;
		case 17:
			b3Body_SetType( body, x < 0.2f ? b3_staticBody : x < 0.4f ? b3_kinematicBody : b3_dynamicBody );
			break;
		case 18:
			b3Body_SetFixedRotation( body, x < 0.7f );
			break;
		case 19:
		{
			b3MassData data = b3Shape_ComputeMassData( shape );
			data.mass = 100.0f * x;
			data.center = u;
			b3Body_SetMassData( body, data );
		}
		break;
		case 20:
			b3Body_SetLinearDamping( body, x );
			b3Body_SetAngularDamping( body, 2.0f * x );
			b3Body_SetGravityScale( body, u.x );
			break;
		case 21:
			if ( x < 0.3f )
			{
				b3Body_Disable( body );
			}
			else if ( x < 0.6f )
			{
				b3Body_Enable( body );
			}
			else
			{
				b3Body_SetAwake( body, wake );
			}
			break;
		case 22:
			b3Shape_SetDensity( shape, 1000.0f * x, wake );
			b3Body_ApplyMassFromShapes( body );
			break;
		default:
			if ( other->kind == SPHERE )
			{
				b3Shape_SetSphere( shape, &other->sphere );
			}
			else if ( other->kind == CAPSULE )
			{
				b3Shape_SetCapsule( shape, &other->capsule );
			}
			else
			{
				b3Shape_SetHull( shape, other->hull );
			}
			b3Body_ApplyMassFromShapes( body );
			break;
	}
	return what;
}

void CaseBodies( Writer* w, Random* r )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Pos){ 0.0f, -3.0f, 0.0f };
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull floor = b3MakeBoxHull( 10.0f, 1.0f, 10.0f );
	b3CreateHullShape( b3CreateBody( world, &bodyDef ), &shapeDef, &floor.base );

	bodyDef.type = b3_dynamicBody;
	bodyDef.position = b3Pos_zero;
	bodyDef.rotation = RandomTurn( r );
	b3BodyId body = b3CreateBody( world, &bodyDef );
	int count = 1 + (int)RandomBelow( r, 3 );
	b3ShapeId first = b3_nullShapeId;
	for ( int i = 0; i < count; ++i )
	{
		Shape s = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
		PutSubmerged( w, r, &s );
		shapeDef.density = RandomRange( r, 1.0f, 2000.0f );
		b3ShapeId id = AddShape( body, &shapeDef, &s );
		if ( i == 0 )
		{
			first = id;
		}
		FreeShape( &s );
	}
	Shape other = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
	// Wind and water do nothing before the first step.
	b3World_Step( world, 1.0f / 60.0f, 4 );
	for ( int i = 0; i < STEPS; ++i )
	{
		uint32_t did = Act( r, world, body, first, &other );
		b3World_Step( world, 1.0f / 60.0f, 4 );
		PutBody( w, body, first, did );
	}
	FreeShape( &other );
	b3DestroyWorld( world );
}
