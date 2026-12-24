#include "scene.h"

#include "recordings.h"

#include "manifolds.h"
#include "scene_read.h"
#include "sensors.h"
#include "scene_joints.h"
#include "stream.h"

#include <stdlib.h>
#include <string.h>

typedef enum Op
{
	opBody, opSphere, opCapsule, opHull, opDestroy, opDestroyShape, opGravity, opSleeping, opHitThreshold, opMove, opTarget,
	opVelocity, opSpin, opForce, opTorque, opImpulse, opCenterImpulse, opAngularImpulse, opAwake, opEnable, opType, opRay,
	opOverlap, opCast, opSensorEvents, opMesh, opFieldShape, opCompoundShape, opShapesMass, opMass, opJoint, opSetJoint, opDestroyJoint, opStep, opCount,
} Op;

// How many of each kind of number a command has: first whole ones, then floats, then whole ones again.
static const struct
{
	const char* name;
	int before, floats, after;
} s_ops[opCount] = {
	[opBody] = { "body" },
	[opSphere] = { "sphere", 1, 4 },
	[opCapsule] = { "capsule", 1, 7 },
	[opHull] = { "hull", 2 },
	[opDestroy] = { "destroy", 1 },
	[opDestroyShape] = { "destroy-shape", 2 },
	[opGravity] = { "gravity", 0, 3 },
	[opSleeping] = { "sleeping", 1 },
	[opHitThreshold] = { "hit-threshold", 0, 1 },
	[opMove] = { "move", 1, 7 },
	[opTarget] = { "target", 1, 8, 1 },
	[opVelocity] = { "velocity", 1, 3 },
	[opSpin] = { "spin", 1, 3 },
	[opForce] = { "force", 1, 6, 1 },
	[opTorque] = { "torque", 1, 3, 1 },
	[opImpulse] = { "impulse", 1, 6, 1 },
	[opCenterImpulse] = { "center-impulse", 1, 3, 1 },
	[opAngularImpulse] = { "angular-impulse", 1, 3, 1 },
	[opAwake] = { "awake", 2 },
	[opEnable] = { "enable", 2 },
	[opType] = { "type", 2 },
	[opRay] = { "ray", 0, 6 },
	[opOverlap] = { "overlap", 0, 6 },
	[opCast] = { "cast", 0, 7 },
	[opSensorEvents] = { "sensor-events", 2 },
	[opMesh] = { "mesh", 2, 3 },
	[opFieldShape] = { "field-shape", 2 },
	[opCompoundShape] = { "compound-shape", 2 },
	[opShapesMass] = { "mass-from-shapes", 1 },
	[opMass] = { "mass", 1, 13 },
	[opJoint] = { "joint" },
	[opSetJoint] = { "set-joint", 1 },
	[opDestroyJoint] = { "destroy-joint", 2 },
	[opStep] = { "step", 0, 1, 1 },
};

typedef struct Command
{
	Op op;
	int n[2];
	float f[13];
	// Of a body, a shape or a joint.
	int def;
	const JointSetting* setting;
} Command;

typedef struct SceneJoint
{
	const JointKind* kind;
	JointDefs def;
	int bodyA, bodyB;
} SceneJoint;

struct Scene
{
	b3WorldDef world;
	Command* commands;
	int commandCount;
	b3BodyDef* bodies;
	int bodyCount;
	b3ShapeDef* shapes;
	int shapeCount;
	SceneJoint* joints;
	int jointCount;
	b3HullData** hulls;
	int hullCount;
	b3MeshData** meshes;
	int meshCount;
	b3HeightFieldData** fields;
	int fieldCount;
	b3CompoundData** compounds;
	int compoundCount;
	int stepCount;
	uint32_t hash;
};

#define PUSH( LIST, COUNT, ITEM )                                                                                                     \
	do                                                                                                                               \
	{                                                                                                                                \
		if ( ( ( COUNT ) & ( ( COUNT )-1 ) ) == 0 )                                                                                  \
		{                                                                                                                            \
			LIST = realloc( LIST, ( ( COUNT ) == 0 ? 1 : 2 * ( COUNT ) ) * sizeof( *LIST ) );                                        \
		}                                                                                                                            \
		LIST[( COUNT )++] = ITEM;                                                                                                    \
	}                                                                                                                                \
	while ( 0 )

Scene* LoadScene( const char* path )
{
	FILE* file = fopen( path, "rb" );
	if ( file == NULL )
	{
		Fail( "cannot read %s", path );
	}
	fseek( file, 0, SEEK_END );
	long size = ftell( file );
	rewind( file );
	char* text = malloc( size + 1 );
	if ( fread( text, 1, size, file ) != (size_t)size )
	{
		Fail( "cannot read %s", path );
	}
	fclose( file );
	text[size] = 0;

	Scene* s = calloc( 1, sizeof( Scene ) );
	s->world = b3DefaultWorldDef();
	bool ended = false;
	s_line = 0;
	for ( char* next = text; *next != 0 && ended == false; )
	{
		s_line += 1;
		s_at = next;
		next += strcspn( next, "\n" );
		if ( *next == '\n' )
		{
			*next++ = 0;
		}
		if ( *s_at == '#' || *s_at == 0 )
		{
			continue;
		}
		char* word = Word();
		if ( strcmp( word, "world" ) == 0 )
		{
			ReadKeys( g_worldKeys, NULL, &s->world );
			continue;
		}
		if ( strcmp( word, "end" ) == 0 )
		{
			s->hash = (uint32_t)Whole( 16 );
			ended = true;
			continue;
		}
		b3HullData* hull = ReadHull( word );
		if ( hull != NULL )
		{
			PUSH( s->hulls, s->hullCount, hull );
			continue;
		}
		b3MeshData* mesh = ReadMesh( word );
		if ( mesh != NULL )
		{
			PUSH( s->meshes, s->meshCount, mesh );
			continue;
		}
		b3HeightFieldData* field = ReadField( word );
		if ( field != NULL )
		{
			PUSH( s->fields, s->fieldCount, field );
			continue;
		}
		b3CompoundData* compound = ReadCompound( word, s->hulls, s->meshes );
		if ( compound != NULL )
		{
			PUSH( s->compounds, s->compoundCount, compound );
			continue;
		}
		Command c = { .op = opBody };
		while ( c.op < opCount && strcmp( s_ops[c.op].name, word ) != 0 )
		{
			c.op += 1;
		}
		if ( c.op == opCount )
		{
			Fail( "line %d of the scene: no command is called %s", s_line, word );
		}
		int n = 0;
		for ( int i = 0; i < s_ops[c.op].before; ++i )
		{
			c.n[n++] = (int)Whole( 10 );
		}
		for ( int i = 0; i < s_ops[c.op].floats; ++i )
		{
			c.f[i] = Float();
		}
		for ( int i = 0; i < s_ops[c.op].after; ++i )
		{
			c.n[n++] = (int)Whole( 10 );
		}
		if ( c.op == opBody )
		{
			b3BodyDef def = b3DefaultBodyDef();
			ReadKeys( g_bodyKeys, NULL, &def );
			c.def = s->bodyCount;
			PUSH( s->bodies, s->bodyCount, def );
		}
		else if ( c.op == opSphere || c.op == opCapsule || c.op == opHull || c.op == opMesh || c.op == opFieldShape || c.op == opCompoundShape )
		{
			b3ShapeDef def = b3DefaultShapeDef();
			ReadKeys( g_shapeKeys, NULL, &def );
			c.def = s->shapeCount;
			PUSH( s->shapes, s->shapeCount, def );
		}
		else if ( c.op == opJoint )
		{
			SceneJoint joint = { 0 };
			char* kind = Word();
			joint.kind = kind == NULL ? NULL : FindJointKind( kind );
			if ( joint.kind == NULL )
			{
				Fail( "line %d of the scene: no such kind of joint", s_line );
			}
			joint.kind->defaults( &joint.def );
			joint.bodyA = (int)Whole( 10 );
			joint.bodyB = (int)Whole( 10 );
			ReadKeys( g_jointKeys, joint.kind->keys, &joint.def );
			c.def = s->jointCount;
			PUSH( s->joints, s->jointCount, joint );
		}
		else if ( c.op == opSetJoint )
		{
			char* what = Word();
			c.setting = what == NULL ? NULL : FindJointSetting( what );
			if ( c.setting == NULL )
			{
				Fail( "line %d of the scene: no such setting of a joint", s_line );
			}
			for ( int i = 0; i < c.setting->count; ++i )
			{
				c.f[i] = Float();
			}
		}
		s->stepCount += c.op == opStep;
		PUSH( s->commands, s->commandCount, c );
	}
	if ( ended == false )
	{
		Fail( "%s has no end", path );
	}
	free( text );
	return s;
}

int CountSteps( const Scene* scene )
{
	return scene->stepCount;
}

uint32_t HashBodies( const b3BodyId* bodies, int count )
{
	uint32_t hash = B3_HASH_INIT;
	for ( int i = 0; i < count; ++i )
	{
		if ( b3Body_IsValid( bodies[i] ) )
		{
			b3WorldTransform transform = b3Body_GetTransform( bodies[i] );
			hash = b3Hash( hash, (uint8_t*)&transform, sizeof( transform ) );
		}
	}
	return hash;
}

static void PutShape( Writer* w, const char* name, b3ShapeId id )
{
	char full[MAX_NAME];
	PutI32( w, name, id.index1 );
	snprintf( full, sizeof( full ), "%s.generation", name );
	PutU32( w, full, id.generation );
}

static void PutContact( Writer* w, b3ContactId id )
{
	PutI32( w, "contact", id.index1 );
	PutU32( w, "contact.generation", id.generation );
}

static void PutJoint( Writer* w, int number, b3JointId id )
{
	Begin( w, "joint" );
	PutI32( w, "number", number );
	PutI32( w, "id", id.index1 );
	PutU32( w, "id.generation", id.generation );
	PutBool( w, "awake", b3Joint_IsAwake( id ) );
	PutVec3( w, "force", b3Joint_GetConstraintForce( id ) );
	PutVec3( w, "torque", b3Joint_GetConstraintTorque( id ) );
	PutF32( w, "separation", b3Joint_GetLinearSeparation( id ) );
	// Not asked of a wheel.
	PutF32( w, "angular separation", b3Joint_GetType( id ) == b3_wheelJoint ? 0.0f : b3Joint_GetAngularSeparation( id ) );
	End( w );
}

static void PutStep( Writer* w, b3WorldId world, const b3BodyId* bodies, int bodyCount, const b3JointId* joints, int jointCount, bool first )
{
	b3Counters c = b3World_GetCounters( world );
	b3BodyEvents moves = b3World_GetBodyEvents( world );
	b3ContactEvents contacts = b3World_GetContactEvents( world );
	b3JointEvents loud = b3World_GetJointEvents( world );
	Begin( w, "world" );
	PutU32( w, "hash", HashBodies( bodies, bodyCount ) );
	PutI32( w, "awake bodies", b3World_GetAwakeBodyCount( world ) );
	PutI32( w, "bodies", c.bodyCount );
	PutI32( w, "shapes", c.shapeCount );
	PutI32( w, "contacts", c.contactCount );
	PutI32( w, "awake contacts", c.awakeContactCount );
	PutI32( w, "recycled contacts", c.recycledContactCount );
	PutI32( w, "joints", c.jointCount );
	PutI32( w, "islands", c.islandCount );
	PutI32( w, "static tree height", c.staticTreeHeight );
	PutI32( w, "tree height", c.treeHeight );
	PutI32( w, "distance iterations", c.distanceIterations );
	PutI32( w, "push back iterations", c.pushBackIterations );
	PutI32( w, "root iterations", c.rootIterations );
	PutI32( w, "move events", moves.moveCount );
	PutI32( w, "begin events", contacts.beginCount );
	PutI32( w, "end events", contacts.endCount );
	PutI32( w, "hit events", contacts.hitCount );
	PutI32( w, "joint events", loud.count );
	End( w );
	for ( int i = 0; i < (int)( sizeof( c.colorCounts ) / sizeof( c.colorCounts[0] ) ); ++i )
	{
		if ( c.colorCounts[i] > 0 )
		{
			Begin( w, "color" );
			PutI32( w, "number", i );
			PutI32( w, "constraints", c.colorCounts[i] );
			End( w );
		}
	}
	for ( int i = 0; i < bodyCount; ++i )
	{
		b3BodyId id = bodies[i];
		if ( b3Body_IsValid( id ) == false )
		{
			continue;
		}
		if ( first )
		{
			Begin( w, "mass" );
			PutI32( w, "number", i );
			PutF32( w, "mass", b3Body_GetMass( id ) );
			PutVec3( w, "center", b3Body_GetLocalCenter( id ) );
			PutMatrix3( w, "inertia", b3Body_GetLocalRotationalInertia( id ) );
			End( w );
		}
		Begin( w, "body" );
		PutI32( w, "number", i );
		PutI32( w, "id", id.index1 );
		PutU32( w, "id.generation", id.generation );
		PutBool( w, "awake", b3Body_IsAwake( id ) );
		PutVec3( w, "position", b3Body_GetPosition( id ) );
		PutQuat( w, "rotation", b3Body_GetRotation( id ) );
		PutVec3( w, "velocity", b3Body_GetLinearVelocity( id ) );
		PutVec3( w, "spin", b3Body_GetAngularVelocity( id ) );
		End( w );
	}
	for ( int i = 0; i < jointCount; ++i )
	{
		if ( b3Joint_IsValid( joints[i] ) )
		{
			PutJoint( w, i, joints[i] );
		}
	}
	for ( int i = 0; i < loud.count; ++i )
	{
		Begin( w, "joint event" );
		PutI32( w, "id", loud.jointEvents[i].jointId.index1 );
		PutU32( w, "id.generation", loud.jointEvents[i].jointId.generation );
		End( w );
	}
	for ( int i = 0; i < moves.moveCount; ++i )
	{
		const b3BodyMoveEvent* e = moves.moveEvents + i;
		Begin( w, "move event" );
		PutI32( w, "id", e->bodyId.index1 );
		PutU32( w, "id.generation", e->bodyId.generation );
		PutBool( w, "fell asleep", e->fellAsleep );
		PutTransform( w, "transform", e->transform );
		End( w );
	}
	for ( int i = 0; i < contacts.beginCount; ++i )
	{
		const b3ContactBeginTouchEvent* e = contacts.beginEvents + i;
		Begin( w, "begin event" );
		PutShape( w, "shape a", e->shapeIdA );
		PutShape( w, "shape b", e->shapeIdB );
		PutContact( w, e->contactId );
		End( w );
	}
	for ( int i = 0; i < contacts.endCount; ++i )
	{
		const b3ContactEndTouchEvent* e = contacts.endEvents + i;
		Begin( w, "end event" );
		PutShape( w, "shape a", e->shapeIdA );
		PutShape( w, "shape b", e->shapeIdB );
		PutContact( w, e->contactId );
		End( w );
	}
	for ( int i = 0; i < contacts.hitCount; ++i )
	{
		const b3ContactHitEvent* e = contacts.hitEvents + i;
		Begin( w, "hit event" );
		PutShape( w, "shape a", e->shapeIdA );
		PutShape( w, "shape b", e->shapeIdB );
		PutContact( w, e->contactId );
		PutVec3( w, "point", e->point );
		PutVec3( w, "normal", e->normal );
		PutF32( w, "approach speed", e->approachSpeed );
		PutVec3( w, "velocity a", e->linearVelocityA );
		PutVec3( w, "spin a", e->angularVelocityA );
		PutVec3( w, "velocity b", e->linearVelocityB );
		PutVec3( w, "spin b", e->angularVelocityB );
		PutU64( w, "material a", e->userMaterialIdA );
		PutU64( w, "material b", e->userMaterialIdB );
		End( w );
	}
}

// What a query finds is part of what is compared, and so is its order.
static bool OnOverlap( b3ShapeId shape, void* context )
{
	Writer* w = context;
	if ( w != NULL )
	{
		Begin( w, "overlap" );
		PutShape( w, "shape", shape );
		End( w );
	}
	return true;
}

static float OnCast( b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, uint64_t material, int triangle, int child,
					 void* context )
{
	(void)child;
	Writer* w = context;
	if ( w != NULL )
	{
		Begin( w, "cast" );
		PutShape( w, "shape", shape );
		PutVec3( w, "point", point );
		PutVec3( w, "normal", normal );
		PutF32( w, "fraction", fraction );
		PutU64( w, "material", material );
		PutI32( w, "triangle", triangle );
		End( w );
	}
	return fraction;
}

int g_workerCount = 1;

PlayResult PlayScene( const Scene* s, Writer* w, const uint64_t* allocations )
{
	b3WorldDef worldDef = s->world;
	worldDef.workerCount = (uint32_t)g_workerCount;
	b3WorldId world = b3CreateWorld( &worldDef );
	b3BodyId* bodies = calloc( s->bodyCount + 1, sizeof( b3BodyId ) );
	b3ShapeId* shapes = calloc( s->shapeCount + 1, sizeof( b3ShapeId ) );
	b3JointId* joints = calloc( s->jointCount + 1, sizeof( b3JointId ) );
	int bodyCount = 0, shapeCount = 0, jointCount = 0, step = 0;
	uint64_t start = 0, allocationsBefore = 0;
	PlayResult result = { 0 };
	if ( w != NULL )
	{
		BeginInput( w, 0 );
	}
	b3Recording* recording = g_sceneRecording.recording;
	if ( recording != NULL && g_sceneRecording.from == 0 )
	{
		b3World_StartRecording( world, recording );
	}
	for ( int i = 0; i < s->commandCount; ++i )
	{
		const Command* c = s->commands + i;
		const float* f = c->f;
		b3Vec3 v = { f[0], f[1], f[2] };
		b3Vec3 u = { f[3], f[4], f[5] };
		b3BodyId body = bodies[c->op == opDestroyShape || c->op == opSensorEvents || c->op == opSetJoint || c->op == opDestroyJoint || c->n[0] >= s->bodyCount ? 0 : c->n[0]];
		switch ( c->op )
		{
			case opBody:
				bodies[bodyCount++] = b3CreateBody( world, s->bodies + c->def );
				break;
			case opSphere:
				shapes[shapeCount++] = b3CreateSphereShape( body, s->shapes + c->def, &(b3Sphere){ v, f[3] } );
				break;
			case opCapsule:
				shapes[shapeCount++] = b3CreateCapsuleShape( body, s->shapes + c->def, &(b3Capsule){ v, u, f[6] } );
				break;
			case opHull:
				shapes[shapeCount++] = b3CreateHullShape( body, s->shapes + c->def, s->hulls[c->n[1]] );
				break;
			case opMesh:
				shapes[shapeCount++] = b3CreateMeshShape( body, s->shapes + c->def, s->meshes[c->n[1]], v );
				break;
			case opFieldShape:
				shapes[shapeCount++] = b3CreateHeightFieldShape( body, s->shapes + c->def, s->fields[c->n[1]] );
				break;
			case opCompoundShape:
				shapes[shapeCount++] = b3CreateBakedCompoundShape( body, s->shapes + c->def, s->compounds[c->n[1]] );
				break;
			case opShapesMass:
				b3Body_ApplyMassFromShapes( body );
				break;
			case opDestroy:
				b3DestroyBody( body );
				break;
			case opDestroyShape:
				b3DestroyShape( shapes[c->n[0]], c->n[1] != 0 );
				break;
			case opSensorEvents:
				b3Shape_EnableSensorEvents( shapes[c->n[0]], c->n[1] != 0 );
				break;
			case opGravity:
				b3World_SetGravity( world, v );
				break;
			case opSleeping:
				b3World_EnableSleeping( world, c->n[0] != 0 );
				break;
			case opHitThreshold:
				b3World_SetHitEventThreshold( world, f[0] );
				break;
			case opMove:
				b3Body_SetTransform( body, v, (b3Quat){ u, f[6] } );
				break;
			case opTarget:
				b3Body_SetTargetTransform( body, (b3WorldTransform){ v, { u, f[6] } }, f[7], c->n[1] != 0 );
				break;
			case opVelocity:
				b3Body_SetLinearVelocity( body, v );
				break;
			case opSpin:
				b3Body_SetAngularVelocity( body, v );
				break;
			case opForce:
				b3Body_ApplyForce( body, v, u, c->n[1] != 0 );
				break;
			case opTorque:
				b3Body_ApplyTorque( body, v, c->n[1] != 0 );
				break;
			case opImpulse:
				b3Body_ApplyLinearImpulse( body, v, u, c->n[1] != 0 );
				break;
			case opCenterImpulse:
				b3Body_ApplyLinearImpulseToCenter( body, v, c->n[1] != 0 );
				break;
			case opAngularImpulse:
				b3Body_ApplyAngularImpulse( body, v, c->n[1] != 0 );
				break;
			case opAwake:
				b3Body_SetAwake( body, c->n[1] != 0 );
				break;
			case opEnable:
				if ( c->n[1] != 0 )
				{
					b3Body_Enable( body );
				}
				else
				{
					b3Body_Disable( body );
				}
				break;
			case opType:
				b3Body_SetType( body, (b3BodyType)c->n[1] );
				break;
			case opMass:
				b3Body_SetMassData( body, (b3MassData){ f[0], { f[1], f[2], f[3] }, { { f[4], f[5], f[6] }, { f[7], f[8], f[9] }, { f[10], f[11], f[12] } } } );
				break;
			case opRay:
			{
				b3RayResult r = b3World_CastRayClosest( world, v, u, b3DefaultQueryFilter() );
				if ( w != NULL && r.hit )
				{
					Begin( w, "ray" );
					PutShape( w, "shape", r.shapeId );
					PutVec3( w, "point", r.point );
					PutVec3( w, "normal", r.normal );
					PutF32( w, "fraction", r.fraction );
					PutU64( w, "material", r.userMaterialId );
					PutI32( w, "triangle", r.triangleIndex );
					End( w );
				}
				break;
			}
			case opOverlap:
				b3World_OverlapAABB( world, (b3AABB){ v, u }, b3DefaultQueryFilter(), OnOverlap, w );
				break;
			case opCast:
			{
				b3Vec3 center = b3Vec3_zero;
				b3ShapeProxy proxy = { &center, 1, f[6] };
				b3World_CastShape( world, v, &proxy, u, b3DefaultQueryFilter(), OnCast, w );
				break;
			}
			case opJoint:
			{
				SceneJoint joint = s->joints[c->def];
				joint.def.base.bodyIdA = bodies[joint.bodyA];
				joint.def.base.bodyIdB = bodies[joint.bodyB];
				joints[jointCount++] = joint.kind->create( world, &joint.def );
				break;
			}
			case opSetJoint:
				c->setting->set( joints[c->n[0]], f );
				break;
			case opDestroyJoint:
				b3DestroyJoint( joints[c->n[0]], c->n[1] != 0 );
				break;
			case opStep:
				b3World_Step( world, f[0], c->n[0] );
				if ( w != NULL )
				{
					PutStep( w, world, bodies, bodyCount, joints, jointCount, step == 0 );
					PutSensors( w, world, shapes, shapeCount );
					PutManifolds( w, shapes, shapeCount, step );
					BeginInput( w, step + 1 );
				}
				step += 1;
				if ( recording != NULL && step == g_sceneRecording.from )
				{
					b3World_StartRecording( world, recording );
				}
				if ( step == 1 )
				{
					// The first one makes everything, and Box3D's own benchmark leaves it out too.
					allocationsBefore = allocations == NULL ? 0 : *allocations;
					start = b3GetTicks();
				}
				break;
			default:
				break;
		}
	}
	result.milliseconds = b3GetMilliseconds( start );
	result.allocations = allocations == NULL ? 0 : *allocations - allocationsBefore;
	result.hash = HashBodies( bodies, bodyCount );
	if ( result.hash != s->hash )
	{
		Fail( "the scene does not end as where it was written: %08x, and it was %08x", result.hash, s->hash );
	}
	if ( recording != NULL )
	{
		b3World_StopRecording( world );
	}
	b3DestroyWorld( world );
	free( bodies );
	free( shapes );
	free( joints );
	return result;
}
