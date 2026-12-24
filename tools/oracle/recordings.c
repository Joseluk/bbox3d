#include "recordings.h"

#include "physics_world.h"
#include "replay.h"
#include "scene.h"
#include "stream.h"

#include <stdlib.h>

SceneRecording g_sceneRecording;

void RecordScene( const char* scenePath, const char* path, int from )
{
	Scene* scene = LoadScene( scenePath );
	g_sceneRecording = (SceneRecording){ b3CreateRecording( 0 ), from };
	PlayScene( scene, NULL, NULL );
	if ( b3SaveRecordingToFile( g_sceneRecording.recording, path ) == false )
	{
		Fail( "cannot write %s", path );
	}
	b3DestroyRecording( g_sceneRecording.recording );
	g_sceneRecording.recording = NULL;
}

// After going back Box3D still has the events from before it: at the beginning all of them, and later those of what ended. These are left out.
static void PutFrame( Writer* w, b3RecPlayer* player, bool wentBack )
{
	b3WorldId world = b3RecPlayer_GetWorldId( player );
	b3Counters c = b3World_GetCounters( world );
	b3ContactEvents contacts = b3World_GetContactEvents( world );
	b3SensorEvents sensors = b3World_GetSensorEvents( world );
	b3JointEvents joints = b3World_GetJointEvents( world );
	if ( wentBack && b3RecPlayer_GetFrame( player ) == 0 )
	{
		contacts = (b3ContactEvents){ 0 };
		sensors = (b3SensorEvents){ 0 };
		joints = (b3JointEvents){ 0 };
	}
	Begin( w, "frame" );
	PutI32( w, "bodies", c.bodyCount );
	PutI32( w, "shapes", c.shapeCount );
	PutI32( w, "contacts", c.contactCount );
	PutI32( w, "joints", c.jointCount );
	PutI32( w, "islands", c.islandCount );
	PutI32( w, "awake bodies", b3World_GetAwakeBodyCount( world ) );
	PutI32( w, "begin events", contacts.beginCount );
	PutI32( w, "end events", wentBack ? 0 : contacts.endCount );
	PutI32( w, "hit events", contacts.hitCount );
	PutI32( w, "sensor begin events", sensors.beginCount );
	PutI32( w, "sensor end events", wentBack ? 0 : sensors.endCount );
	PutI32( w, "joint events", joints.count );
	PutI32( w, "queries", b3RecPlayer_GetFrameQueryCount( player ) );
	End( w );
	for ( int i = 0; i < b3RecPlayer_GetFrameQueryCount( player ); ++i )
	{
		b3RecQueryInfo q = b3RecPlayer_GetFrameQuery( player, i );
		Begin( w, "query" );
		PutI32( w, "kind", (int)q.type );
		PutAABB( w, "bounds", q.aabb );
		PutI32( w, "hits", q.hitCount );
		End( w );
		for ( int k = 0; k < q.hitCount; ++k )
		{
			b3RecQueryHit h = b3RecPlayer_GetFrameQueryHit( player, i, k );
			// Only a cast meets a shape at a place.
			if ( q.type != b3_recQueryCastRay && q.type != b3_recQueryCastRayClosest && q.type != b3_recQueryCastShape )
			{
				h = (b3RecQueryHit){ .shape = h.shape };
			}
			Begin( w, "query hit" );
			PutI32( w, "shape", h.shape.index1 );
			PutVec3( w, "point", b3ToVec3( h.point ) );
			PutVec3( w, "normal", h.normal );
			PutF32( w, "fraction", h.fraction );
			End( w );
		}
	}
	int count = b3RecPlayer_GetBodyCount( player );
	for ( int i = 0; i < count; ++i )
	{
		b3BodyId id = b3RecPlayer_GetBodyId( player, i );
		if ( B3_IS_NULL( id ) )
		{
			continue;
		}
		b3WorldTransform t = b3Body_GetTransform( id );
		Begin( w, "body" );
		PutI32( w, "number", i );
		PutI32( w, "id", id.index1 );
		PutU32( w, "id.generation", id.generation );
		PutBool( w, "awake", b3Body_IsAwake( id ) );
		PutVec3( w, "position", b3ToVec3( t.p ) );
		PutQuat( w, "rotation", t.q );
		PutVec3( w, "velocity", b3Body_GetLinearVelocity( id ) );
		PutVec3( w, "spin", b3Body_GetAngularVelocity( id ) );
		End( w );
	}
}

void ReplayRecording( const char* recordingPath, const char* path )
{
	b3Recording* recording = b3LoadRecordingFromFile( recordingPath );
	if ( recording == NULL )
	{
		Fail( "cannot read %s", recordingPath );
	}
	b3RecPlayer* player = b3CreatePlayer( b3Recording_GetData( recording ), b3Recording_GetSize( recording ), 1 );
	if ( player == NULL )
	{
		Fail( "%s is refused", recordingPath );
	}
	Writer w;
	OpenWriter( &w, path );
	BeginInput( &w, 0 );
	PutFrame( &w, player, false );
	int frames = b3RecPlayer_GetInfo( player ).frameCount;
	while ( b3RecPlayer_StepFrame( player ) )
	{
		BeginInput( &w, b3RecPlayer_GetFrame( player ) );
		PutFrame( &w, player, false );
	}
	if ( b3RecPlayer_HasDiverged( player ) || b3RecPlayer_GetFrame( player ) != frames || player->rdr.ok == false )
	{
		Fail( "%s is not played as it was recorded: frame %d of %d, diverged at %d", recordingPath, b3RecPlayer_GetFrame( player ), frames,
			  b3RecPlayer_GetDivergeFrame( player ) );
	}
	const int places[4] = { frames / 2, frames / 3, frames, 1 };
	for ( int i = 0; i < 4 && frames > 0; ++i )
	{
		b3RecPlayer_SeekFrame( player, places[i] );
		BeginInput( &w, frames + 1 + i );
		PutFrame( &w, player, true );
	}
	if ( b3RecPlayer_HasDiverged( player ) )
	{
		Fail( "%s is not played as it was recorded after going back", recordingPath );
	}
	CloseWriter( &w );
	b3DestroyPlayer( player );
	b3DestroyRecording( recording );
}
