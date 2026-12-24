#include "sensors.h"

static void PutPair( Writer* w, const char* kind, b3ShapeId sensor, b3ShapeId visitor )
{
	Begin( w, kind );
	PutI32( w, "sensor", sensor.index1 );
	PutU32( w, "sensor.generation", sensor.generation );
	PutI32( w, "visitor", visitor.index1 );
	PutU32( w, "visitor.generation", visitor.generation );
	End( w );
}

void PutSensors( Writer* w, b3WorldId world, const b3ShapeId* shapes, int count )
{
	b3SensorEvents events = b3World_GetSensorEvents( world );
	Begin( w, "sensor events" );
	PutI32( w, "begin", events.beginCount );
	PutI32( w, "end", events.endCount );
	End( w );
	for ( int i = 0; i < events.beginCount; ++i )
	{
		PutPair( w, "sensor begin", events.beginEvents[i].sensorShapeId, events.beginEvents[i].visitorShapeId );
	}
	for ( int i = 0; i < events.endCount; ++i )
	{
		PutPair( w, "sensor end", events.endEvents[i].sensorShapeId, events.endEvents[i].visitorShapeId );
	}
	for ( int i = 0; i < count; ++i )
	{
		if ( b3Shape_IsValid( shapes[i] ) == false || b3Shape_IsSensor( shapes[i] ) == false )
		{
			continue;
		}
		b3ShapeId visitors[256];
		int found = b3Shape_GetSensorData( shapes[i], visitors, 256 );
		if ( found != b3Shape_GetSensorCapacity( shapes[i] ) )
		{
			Fail( "a sensor has more in it than this can write" );
		}
		for ( int j = 0; j < found; ++j )
		{
			PutPair( w, "in sensor", shapes[i], visitors[j] );
		}
	}
}
