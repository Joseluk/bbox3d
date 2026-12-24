// Recordings of scenes, and what comes of playing one.
#pragma once

#include "box3d/box3d.h"

// What `PlayScene` records into, from the end of step `from` on, or from before the first command with 0. Nothing if it is null.
typedef struct SceneRecording
{
	b3Recording* recording;
	int from;
} SceneRecording;

extern SceneRecording g_sceneRecording;

// Plays a scene and saves the recording of it.
void RecordScene( const char* scenePath, const char* path, int from );

// Plays a recording frame by frame, and writes where everything is after each and what happened in it. Fails if it is not as it was recorded. Then it goes
// back to frames here and there, and has to come to the same again.
void ReplayRecording( const char* recordingPath, const char* path );
