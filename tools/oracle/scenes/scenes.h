// The scenes, by name. Where one of Box3D's `shared` has a size for debugging, that is the size here, unless SCENES_LARGE is set.
#pragma once

#include "../random.h"

#include "box3d/box3d.h"

typedef struct SceneCode
{
	const char* name;
	// How many different ones there are, by the seed.
	int seeds;
	int steps;
	void ( *capacity )( b3Capacity* capacity );
	void ( *create )( b3WorldId world, Random* r );
	// What is done before each step, if anything. The first is number 0.
	void ( *before )( b3WorldId world, Random* r, int step );
	// Whether it is over before its last step, if it can be.
	bool ( *after )( b3WorldId world );
	// The hash with which it has to end, or 0 for any.
	uint32_t hash;
} SceneCode;

// Which one of the scenes with this name it is, from 1. For those that have no random numbers, or few.
int SceneSeed( void );

// own.c
void CreateFallingBox( b3WorldId world, Random* r );
void CreateStacks( b3WorldId world, Random* r );
void CreateSmallPyramids( b3WorldId world, Random* r );
void CreatePile( b3WorldId world, Random* r );
void CreateBounces( b3WorldId world, Random* r );
void CreateFast( b3WorldId world, Random* r );
void StepShower( b3WorldId world, Random* r, int step );
void CreateShower( b3WorldId world, Random* r );

// joints.c
void CreateContraptions( b3WorldId world, Random* r );
void CreateJointFan( b3WorldId world, Random* r );
void CreateRagdollRain( b3WorldId world, Random* r );
void StepRagdollRain( b3WorldId world, Random* r, int step );
void CreateBoxSpinner( b3WorldId world, Random* r );
// joints.c, for the random worlds too.
b3JointId AddAnyJoint( b3WorldId world, Random* r, b3BodyId a, b3BodyId b );
void ChangeAnyJoint( b3JointId joint, Random* r );

// drives.c
void CreateWagonFlat( b3WorldId world );
void CreateWagonSlope( b3WorldId world );
void CreateWagonGlance( b3WorldId world );
void CreateWagonSwipe( b3WorldId world );
void CreateWagonHeadOn( b3WorldId world );
void CreateWagonCrash( b3WorldId world );
void CreateWagonHill( b3WorldId world );
void CreateWagonLedge( b3WorldId world );
void CreateWagonCurb( b3WorldId world );
void StepWagon( b3WorldId world, int step );
void StepWagonCurb( b3WorldId world, int step );
bool AfterWagon( b3WorldId world );

// random_world.c
void CreateRandomWorld( b3WorldId world, Random* r );
void StepRandomWorld( b3WorldId world, Random* r, int step );
// The same with sensors on every type of body, and with some that are fast.
void CreateSensorWorld( b3WorldId world, Random* r );

// The same on a mesh, with some in the air.
void CreateMeshWorld( b3WorldId world, Random* r );

// on_meshes.c
void CreateMeshFall( b3WorldId world, Random* r );
bool AfterMeshFall( b3WorldId world );
void CreateMeshDrops( b3WorldId world, Random* r );
void CreateMeshMix( b3WorldId world, Random* r );
void CreateGhosts( b3WorldId world, Random* r );
bool AfterGhosts( b3WorldId world );

// The same on height fields and compounds.
void CreateTerrainWorld( b3WorldId world, Random* r );

// on_terrain.c
void CreateWavePile_( b3WorldId world, Random* r );
bool AfterWavePile( b3WorldId world );
void CreateFieldGhosts( b3WorldId world, Random* r );
bool AfterFieldGhosts( b3WorldId world );
void CreateTerrainTiles( b3WorldId world, Random* r );

// own.c, for the others too.
b3BodyId AddGround( b3WorldId world, float halfWidth );
// A body of any of the shapes there are, about as large as `size`.
void AddAnyShape( b3BodyId body, Random* r, const b3ShapeDef* def, float size );
