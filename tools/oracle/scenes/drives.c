// The drives of `test_vehicle.c` with Box3D's own wagon (`shared/wagon.c`). That test says what has to come of each: where Box3D passes it,
// a world with the same bits does too.
#include "scenes.h"

#include "wagon.h"

#include <math.h>

static Wagon s_wagon;
static WagonGait s_gait;
// From this step on it halts.
static int s_halt;

// A slab whose top goes through the origin, and down along x.
static void AddSlope( b3WorldId world, float slope )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -atanf( slope ) );
	b3BodyId body = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeOffsetBoxHull( 200.0f, 1.0f, 200.0f, (b3Vec3){ 0.0f, -1.0f, 0.0f } );
	b3CreateHullShape( body, &shapeDef, &box.base );
}

static void AddWagon( b3WorldId world, b3Pos position, float slope, WagonGait gait, int halt )
{
	WagonDef def = GetDefaultWagonDef();
	def.position = position;
	def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -atanf( slope ) );
	s_wagon = CreateWagon( world, &def );
	s_gait = gait;
	s_halt = halt;
}

static void AddBox( b3WorldId world, b3BodyType type, b3Pos position, b3Vec3 half, float density )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.position = position;
	b3BodyId body = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = density;
	b3BoxHull box = b3MakeBoxHull( half.x, half.y, half.z );
	b3CreateHullShape( body, &shapeDef, &box.base );
}

static void AddTree( b3WorldId world, float x, float z, float radius )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Pos){ x, 0.0f, z };
	b3BodyId body = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3HullData* hull = b3CreateCylinder( 8.0f, radius, 0.0f, 16 );
	b3CreateHullShape( body, &shapeDef, hull );
	b3DestroyHull( hull );
}

static const b3Pos s_start = { 0.0f, 0.1f, 0.0f };

void CreateWagonFlat( b3WorldId world )
{
	AddSlope( world, 0.0f );
	AddWagon( world, s_start, 0.0f, e_wagonHalt, 0 );
}

void CreateWagonSlope( b3WorldId world )
{
	AddSlope( world, 0.1f );
	AddWagon( world, s_start, 0.1f, e_wagonHalt, 0 );
}

static void AddWagonAndTree( b3WorldId world, float z, float radius, WagonGait gait, int halt )
{
	AddSlope( world, 0.0f );
	AddTree( world, 12.0f, z, radius );
	AddWagon( world, s_start, 0.0f, gait, halt );
}

void CreateWagonGlance( b3WorldId world )
{
	AddWagonAndTree( world, 0.5f, 0.2f, e_wagonTrot, 15 * 60 );
}

void CreateWagonSwipe( b3WorldId world )
{
	AddWagonAndTree( world, 1.0f, 0.3f, e_wagonTrot, 15 * 60 );
}

void CreateWagonHeadOn( b3WorldId world )
{
	AddWagonAndTree( world, 0.0f, 0.3f, e_wagonWalk, 15 * 60 );
}

void CreateWagonCrash( b3WorldId world )
{
	AddWagonAndTree( world, 0.0f, 0.3f, e_wagonGallop, 10 * 60 );
}

void CreateWagonHill( b3WorldId world )
{
	AddSlope( world, -0.12f );
	AddWagon( world, s_start, -0.12f, e_wagonCanter, INT32_MAX );
}

void CreateWagonLedge( b3WorldId world )
{
	AddSlope( world, 0.0f );
	AddBox( world, b3_staticBody, (b3Pos){ -10.0f, 0.75f, 0.0f }, (b3Vec3){ 20.0f, 0.75f, 5.0f }, 1000.0f );
	AddWagon( world, (b3Pos){ -5.0f, 1.6f, 0.0f }, 0.0f, e_wagonCanter, INT32_MAX );
}

// A curb under its left wheels, light crates, and a trunk that the horse brushes.
void CreateWagonCurb( b3WorldId world )
{
	AddSlope( world, 0.0f );
	AddBox( world, b3_staticBody, (b3Pos){ 60.0f, 0.05f, -5.0f }, (b3Vec3){ 50.0f, 0.05f, 5.0f }, 1000.0f );
	for ( int i = 0; i < 3; ++i )
	{
		AddBox( world, b3_dynamicBody, (b3Pos){ 4.0f + 1.5f * (float)i, 0.08f, 0.725f }, (b3Vec3){ 0.3f, 0.08f, 0.3f }, 150.0f );
	}
	AddTree( world, 13.0f, -1.5f, 0.25f );
	AddWagon( world, s_start, 0.0f, e_wagonTrot, INT32_MAX );
}

static void Drive( float steer, int step )
{
	WagonInput input = { s_gait, steer, false };
	if ( step >= s_halt )
	{
		input = (WagonInput){ e_wagonHalt, 0.0f, true };
	}
	UpdateWagon( &s_wagon, input, 1.0f / 60.0f );
}

void StepWagon( b3WorldId world, int step )
{
	(void)world;
	Drive( 0.0f, step );
}

void StepWagonCurb( b3WorldId world, int step )
{
	(void)world;
	Drive( step < 240 ? 0.05f : -0.05f, step );
}

bool AfterWagon( b3WorldId world )
{
	(void)world;
	UpdateWagonResults( &s_wagon, 1.0f / 60.0f );
	return false;
}
