// Writes scenes, for both sides to play.
//
//   scenes list                      their names, and how many of each there are
//   scenes write NAME SEED FILE      one of them
#include "record.h"
#include "scenes.h"

#include "../joints.h"
#include "../stream.h"

#include "benchmarks.h"
#include "determinism.h"
#include "overflow_color.h"
#include "utils.h"

#include <stdlib.h>
#include <string.h>

// Those of Box3D take no random numbers of ours.
#define PLAIN( NAME )                                                                                                                \
	static void NAME##_( b3WorldId world, Random* r )                                                                                \
	{                                                                                                                                \
		(void)r;                                                                                                                     \
		NAME( world );                                                                                                               \
	}
#define PLAIN_STEP( NAME )                                                                                                           \
	static void NAME##_( b3WorldId world, Random* r, int step )                                                                      \
	{                                                                                                                                \
		(void)r;                                                                                                                     \
		NAME( world, step );                                                                                                         \
	}
PLAIN( CreateLargePyramid )
PLAIN( CreateWidePyramid )
PLAIN( CreateManyPyramids )
PLAIN( CreateConvexPile )
PLAIN( CreateJunkyard )
PLAIN( CreateWasher )
PLAIN( CreateSleep )
PLAIN( CreateLargeWorld )
PLAIN( CreateOverflowColorPile )
PLAIN( CreateJointGrid )
PLAIN( CreateWagonFlat )
PLAIN( CreateWagonSlope )
PLAIN( CreateWagonGlance )
PLAIN( CreateWagonSwipe )
PLAIN( CreateWagonHeadOn )
PLAIN( CreateWagonCrash )
PLAIN( CreateWagonHill )
PLAIN( CreateWagonLedge )
PLAIN( CreateWagonCurb )
PLAIN( CreateTrees25 )
PLAIN( CreateTrees25HeightField )
PLAIN( CreateVillage )
PLAIN( CreateMeshDropBenchmark )
PLAIN( CreateRain )
PLAIN( CreateSpinner )
PLAIN_STEP( StepRain )
PLAIN_STEP( StepVillage )
PLAIN_STEP( StepWagon )
PLAIN_STEP( StepWagonCurb )
PLAIN_STEP( StepJunkyard )
PLAIN_STEP( StepSleep )
PLAIN_STEP( StepLargeWorld )

static FallingRagdollData s_ragdolls;

static void CreateRagdolls( b3WorldId world, Random* r )
{
	(void)r;
	s_ragdolls = CreateFallingRagdolls( world );
}

static bool AfterRagdolls( b3WorldId world )
{
	bool over = UpdateFallingRagdolls( world, &s_ragdolls );
	// The number that Box3D's own test of determinism expects. It is only of the ragdolls.
	if ( over && s_ragdolls.hash != 0xACFD7F3B )
	{
		Fail( "ragdolls ends with %08x, and Box3D says that it is acfd7f3b", s_ragdolls.hash );
	}
	return over;
}

static FallingHingeData s_hinges;

static void CreateHinges( b3WorldId world, Random* r )
{
	(void)r;
	s_hinges = CreateFallingHinges( world );
}

static bool AfterHinges( b3WorldId world )
{
	return UpdateFallingHinges( world, &s_hinges );
}

static QuerySpawnData s_querySpawn;

static void CreateQuerySpawn_( b3WorldId world, Random* r )
{
	(void)r;
	s_querySpawn = CreateQuerySpawn( world );
}

static bool AfterQuerySpawn( b3WorldId world )
{
	return UpdateQuerySpawn( world, &s_querySpawn );
}

#ifdef SCENES_LARGE
#define STEPS( SMALL, LARGE ) LARGE
#else
#define STEPS( SMALL, LARGE ) SMALL
#endif

static const SceneCode s_scenes[] = {
#ifndef SCENES_LARGE
	{ "falling-box", 5, 200, NULL, CreateFallingBox },
	{ "stacks", 3, 300, NULL, CreateStacks },
	{ "pyramids", 1, 200, NULL, CreateSmallPyramids },
	{ "pile", 5, 300, NULL, CreatePile },
	{ "bounces", 3, 300, NULL, CreateBounces },
	{ "fast", 5, 120, NULL, CreateFast },
	{ "sensor-world", 40, 300, NULL, CreateSensorWorld, StepRandomWorld, RunsAway },
	{ "random-world", 40, 300, NULL, CreateRandomWorld, StepRandomWorld, RunsAway },
	{ "overflow", 1, 200, NULL, CreateOverflowColorPile_ },
	// The number that Box3D's own test of determinism expects.
	{ "query-spawn", 1, 1000, NULL, CreateQuerySpawn_, NULL, AfterQuerySpawn, 0xF3AD9BA6 },
	{ "wide-pyramid", 1, 300, NULL, CreateWidePyramid_ },
	{ "contraptions", 40, 200, NULL, CreateContraptions, NULL, RunsAway },
	{ "joint-fan", 4, 200, NULL, CreateJointFan, NULL, RunsAway },
	// This ends when all sleep.
	{ "hinges", 1, 1000, NULL, CreateHinges, NULL, AfterHinges },
	{ "wagon-flat", 1, 600, NULL, CreateWagonFlat_, StepWagon_, AfterWagon },
	{ "wagon-slope", 1, 600, NULL, CreateWagonSlope_, StepWagon_, AfterWagon },
	{ "wagon-glance", 1, 1500, NULL, CreateWagonGlance_, StepWagon_, AfterWagon },
	{ "wagon-swipe", 1, 900, NULL, CreateWagonSwipe_, StepWagon_, AfterWagon },
	{ "wagon-head-on", 1, 1500, NULL, CreateWagonHeadOn_, StepWagon_, AfterWagon },
	{ "wagon-crash", 1, 1200, NULL, CreateWagonCrash_, StepWagon_, AfterWagon },
	{ "wagon-hill", 1, 600, NULL, CreateWagonHill_, StepWagon_, AfterWagon },
	{ "wagon-ledge", 1, 360, NULL, CreateWagonLedge_, StepWagon_, AfterWagon },
	{ "wagon-curb", 1, 480, NULL, CreateWagonCurb_, StepWagonCurb_, AfterWagon },
#endif
	{ "large-pyramid", 1, STEPS( 200, 200 ), NULL, CreateLargePyramid_ },
	{ "many-pyramids", 1, STEPS( 100, 100 ), NULL, CreateManyPyramids_ },
	{ "convex-pile", 1, STEPS( 150, 500 ), GetConvexPileCapacity, CreateConvexPile_ },
	{ "sleep", 1, STEPS( 300, 300 ), GetSleepCapacity, CreateSleep_, StepSleep_ },
	{ "junkyard", 1, STEPS( 200, 500 ), GetJunkyardCapacity, CreateJunkyard_, StepJunkyard_ },
	{ "washer", 1, STEPS( 200, 1000 ), GetWasherCapacity, CreateWasher_ },
	{ "shower", 1, STEPS( 300, 400 ), NULL, CreateShower, StepShower },
	{ "joint-grid", 1, STEPS( 300, 500 ), NULL, CreateJointGrid_ },
	{ "ragdoll-rain", 1, STEPS( 400, 1000 ), NULL, CreateRagdollRain, StepRagdollRain },
	{ "box-spinner", 1, STEPS( 300, 1400 ), NULL, CreateBoxSpinner },
#ifndef SCENES_LARGE
	// A million bodies when it is large: a text is not the way to say that.
	{ "large-world", 1, 300, GetLargeWorldCapacity, CreateLargeWorld_, StepLargeWorld_ },
#endif
	{ "trees", 1, STEPS( 200, 500 ), NULL, CreateTrees25_ },
	{ "mesh-drop", 1, STEPS( 170, 170 ), NULL, CreateMeshDropBenchmark_ },
	{ "rain", 1, STEPS( 400, 400 ), GetRainCapacity, CreateRain_, StepRain_ },
	{ "spinner", 1, STEPS( 300, 800 ), GetSpinnerCapacity, CreateSpinner_ },
#ifndef SCENES_LARGE
	{ "mesh-world", 40, 300, NULL, CreateMeshWorld, StepRandomWorld, RunsAway },
	{ "mesh-fall", 1, 400, NULL, CreateMeshFall, NULL, AfterMeshFall },
	// This ends when all sleep.
	{ "ragdolls", 1, 1000, NULL, CreateRagdolls, NULL, AfterRagdolls },
	{ "mesh-drops", 8, 300, NULL, CreateMeshDrops },
	{ "mesh-mix", 4, 180, NULL, CreateMeshMix },
	{ "ghosts", 90, 240, NULL, CreateGhosts, NULL, AfterGhosts },
#endif
	{ "trees-on-field", 1, STEPS( 200, 500 ), NULL, CreateTrees25HeightField_ },
	{ "village", 1, STEPS( 300, 600 ), GetVillageCapacity, CreateVillage_, StepVillage_ },
#ifndef SCENES_LARGE
	// This ends when all sleep.
	{ "wave-pile", 1, 400, NULL, CreateWavePile_, NULL, AfterWavePile },
	{ "terrain-tiles", 4, 240, NULL, CreateTerrainTiles },
	{ "terrain-world", 40, 300, NULL, CreateTerrainWorld, StepRandomWorld, RunsAway },
	{ "field-ghosts", 45, 240, NULL, CreateFieldGhosts, NULL, AfterFieldGhosts },
#endif
};

static int s_seed;

int SceneSeed( void )
{
	return s_seed;
}

static void Write( const char* name, int seed, const char* path )
{
	s_seed = seed;
	for ( size_t i = 0; i < sizeof( s_scenes ) / sizeof( s_scenes[0] ); ++i )
	{
		const SceneCode* scene = s_scenes + i;
		if ( strcmp( scene->name, name ) != 0 )
		{
			continue;
		}
		Random r = RandomFor( (uint64_t)seed, i );
		StartRecording( path, name );
		b3WorldDef def = b3DefaultWorldDef();
		if ( scene->capacity != NULL )
		{
			scene->capacity( &def.capacity );
		}
		b3WorldId world = b3CreateWorld( &def );
		scene->create( world, &r );
		bool over = false;
		for ( int step = 0; step < scene->steps && over == false; ++step )
		{
			if ( scene->before != NULL )
			{
				scene->before( world, &r, step );
			}
			b3World_Step( world, 1.0f / 60.0f, 4 );
			over = scene->after != NULL && scene->after( world );
		}
		uint32_t hash = RecordedHash();
		if ( scene->hash != 0 && ( over == false || hash != scene->hash ) )
		{
			Fail( "%s ends with %08x, and Box3D says that it is %08x", name, hash, scene->hash );
		}
		StopRecording( world );
		return;
	}
	Fail( "no scene is called %s", name );
}

// What Box3D says goes out before it stops the program.
static int OnAssert( const char* condition, const char* file, int line )
{
	Fail( "%s, line %d: %s", file, line, condition );
}

int main( int argc, char** argv )
{
	b3SetAssertFcn( OnAssert );
	if ( argc == 2 && strcmp( argv[1], "list" ) == 0 )
	{
		for ( size_t i = 0; i < sizeof( s_scenes ) / sizeof( s_scenes[0] ); ++i )
		{
			printf( "%s %d\n", s_scenes[i].name, s_scenes[i].seeds );
		}
		return 0;
	}
	if ( argc == 5 && strcmp( argv[1], "write" ) == 0 )
	{
		Write( argv[2], atoi( argv[3] ), argv[4] );
		return 0;
	}
	fprintf( stderr, "usage: scenes list\n       scenes write NAME SEED FILE\n" );
	return 2;
}
