// What Box3D makes of each case, written down for tools/parity.sh to compare with bbox3d.
//
//   oracle cases                               the names of the cases, how many inputs to give each, with how
//                                             many seeds, and which other builds of Box3D say the same
//   oracle run CASE SEED COUNT FILE [FIRST]    COUNT inputs from FIRST on (0), and what comes out, to FILE
//   oracle play SCENE FILE                     plays a scene (scene.h), and writes what comes of each step to FILE
//   oracle bench SCENE...                     how long each takes to play, in nanoseconds, without its first step, and how often
//                                             the steps asked for memory
//                                             With THREADS in the environment, so many make each step.
//   oracle record SCENE FILE FROM              plays a scene and saves a recording of it, from the end of step FROM on
//   oracle replay RECORDING FILE               plays a recording, of either side, and writes where everything is after each frame
//   oracle compare BOX3D BBOX3D                the first difference between two files, or how much is the same
//   oracle spoil FILE COPY                     the same with a bit changed, which `compare` has to find
//   oracle about                               the build of Box3D that this is
#include "compare.h"
#include "random.h"
#include "recordings.h"
#include "scene.h"
#include "simd.h"
#include "stream.h"

#include "box3d/box3d.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#if defined( _WIN32 )
#include <malloc.h>
#endif

typedef void CaseFcn( Writer* w, Random* r );

#define CASE( NAME, FUNCTION, COUNT, SEEDS ) CaseFcn FUNCTION;
#define WIDE_CASE CASE
#include "cases.h"
#undef CASE
#undef WIDE_CASE

static const struct
{
	const char* name;
	CaseFcn* function;
	int count, seeds;
	// The builds of Box3D that have to say the same as the one for AVX2.
	const char* builds;
} s_cases[] = {
#define CASE( NAME, FUNCTION, COUNT, SEEDS ) { NAME, FUNCTION, COUNT, SEEDS, "sse2,scalar" },
#define WIDE_CASE( NAME, FUNCTION, COUNT, SEEDS ) { NAME, FUNCTION, COUNT, SEEDS, "sse2" },
#include "cases.h"
#undef CASE
#undef WIDE_CASE
};

int b3GetSIMDWidth( void );

static uint64_t Number( const char* text )
{
	char* end;
	uint64_t n = strtoull( text, &end, 10 );
	if ( *text < '0' || *text > '9' || *end != 0 )
	{
		Fail( "not a number: %s", text );
	}
	return n;
}

static uint64_t s_allocations;

static void* CountedAlloc( size_t size, int32_t alignment )
{
	s_allocations += 1;
#if defined( _WIN32 )
	return _aligned_malloc( size, alignment );
#else
	return aligned_alloc( alignment, ( size + alignment - 1 ) / alignment * alignment );
#endif
}

static void CountedFree( void* memory, size_t size )
{
	(void)size;
#if defined( _WIN32 )
	_aligned_free( memory );
#else
	free( memory );
#endif
}

static void Bench( const char* path )
{
	const char* name = path;
	for ( const char* at = path; *at != 0; ++at )
	{
		if ( *at == '/' || *at == '\\' )
		{
			name = at + 1;
		}
	}
	Scene* scene = LoadScene( path );
	PlayResult result = PlayScene( scene, NULL, NULL );
	printf( "%.*s\t%.0f", (int)strcspn( name, "." ), name, 1e6 * result.milliseconds );
	// Counted apart, for what is timed has the allocator that Box3D comes with.
	b3SetAllocator( CountedAlloc, CountedFree );
	result = PlayScene( scene, NULL, &s_allocations );
	b3SetAllocator( NULL, NULL );
	printf( "\t%" PRIu64 "\t%d steps, %08" PRIx32 "\n", result.allocations, CountSteps( scene ), result.hash );
	fflush( stdout );
}

static void Run( const char* name, uint64_t seed, uint64_t count, const char* path, uint64_t first )
{
	for ( size_t i = 0; i < sizeof( s_cases ) / sizeof( s_cases[0] ); ++i )
	{
		if ( strcmp( s_cases[i].name, name ) != 0 )
		{
			continue;
		}
		Writer w;
		OpenWriter( &w, path );
		for ( uint64_t input = first; input < first + count; ++input )
		{
			Random r = RandomFor( seed, input );
			BeginInput( &w, input );
			s_cases[i].function( &w, &r );
		}
		CloseWriter( &w );
		return;
	}
	Fail( "no case is called %s", name );
}

// A message for each body with numbers that are none would hide all others. The bits of these are compared all the same.
static void OnLog( const char* message )
{
	(void)message;
}

int main( int argc, char** argv )
{
	b3SetLogFcn( OnLog );
	const char* command = argc > 1 ? argv[1] : "";
	if ( strcmp( command, "cases" ) == 0 )
	{
		for ( size_t i = 0; i < sizeof( s_cases ) / sizeof( s_cases[0] ); ++i )
		{
			printf( "%s %d %d %s\n", s_cases[i].name, s_cases[i].count, s_cases[i].seeds, s_cases[i].builds );
		}
		return 0;
	}
	if ( strcmp( command, "run" ) == 0 && ( argc == 6 || argc == 7 ) )
	{
		Run( argv[2], Number( argv[3] ), Number( argv[4] ), argv[5], argc == 7 ? Number( argv[6] ) : 0 );
		return 0;
	}
	if ( strcmp( command, "play" ) == 0 && argc == 4 )
	{
		Scene* scene = LoadScene( argv[2] );
		Writer w;
		OpenWriter( &w, argv[3] );
		PlayScene( scene, &w, NULL );
		CloseWriter( &w );
		return 0;
	}
	if ( strcmp( command, "record" ) == 0 && argc == 5 )
	{
		RecordScene( argv[2], argv[3], (int)Number( argv[4] ) );
		return 0;
	}
	if ( strcmp( command, "replay" ) == 0 && argc == 4 )
	{
		ReplayRecording( argv[2], argv[3] );
		return 0;
	}
	if ( strcmp( command, "bench" ) == 0 && argc > 2 )
	{
		const char* threads = getenv( "THREADS" );
		if ( threads != NULL && atoi( threads ) > 0 )
		{
			g_workerCount = atoi( threads );
		}
		for ( int i = 2; i < argc; ++i )
		{
			Bench( argv[i] );
		}
		return 0;
	}
	if ( strcmp( command, "compare" ) == 0 && argc == 4 )
	{
		return Compare( argv[2], argv[3] );
	}
	if ( strcmp( command, "spoil" ) == 0 && argc == 4 )
	{
		Spoil( argv[2], argv[3] );
		return 0;
	}
	if ( strcmp( command, "about" ) == 0 )
	{
		b3Version v = b3GetVersion();
#if defined( B3_SIMD_NONE )
		printf( "Box3D %d.%d.%d, scalar\n", v.major, v.minor, v.revision );
#else
		printf( "Box3D %d.%d.%d, %d wide\n", v.major, v.minor, v.revision, b3GetSIMDWidth() );
#endif
		return 0;
	}
	fprintf( stderr, "usage: oracle cases | about\n"
					 "       oracle run CASE SEED COUNT FILE [FIRST]\n"
					 "       oracle play SCENE FILE\n"
					 "       oracle record SCENE FILE FROM\n"
					 "       oracle replay RECORDING FILE\n"
					 "       oracle bench SCENE...\n"
					 "       oracle compare BOX3D BBOX3D\n"
					 "       oracle spoil FILE COPY\n" );
	return 2;
}
