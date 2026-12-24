#include "compare.h"

#include "stream.h"

#include <inttypes.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct Reader
{
	const char* path;
	FILE* file;
	Kind* kinds;
	int kindCount;
	uint64_t records;
} Reader;

typedef struct Record
{
	uint32_t tag;
	uint64_t number;
	uint64_t values[MAX_FIELDS];
} Record;

static void Read( Reader* r, void* into, size_t size )
{
	if ( fread( into, 1, size, r->file ) != size )
	{
		Fail( "%s was cut short", r->path );
	}
}

static void ReadName( Reader* r, char* name )
{
	uint8_t length;
	Read( r, &length, 1 );
	if ( length >= MAX_NAME )
	{
		Fail( "%s has too long a name", r->path );
	}
	Read( r, name, length );
	name[length] = 0;
}

static void OpenReader( Reader* r, const char* path )
{
	*r = (Reader){ .path = path, .file = fopen( path, "rb" ), .kinds = calloc( MAX_KINDS, sizeof( Kind ) ) };
	if ( r->file == NULL )
	{
		Fail( "cannot read %s", path );
	}
	setvbuf( r->file, NULL, _IOFBF, 1 << 20 );
	char magic[4];
	uint32_t version;
	Read( r, magic, 4 );
	Read( r, &version, 4 );
	if ( memcmp( magic, "b3io", 4 ) != 0 || version != STREAM_VERSION )
	{
		Fail( "%s is not of this version", path );
	}
}

// The next record, input or end, past the definitions.
static void Next( Reader* r, Record* record )
{
	for ( ;; )
	{
		Read( r, &record->tag, 4 );
		if ( record->tag == STREAM_INPUT || record->tag == STREAM_END )
		{
			Read( r, &record->number, 8 );
			if ( record->tag == STREAM_END && ( record->number != r->records || fgetc( r->file ) != EOF ) )
			{
				Fail( "%s does not end where it says", r->path );
			}
			return;
		}
		if ( record->tag > 0 )
		{
			break;
		}
		if ( r->kindCount == MAX_KINDS )
		{
			Fail( "%s has too many kinds of records", r->path );
		}
		Kind* kind = r->kinds + r->kindCount++;
		ReadName( r, kind->name );
		uint8_t count;
		Read( r, &count, 1 );
		if ( count > MAX_FIELDS )
		{
			Fail( "%s has too many fields in %s", r->path, kind->name );
		}
		kind->count = count;
		for ( int i = 0; i < count; ++i )
		{
			Read( r, kind->types + i, 1 );
			if ( strchr( "uiUf", kind->types[i] ) == NULL || kind->types[i] == 0 )
			{
				Fail( "%s has a field of an unknown type in %s", r->path, kind->name );
			}
			ReadName( r, kind->fields[i] );
		}
	}
	if ( record->tag > (uint32_t)r->kindCount )
	{
		Fail( "%s has a record of an unknown kind", r->path );
	}
	const Kind* kind = r->kinds + record->tag - 1;
	for ( int i = 0; i < kind->count; ++i )
	{
		record->values[i] = 0;
		Read( r, record->values + i, kind->types[i] == 'U' ? 8 : 4 );
	}
	r->records += 1;
}

static float AsFloat( uint64_t bits )
{
	uint32_t low = (uint32_t)bits;
	float f;
	memcpy( &f, &low, 4 );
	return f;
}

static void PrintValue( char type, uint64_t bits )
{
	switch ( type )
	{
		case 'U':
			printf( "0x%016" PRIx64 "  %" PRIu64, bits, bits );
			break;
		case 'f':
			printf( "0x%08" PRIx32 "  %.9g", (uint32_t)bits, AsFloat( bits ) );
			break;
		case 'i':
			printf( "0x%08" PRIx32 "  %" PRId32, (uint32_t)bits, (int32_t)(uint32_t)bits );
			break;
		default:
			printf( "0x%08" PRIx32 "  %" PRIu32, (uint32_t)bits, (uint32_t)bits );
	}
}

static void PrintRecord( const char* title, const Reader* r, const Record* record )
{
	const Kind* kind = r->kinds + record->tag - 1;
	printf( "%s `%s`:\n", title, kind->name );
	for ( int i = 0; i < kind->count; ++i )
	{
		printf( "    %-24s ", kind->fields[i] );
		PrintValue( kind->types[i], record->values[i] );
		printf( "\n" );
	}
}

static void Describe( const Reader* r, const Record* record )
{
	if ( record->tag == STREAM_END )
	{
		printf( "nothing more" );
	}
	else if ( record->tag == STREAM_INPUT )
	{
		printf( "input %" PRIu64, record->number );
	}
	else
	{
		printf( "a record `%s`", r->kinds[record->tag - 1].name );
	}
}

static bool SameKind( const Kind* a, const Kind* b )
{
	if ( strcmp( a->name, b->name ) != 0 || a->count != b->count || memcmp( a->types, b->types, a->count ) != 0 )
	{
		return false;
	}
	for ( int i = 0; i < a->count; ++i )
	{
		if ( strcmp( a->fields[i], b->fields[i] ) != 0 )
		{
			return false;
		}
	}
	return true;
}

int Compare( const char* theirPath, const char* ourPath )
{
	Reader theirs, ours;
	OpenReader( &theirs, theirPath );
	OpenReader( &ours, ourPath );

	static Record a, b, first;
	uint64_t input = 0, inputs = 0, values = 0, nans = 0;
	// The place of a record among those of its input, and among those of its kind there.
	uint64_t place = 0;
	static uint64_t places[MAX_KINDS];
	// Kinds that were found to be the same on both sides.
	static bool known[MAX_KINDS];

	for ( ;; )
	{
		Next( &theirs, &a );
		Next( &ours, &b );
		bool special = a.tag >= STREAM_INPUT;
		bool same = a.tag == b.tag && ( special == false || a.tag == STREAM_END || a.number == b.number );
		if ( same && special == false && known[a.tag - 1] == false )
		{
			if ( SameKind( theirs.kinds + a.tag - 1, ours.kinds + b.tag - 1 ) == false )
			{
				printf( "input %" PRIu64 ", record %" PRIu64 ": the two sides do not write the same fields.\n", input, place );
				PrintRecord( "  Box3D", &theirs, &a );
				PrintRecord( "  bbox3d", &ours, &b );
				return 1;
			}
			known[a.tag - 1] = true;
		}
		if ( same == false )
		{
			printf( "input %" PRIu64 ", record %" PRIu64 ": Box3D has ", input, place );
			Describe( &theirs, &a );
			printf( ", and bbox3d has " );
			Describe( &ours, &b );
			printf( ".\n" );
			if ( place > 0 )
			{
				PrintRecord( "  It began with", &theirs, &first );
			}
			return 1;
		}
		if ( a.tag == STREAM_END )
		{
			break;
		}
		if ( a.tag == STREAM_INPUT )
		{
			input = a.number;
			inputs += 1;
			place = 0;
			memset( places, 0, sizeof( places ) );
			continue;
		}

		const Kind* kind = theirs.kinds + a.tag - 1;
		for ( int i = 0; i < kind->count; ++i )
		{
			if ( a.values[i] == b.values[i] )
			{
				continue;
			}
			// Which NaN an operation gives is not said by C, and Clang may change it by swapping the operands. That it is one, is.
			if ( kind->types[i] == 'f' && isnan( AsFloat( a.values[i] ) ) && isnan( AsFloat( b.values[i] ) ) )
			{
				nans += 1;
				continue;
			}
			printf( "input %" PRIu64 ", `%s` number %" PRIu64 " of it, field `%s`:\n", input, kind->name, places[a.tag - 1],
					kind->fields[i] );
			printf( "  Box3D    " );
			PrintValue( kind->types[i], a.values[i] );
			printf( "\n  bbox3d   " );
			PrintValue( kind->types[i], b.values[i] );
			printf( "\n" );
			if ( place > 0 )
			{
				PrintRecord( "  The input began with", &theirs, &first );
			}
			PrintRecord( "  In Box3D's", &theirs, &a );
			return 1;
		}
		if ( place == 0 )
		{
			first = a;
		}
		place += 1;
		places[a.tag - 1] += 1;
		values += kind->count;
	}

	if ( values == 0 )
	{
		printf( "nothing was compared\n" );
		return 1;
	}
	printf( "%" PRIu64 " inputs, %" PRIu64 " records, %" PRIu64 " values: the same", inputs, theirs.records, values );
	if ( nans > 0 )
	{
		printf( " (%" PRIu64 " are NaN on both sides with other bits)", nans );
	}
	printf( "\n" );
	return 0;
}

void Spoil( const char* from, const char* to )
{
	FILE* in = fopen( from, "rb" );
	FILE* out = fopen( to, "wb" );
	if ( in == NULL || out == NULL || fseek( in, 0, SEEK_END ) != 0 )
	{
		Fail( "cannot copy %s to %s", from, to );
	}
	// The end takes twelve bytes. Before it are the last four of a value.
	long size = ftell( in );
	long at = size - 16;
	rewind( in );
	for ( long i = 0; i < size; ++i )
	{
		int byte = fgetc( in );
		fputc( i == at ? byte ^ 1 : byte, out );
	}
	fclose( in );
	if ( fclose( out ) != 0 )
	{
		Fail( "cannot write %s", to );
	}
}
