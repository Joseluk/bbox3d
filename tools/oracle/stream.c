#include "stream.h"

#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

void Fail( const char* format, ... )
{
	va_list args;
	va_start( args, format );
	fprintf( stderr, "oracle: " );
	vfprintf( stderr, format, args );
	fprintf( stderr, "\n" );
	va_end( args );
	exit( 2 );
}

static void Raw( Writer* w, const void* data, size_t size )
{
	if ( w->size + size > w->capacity )
	{
		w->capacity = 2 * ( w->size + size ) + 4096;
		w->bytes = realloc( w->bytes, w->capacity );
		if ( w->bytes == NULL )
		{
			Fail( "out of memory" );
		}
	}
	memcpy( w->bytes + w->size, data, size );
	w->size += size;
}

static void Tag( Writer* w, uint32_t tag )
{
	Raw( w, &tag, 4 );
}

static void Name( Writer* w, const char* name )
{
	uint8_t length = (uint8_t)strlen( name );
	Raw( w, &length, 1 );
	Raw( w, name, length );
}

static void Flush( Writer* w )
{
	if ( fwrite( w->bytes, 1, w->size, w->file ) != w->size )
	{
		Fail( "cannot write" );
	}
	w->size = 0;
}

void OpenWriter( Writer* w, const char* path )
{
	*w = (Writer){ .file = fopen( path, "wb" ), .kinds = calloc( MAX_KINDS, sizeof( Kind ) ) };
	if ( w->file == NULL )
	{
		Fail( "cannot write %s", path );
	}
	Raw( w, "b3io", 4 );
	Tag( w, STREAM_VERSION );
}

void CloseWriter( Writer* w )
{
	Tag( w, STREAM_END );
	Raw( w, &w->records, 8 );
	Flush( w );
	if ( fclose( w->file ) != 0 )
	{
		Fail( "cannot write" );
	}
	free( w->bytes );
	free( w->kinds );
}

void BeginInput( Writer* w, uint64_t input )
{
	if ( w->size > 1 << 20 )
	{
		Flush( w );
	}
	Tag( w, STREAM_INPUT );
	Raw( w, &input, 8 );
}

void Begin( Writer* w, const char* kind )
{
	if ( w->open )
	{
		Fail( "%s begins inside %s", kind, w->kinds[w->kind].name );
	}
	// Most often it is the same as the last one, or the one after it.
	int found = -1;
	for ( int i = 0; i < w->kindCount; ++i )
	{
		int k = ( w->kind + i ) % w->kindCount;
		if ( strcmp( w->kinds[k].name, kind ) == 0 )
		{
			found = k;
			break;
		}
	}
	w->fresh = found < 0;
	if ( w->fresh )
	{
		if ( w->kindCount == MAX_KINDS || strlen( kind ) >= MAX_NAME )
		{
			Fail( "too many kinds of records, or too long a name: %s", kind );
		}
		found = w->kindCount++;
		strcpy( w->kinds[found].name, kind );
	}
	w->kind = found;
	w->field = 0;
	w->open = true;
	w->start = w->size;
	Tag( w, (uint32_t)found + 1 );
}

void End( Writer* w )
{
	Kind* kind = w->kinds + w->kind;
	if ( w->fresh )
	{
		// What it is made of is known only now, and goes before it.
		size_t length = w->size - w->start;
		uint8_t* record = malloc( length );
		memcpy( record, w->bytes + w->start, length );
		w->size = w->start;
		Tag( w, 0 );
		Name( w, kind->name );
		uint8_t count = (uint8_t)w->field;
		kind->count = w->field;
		Raw( w, &count, 1 );
		for ( int i = 0; i < kind->count; ++i )
		{
			Raw( w, kind->types + i, 1 );
			Name( w, kind->fields[i] );
		}
		Raw( w, record, length );
		free( record );
	}
	else if ( w->field != kind->count )
	{
		Fail( "a record %s with %d fields, where the first had %d", kind->name, w->field, kind->count );
	}
	w->open = false;
	w->records += 1;
}

static void Put( Writer* w, char type, const char* name, const char* part, const void* bits )
{
	Kind* kind = w->kinds + w->kind;
	if ( w->open == false )
	{
		Fail( "field %s%s outside of a record", name, part );
	}
	size_t length = strlen( name );
	if ( w->fresh )
	{
		if ( w->field == MAX_FIELDS || length + strlen( part ) >= MAX_NAME )
		{
			Fail( "too many fields in %s, or too long a name: %s%s", kind->name, name, part );
		}
		kind->types[w->field] = type;
		snprintf( kind->fields[w->field], MAX_NAME, "%s%s", name, part );
	}
	else if ( w->field >= kind->count || kind->types[w->field] != type || strncmp( kind->fields[w->field], name, length ) != 0 ||
			  strcmp( kind->fields[w->field] + length, part ) != 0 )
	{
		Fail( "field %s%s of a record %s is not the one that the first had there", name, part, kind->name );
	}
	w->field += 1;
	Raw( w, bits, type == 'U' ? 8 : 4 );
}

void PutU32( Writer* w, const char* name, uint32_t v )
{
	Put( w, 'u', name, "", &v );
}

void PutI32( Writer* w, const char* name, int32_t v )
{
	Put( w, 'i', name, "", &v );
}

void PutU64( Writer* w, const char* name, uint64_t v )
{
	Put( w, 'U', name, "", &v );
}

void PutF32( Writer* w, const char* name, float v )
{
	Put( w, 'f', name, "", &v );
}

void PutBool( Writer* w, const char* name, bool v )
{
	uint32_t bits = v ? 1 : 0;
	Put( w, 'u', name, "", &bits );
}

void PutVec2( Writer* w, const char* name, b3Vec2 v )
{
	Put( w, 'f', name, ".x", &v.x );
	Put( w, 'f', name, ".y", &v.y );
}

void PutVec3( Writer* w, const char* name, b3Vec3 v )
{
	Put( w, 'f', name, ".x", &v.x );
	Put( w, 'f', name, ".y", &v.y );
	Put( w, 'f', name, ".z", &v.z );
}

void PutQuat( Writer* w, const char* name, b3Quat v )
{
	PutVec3( w, name, v.v );
	Put( w, 'f', name, ".s", &v.s );
}

void PutMatrix3( Writer* w, const char* name, b3Matrix3 v )
{
	static const char* parts[9] = { ".cx.x", ".cx.y", ".cx.z", ".cy.x", ".cy.y", ".cy.z", ".cz.x", ".cz.y", ".cz.z" };
	const float* f = &v.cx.x;
	for ( int i = 0; i < 9; ++i )
	{
		Put( w, 'f', name, parts[i], f + i );
	}
}

void PutTransform( Writer* w, const char* name, b3Transform v )
{
	Put( w, 'f', name, ".p.x", &v.p.x );
	Put( w, 'f', name, ".p.y", &v.p.y );
	Put( w, 'f', name, ".p.z", &v.p.z );
	Put( w, 'f', name, ".q.x", &v.q.v.x );
	Put( w, 'f', name, ".q.y", &v.q.v.y );
	Put( w, 'f', name, ".q.z", &v.q.v.z );
	Put( w, 'f', name, ".q.s", &v.q.s );
}

void PutAABB( Writer* w, const char* name, b3AABB v )
{
	static const char* parts[6] = { ".lower.x", ".lower.y", ".lower.z", ".upper.x", ".upper.y", ".upper.z" };
	const float f[6] = { v.lowerBound.x, v.lowerBound.y, v.lowerBound.z, v.upperBound.x, v.upperBound.y, v.upperBound.z };
	for ( int i = 0; i < 6; ++i )
	{
		Put( w, 'f', name, parts[i], f + i );
	}
}
