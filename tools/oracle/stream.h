// What both sides write: records with named fields, in little endian.
//
// A file is "b3io", a u32 with the version, and then a u32 before each thing:
//   0            a new kind of record. Kinds are numbered from 1, in this order. Its name, the number of its fields in a byte, and
//                for each a byte with its type (one of "uiUf") and its name. A name is a byte with its length, and its bytes.
//   KIND         a record: the bits of its fields one after another, four bytes each, eight for a "U".
//   INPUT        a u64: what follows, until the next one, is about this input, or this step of a world.
//   END          a u64 with the number of records. A file without it was cut short.
//
// pkg/bbox3d-parity/stream.blood writes the same.
#pragma once

#include "box3d/math_functions.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define STREAM_VERSION 1u
#define STREAM_INPUT 0xFFFFFFFEu
#define STREAM_END 0xFFFFFFFFu
#define MAX_KINDS 256
#define MAX_FIELDS 128
#define MAX_NAME 64

typedef struct Kind
{
	char name[MAX_NAME];
	int count;
	char types[MAX_FIELDS];
	char fields[MAX_FIELDS][MAX_NAME];
} Kind;

typedef struct Writer
{
	FILE* file;
	uint8_t* bytes;
	size_t size, capacity;
	Kind* kinds;
	int kindCount;
	// The record being written: its kind, its next field, where it starts, and whether it is the first of its kind.
	int kind, field;
	size_t start;
	bool fresh, open;
	uint64_t records;
} Writer;

void OpenWriter( Writer* w, const char* path );
void CloseWriter( Writer* w );

void BeginInput( Writer* w, uint64_t input );

// Between these two go the fields: the same ones, in the same order, in every record of a kind.
// What there may be more or fewer of goes in records of its own.
void Begin( Writer* w, const char* kind );
void End( Writer* w );

void PutU32( Writer* w, const char* name, uint32_t v );
void PutI32( Writer* w, const char* name, int32_t v );
void PutU64( Writer* w, const char* name, uint64_t v );
void PutF32( Writer* w, const char* name, float v );
void PutBool( Writer* w, const char* name, bool v );
void PutVec2( Writer* w, const char* name, b3Vec2 v );
void PutVec3( Writer* w, const char* name, b3Vec3 v );
void PutQuat( Writer* w, const char* name, b3Quat v );
void PutMatrix3( Writer* w, const char* name, b3Matrix3 v );
void PutTransform( Writer* w, const char* name, b3Transform v );
void PutAABB( Writer* w, const char* name, b3AABB v );

_Noreturn void Fail( const char* format, ... );
