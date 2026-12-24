// Reads what a line of a scene is made of.
#pragma once

#include "scene.h"

// Where in the line it is, which ends with a zero, and the number of the line.
extern char* s_at;
extern int s_line;

// The next word, or null.
char* Word( void );
uint64_t Whole( int base );
float Float( void );
// `more` is another table for the same definition, or null.
void ReadKeys( const Key* keys, const Key* more, void* def );

// Makes a hull or a mesh, if that is what the line that begins with `word` asks for, or else null.
b3HullData* ReadHull( const char* word );
b3MeshData* ReadMesh( const char* word );
b3HeightFieldData* ReadField( const char* word );
// Of hulls and meshes that were made before.
b3CompoundData* ReadCompound( const char* word, b3HullData* const* hulls, b3MeshData* const* meshes );
