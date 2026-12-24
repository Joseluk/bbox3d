#include "scene_read.h"

#include "stream.h"

#include <stdlib.h>
#include <string.h>

// The next word of a line, or null.
char* s_at;
int s_line;

char* Word( void )
{
	if ( *s_at == 0 )
	{
		return NULL;
	}
	char* word = s_at;
	while ( *s_at != 0 && *s_at != ' ' )
	{
		s_at += 1;
	}
	if ( *s_at == ' ' )
	{
		*s_at++ = 0;
	}
	return word;
}

uint64_t Whole( int base )
{
	char* word = Word();
	char* end = word;
	uint64_t v = word == NULL ? 0 : word[0] == '-' ? (uint64_t)strtoll( word, &end, base ) : strtoull( word, &end, base );
	if ( end == word || *end != 0 )
	{
		Fail( "line %d of the scene: a number is missing, or is not one", s_line );
	}
	return v;
}

float Float( void )
{
	uint32_t bits = (uint32_t)Whole( 16 );
	float f;
	memcpy( &f, &bits, 4 );
	return f;
}

static b3Vec3 Vec3( void )
{
	float x = Float();
	float y = Float();
	return (b3Vec3){ x, y, Float() };
}

// They live as long as the scene.
static void ReadMaterials( b3ShapeDef* def )
{
	def->materialCount = (int)Whole( 10 );
	def->materials = calloc( def->materialCount, sizeof( b3SurfaceMaterial ) );
	for ( int i = 0; i < def->materialCount; ++i )
	{
		b3SurfaceMaterial* m = def->materials + i;
		*m = b3DefaultSurfaceMaterial();
		m->friction = Float();
		m->restitution = Float();
		m->rollingResistance = Float();
		m->tangentVelocity.x = Float();
		m->tangentVelocity.y = Float();
		m->tangentVelocity.z = Float();
		m->userMaterialId = Whole( 10 );
	}
}

static const Key* FindKey( const Key* keys, const char* name )
{
	while ( keys->name != NULL && strcmp( keys->name, name ) != 0 )
	{
		keys += 1;
	}
	return keys;
}

// `more` is another table for the same definition, or null.
void ReadKeys( const Key* keys, const Key* more, void* def )
{
	for ( char* word; ( word = Word() ) != NULL; )
	{
		const Key* key = FindKey( keys, word );
		if ( key->name == NULL && more != NULL )
		{
			key = FindKey( more, word );
		}
		if ( key->name == NULL )
		{
			Fail( "line %d of the scene: no key is called %s", s_line, word );
		}
		uint8_t* at = (uint8_t*)def + key->offset;
		for ( int i = 0; i < key->count; ++i )
		{
			switch ( key->type )
			{
				case 'f':
					( (float*)at )[i] = Float();
					break;
				case 'b':
					( (bool*)at )[i] = Whole( 10 ) != 0;
					break;
				case 'm':
					ReadMaterials( (b3ShapeDef*)def );
					break;
				case 'q':
					( (uint64_t*)at )[i] = Whole( 10 );
					break;
				default:
					( (int32_t*)at )[i] = (int32_t)Whole( 10 );
			}
		}
	}
}

b3HullData* ReadHull( const char* word )
{
	b3HullData* hull = NULL;
	if ( strcmp( word, "box" ) == 0 )
	{
		float f[10];
		for ( int i = 0; i < 10; ++i )
		{
			f[i] = Float();
		}
		b3Transform transform = { { f[3], f[4], f[5] }, { { f[6], f[7], f[8] }, f[9] } };
		b3BoxHull box = b3MakeTransformedBoxHull( f[0], f[1], f[2], transform );
		hull = b3CloneHull( &box.base );
	}
	else if ( strcmp( word, "rock" ) == 0 )
	{
		hull = b3CreateRock( Float() );
	}
	else if ( strcmp( word, "complex" ) == 0 )
	{
		hull = b3CreateComplexHull( Float() );
	}
	else if ( strcmp( word, "cylinder" ) == 0 )
	{
		float height = Float();
		float radius = Float();
		float y = Float();
		hull = b3CreateCylinder( height, radius, y, (int)Whole( 10 ) );
	}
	else if ( strcmp( word, "cone" ) == 0 )
	{
		float height = Float();
		float radius1 = Float();
		float radius2 = Float();
		hull = b3CreateCone( height, radius1, radius2, (int)Whole( 10 ) );
	}
	else if ( strcmp( word, "points" ) == 0 )
	{
		int most = (int)Whole( 10 );
		int count = (int)Whole( 10 );
		b3Vec3* points = malloc( ( count + 1 ) * sizeof( b3Vec3 ) );
		for ( int i = 0; i < count; ++i )
		{
			points[i].x = Float();
			points[i].y = Float();
			points[i].z = Float();
		}
		hull = b3CreateHull( points, count, most );
		free( points );
	}
	else
	{
		return NULL;
	}
	if ( hull == NULL )
	{
		Fail( "line %d of the scene: Box3D makes no hull of this", s_line );
	}
	return hull;
}

b3MeshData* ReadMesh( const char* word )
{
	b3MeshData* mesh = NULL;
	if ( strcmp( word, "grid" ) == 0 )
	{
		int nx = (int)Whole( 10 );
		int nz = (int)Whole( 10 );
		float cell = Float();
		int materials = (int)Whole( 10 );
		mesh = b3CreateGridMesh( nx, nz, cell, materials, Whole( 10 ) != 0 );
	}
	else if ( strcmp( word, "wave" ) == 0 )
	{
		int nx = (int)Whole( 10 );
		int nz = (int)Whole( 10 );
		float cell = Float();
		float amplitude = Float();
		float rows = Float();
		mesh = b3CreateWaveMesh( nx, nz, cell, amplitude, rows, Float() );
	}
	else if ( strcmp( word, "torus" ) == 0 )
	{
		int radial = (int)Whole( 10 );
		int tubular = (int)Whole( 10 );
		float radius = Float();
		mesh = b3CreateTorusMesh( radial, tubular, radius, Float() );
	}
	else if ( strcmp( word, "box-mesh" ) == 0 )
	{
		b3Vec3 center = Vec3();
		b3Vec3 extent = Vec3();
		mesh = b3CreateBoxMesh( center, extent, Whole( 10 ) != 0 );
	}
	else if ( strcmp( word, "hollow-box" ) == 0 )
	{
		b3Vec3 center = Vec3();
		mesh = b3CreateHollowBoxMesh( center, Vec3() );
	}
	else if ( strcmp( word, "platform" ) == 0 )
	{
		b3Vec3 center = Vec3();
		float height = Float();
		float top = Float();
		mesh = b3CreatePlatformMesh( center, height, top, Float() );
	}
	else if ( strcmp( word, "triangles" ) == 0 )
	{
		b3MeshDef def = { 0 };
		def.weldVertices = Whole( 10 ) != 0;
		def.weldTolerance = Float();
		def.useMedianSplit = Whole( 10 ) != 0;
		def.identifyEdges = Whole( 10 ) != 0;
		def.clockWiseWinding = Whole( 10 ) != 0;
		def.vertexCount = (int)Whole( 10 );
		def.triangleCount = (int)Whole( 10 );
		bool materials = Whole( 10 ) != 0;
		def.vertices = malloc( ( def.vertexCount + 1 ) * sizeof( b3Vec3 ) );
		for ( int i = 0; i < def.vertexCount; ++i )
		{
			def.vertices[i] = Vec3();
		}
		def.indices = malloc( ( 3 * def.triangleCount + 1 ) * sizeof( int32_t ) );
		for ( int i = 0; i < 3 * def.triangleCount; ++i )
		{
			def.indices[i] = (int32_t)Whole( 10 );
		}
		if ( materials )
		{
			def.materialIndices = malloc( def.triangleCount + 1 );
			for ( int i = 0; i < def.triangleCount; ++i )
			{
				def.materialIndices[i] = (uint8_t)Whole( 10 );
			}
		}
		mesh = b3CreateMesh( &def, NULL, 0 );
		free( def.vertices );
		free( def.indices );
		free( def.materialIndices );
	}
	else
	{
		return NULL;
	}
	if ( mesh == NULL )
	{
		Fail( "line %d of the scene: Box3D makes no mesh of this", s_line );
	}
	return mesh;
}

b3HeightFieldData* ReadField( const char* word )
{
	b3HeightFieldData* field = NULL;
	if ( strcmp( word, "field" ) == 0 )
	{
		b3HeightFieldDef def = { 0 };
		def.countX = (int)Whole( 10 );
		def.countZ = (int)Whole( 10 );
		def.scale = Vec3();
		def.globalMinimumHeight = Float();
		def.globalMaximumHeight = Float();
		def.clockwiseWinding = Whole( 10 ) != 0;
		bool materials = Whole( 10 ) != 0;
		int points = def.countX * def.countZ;
		int cells = ( def.countX - 1 ) * ( def.countZ - 1 );
		def.heights = malloc( points * sizeof( float ) );
		def.materialIndices = materials ? malloc( cells ) : NULL;
		for ( int i = 0; i < points; ++i )
		{
			def.heights[i] = Float();
		}
		for ( int i = 0; materials && i < cells; ++i )
		{
			def.materialIndices[i] = (uint8_t)Whole( 10 );
		}
		field = b3CreateHeightField( &def );
		free( def.heights );
		free( def.materialIndices );
	}
	else if ( strcmp( word, "wave-field" ) == 0 )
	{
		int rows = (int)Whole( 10 );
		int columns = (int)Whole( 10 );
		b3Vec3 scale = Vec3();
		float rowFrequency = Float();
		float columnFrequency = Float();
		field = b3CreateWave( rows, columns, scale, rowFrequency, columnFrequency, Whole( 10 ) != 0 );
	}
	else if ( strcmp( word, "flat-field" ) == 0 )
	{
		int rows = (int)Whole( 10 );
		int columns = (int)Whole( 10 );
		b3Vec3 scale = Vec3();
		field = b3CreateGrid( rows, columns, scale, Whole( 10 ) != 0 );
	}
	return field;
}

static b3Transform Place( void )
{
	b3Transform t;
	t.p = Vec3();
	t.q.v = Vec3();
	t.q.s = Float();
	return t;
}

b3CompoundData* ReadCompound( const char* word, b3HullData* const* hulls, b3MeshData* const* meshes )
{
	if ( strcmp( word, "compound" ) != 0 )
	{
		return NULL;
	}
	int materialCount = (int)Whole( 10 );
	b3SurfaceMaterial* materials = calloc( materialCount, sizeof( b3SurfaceMaterial ) );
	for ( int i = 0; i < materialCount; ++i )
	{
		b3SurfaceMaterial* m = materials + i;
		m->friction = Float();
		m->restitution = Float();
		m->rollingResistance = Float();
		m->tangentVelocity = Vec3();
		m->userMaterialId = Whole( 10 );
	}
	b3CompoundDef def = { 0 };
	def.capsuleCount = (int)Whole( 10 );
	def.capsules = calloc( def.capsuleCount + 1, sizeof( b3CompoundCapsuleDef ) );
	for ( int i = 0; i < def.capsuleCount; ++i )
	{
		def.capsules[i].capsule.center1 = Vec3();
		def.capsules[i].capsule.center2 = Vec3();
		def.capsules[i].capsule.radius = Float();
		def.capsules[i].material = materials[Whole( 10 )];
	}
	def.hullCount = (int)Whole( 10 );
	def.hulls = calloc( def.hullCount + 1, sizeof( b3CompoundHullDef ) );
	for ( int i = 0; i < def.hullCount; ++i )
	{
		def.hulls[i].hull = hulls[Whole( 10 )];
		def.hulls[i].transform = Place();
		def.hulls[i].material = materials[Whole( 10 )];
	}
	def.meshCount = (int)Whole( 10 );
	def.meshes = calloc( def.meshCount + 1, sizeof( b3CompoundMeshDef ) );
	b3SurfaceMaterial** own = calloc( def.meshCount + 1, sizeof( b3SurfaceMaterial* ) );
	for ( int i = 0; i < def.meshCount; ++i )
	{
		def.meshes[i].meshData = meshes[Whole( 10 )];
		def.meshes[i].transform = Place();
		def.meshes[i].scale = Vec3();
		int count = (int)Whole( 10 );
		own[i] = calloc( count + 1, sizeof( b3SurfaceMaterial ) );
		for ( int k = 0; k < count; ++k )
		{
			own[i][k] = materials[Whole( 10 )];
		}
		def.meshes[i].materials = own[i];
		def.meshes[i].materialCount = count;
	}
	def.sphereCount = (int)Whole( 10 );
	def.spheres = calloc( def.sphereCount + 1, sizeof( b3CompoundSphereDef ) );
	for ( int i = 0; i < def.sphereCount; ++i )
	{
		def.spheres[i].sphere.center = Vec3();
		def.spheres[i].sphere.radius = Float();
		def.spheres[i].material = materials[Whole( 10 )];
	}
	b3CompoundData* compound = b3CreateCompound( &def );
	for ( int i = 0; i < def.meshCount; ++i )
	{
		free( own[i] );
	}
	free( own );
	free( def.capsules );
	free( def.hulls );
	free( def.meshes );
	free( def.spheres );
	free( materials );
	return compound;
}
