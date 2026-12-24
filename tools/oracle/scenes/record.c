// Writes down what the code of a scene calls, as ../scene.h says, and calls Box3D. Each function here goes before one of its own.
#include "record.h"

#include "../scene.h"
#include "../scene_joints.h"
#include "../stream.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

static FILE* s_file;
static b3BodyId* s_bodies;
static int s_bodyCount;
static int s_shapeCount;
// By their own hash.
static uint64_t* s_hulls;
static int s_hullCount;
static int s_jointCount;
static uint64_t* s_meshes;
static int s_meshCount;
static uint64_t* s_fields;
static int s_fieldCount;
// Compounds have no hash. These stay where they are until the scene is over.
static const b3CompoundData** s_compounds;
static int s_compoundCount;

void StartRecording( const char* path, const char* name )
{
	s_file = fopen( path, "wb" );
	if ( s_file == NULL )
	{
		Fail( "cannot write %s", path );
	}
	s_bodyCount = 0;
	s_shapeCount = 0;
	s_jointCount = 0;
	s_hullCount = 0;
	s_meshCount = 0;
	s_fieldCount = 0;
	s_compoundCount = 0;
	fprintf( s_file, "# %s\n", name );
}

uint32_t RecordedHash( void )
{
	return HashBodies( s_bodies, s_bodyCount );
}

void StopRecording( b3WorldId world )
{
	fprintf( s_file, "end %08" PRIx32 "\n", RecordedHash() );
	if ( fclose( s_file ) != 0 )
	{
		Fail( "cannot write a scene" );
	}
	b3DestroyWorld( world );
}

static void Floats( const float* f, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		uint32_t bits;
		memcpy( &bits, f + i, 4 );
		fprintf( s_file, " %08" PRIx32, bits );
	}
}

static void Vec( b3Vec3 v )
{
	Floats( &v.x, 3 );
}

static void Quat( b3Quat q )
{
	Vec( q.v );
	Floats( &q.s, 1 );
}

static void Line( void )
{
	fputc( '\n', s_file );
}

// A number that goes in the user data, where 0 is nothing.
static int BodyNumber( b3BodyId id )
{
	return (int)(intptr_t)b3Body_GetUserData( id ) - 1;
}

b3WorldId Record_CreateWorld( const b3WorldDef* def )
{
	b3WorldDef defaults = b3DefaultWorldDef();
	fprintf( s_file, "world" );
	WriteKeys( s_file, g_worldKeys, def, &defaults );
	Line();
	return b3CreateWorld( def );
}

void Record_Step( b3WorldId world, float timeStep, int subStepCount )
{
	fprintf( s_file, "step" );
	Floats( &timeStep, 1 );
	fprintf( s_file, " %d\n", subStepCount );
	b3World_Step( world, timeStep, subStepCount );
}

void Record_SetGravity( b3WorldId world, b3Vec3 gravity )
{
	fprintf( s_file, "gravity" );
	Vec( gravity );
	Line();
	b3World_SetGravity( world, gravity );
}

void Record_EnableSleeping( b3WorldId world, bool flag )
{
	fprintf( s_file, "sleeping %d\n", flag );
	b3World_EnableSleeping( world, flag );
}

void Record_SetHitEventThreshold( b3WorldId world, float value )
{
	fprintf( s_file, "hit-threshold" );
	Floats( &value, 1 );
	Line();
	b3World_SetHitEventThreshold( world, value );
}

// A scene can say no filter for a query. One with a filter changes nothing in the world, so it is not written.
static bool IsPlain( b3QueryFilter filter )
{
	b3QueryFilter defaults = b3DefaultQueryFilter();
	return filter.categoryBits == defaults.categoryBits && filter.maskBits == defaults.maskBits;
}

b3RayResult Record_CastRayClosest( b3WorldId world, b3Pos origin, b3Vec3 translation, b3QueryFilter filter )
{
	if ( IsPlain( filter ) )
	{
		fprintf( s_file, "ray" );
		Vec( origin );
		Vec( translation );
		Line();
	}
	return b3World_CastRayClosest( world, origin, translation, filter );
}

b3TreeStats Record_OverlapAABB( b3WorldId world, b3AABB aabb, b3QueryFilter filter, b3OverlapResultFcn* fcn, void* context )
{
	if ( IsPlain( filter ) )
	{
		fprintf( s_file, "overlap" );
		Vec( aabb.lowerBound );
		Vec( aabb.upperBound );
		Line();
	}
	return b3World_OverlapAABB( world, aabb, filter, fcn, context );
}

b3TreeStats Record_CastShape( b3WorldId world, b3Pos origin, const b3ShapeProxy* proxy, b3Vec3 translation, b3QueryFilter filter,
							  b3CastResultFcn* fcn, void* context )
{
	// Nor can it say more than a sphere.
	bool sphere = proxy->count == 1 && b3LengthSquared( proxy->points[0] ) == 0.0f;
	if ( sphere && IsPlain( filter ) )
	{
		fprintf( s_file, "cast" );
		Vec( origin );
		Vec( translation );
		Floats( &proxy->radius, 1 );
		Line();
	}
	return b3World_CastShape( world, origin, proxy, translation, filter, fcn, context );
}

static int Find( const uint64_t* hashes, int count, uint64_t hash )
{
	for ( int i = count - 1; i >= 0; --i )
	{
		if ( hashes[i] == hash )
		{
			return i;
		}
	}
	return -1;
}

// Whether this one is new, and goes to the file.
static bool AddHull( const b3HullData* hull )
{
	if ( hull == NULL || Find( s_hulls, s_hullCount, hull->hash ) >= 0 )
	{
		return false;
	}
	s_hulls = realloc( s_hulls, ( s_hullCount + 1 ) * sizeof( uint64_t ) );
	s_hulls[s_hullCount++] = hull->hash;
	return true;
}

static bool AddMesh( const b3MeshData* mesh )
{
	if ( mesh == NULL || Find( s_meshes, s_meshCount, mesh->hash ) >= 0 )
	{
		return false;
	}
	s_meshes = realloc( s_meshes, ( s_meshCount + 1 ) * sizeof( uint64_t ) );
	s_meshes[s_meshCount++] = mesh->hash;
	return true;
}

b3BoxHull Record_MakeTransformedBoxHull( float hx, float hy, float hz, b3Transform transform )
{
	b3BoxHull hull = b3MakeTransformedBoxHull( hx, hy, hz, transform );
	if ( AddHull( &hull.base ) )
	{
		fprintf( s_file, "box" );
		Vec( (b3Vec3){ hx, hy, hz } );
		Vec( transform.p );
		Quat( transform.q );
		Line();
	}
	return hull;
}

b3BoxHull Record_MakeOffsetBoxHull( float hx, float hy, float hz, b3Vec3 offset )
{
	return Record_MakeTransformedBoxHull( hx, hy, hz, (b3Transform){ offset, b3Quat_identity } );
}

b3BoxHull Record_MakeBoxHull( float hx, float hy, float hz )
{
	return Record_MakeTransformedBoxHull( hx, hy, hz, b3Transform_identity );
}

b3BoxHull Record_MakeCubeHull( float halfWidth )
{
	return Record_MakeBoxHull( halfWidth, halfWidth, halfWidth );
}

b3HullData* Record_CreateRock( float radius )
{
	b3HullData* hull = b3CreateRock( radius );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "rock" );
		Floats( &radius, 1 );
		Line();
	}
	return hull;
}

b3HullData* Record_CreateComplexHull( float radius )
{
	b3HullData* hull = b3CreateComplexHull( radius );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "complex" );
		Floats( &radius, 1 );
		Line();
	}
	return hull;
}

b3HullData* Record_CreateCylinder( float height, float radius, float yOffset, int sides )
{
	b3HullData* hull = b3CreateCylinder( height, radius, yOffset, sides );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "cylinder" );
		Vec( (b3Vec3){ height, radius, yOffset } );
		fprintf( s_file, " %d\n", sides );
	}
	return hull;
}

b3HullData* Record_CreateCone( float height, float radius1, float radius2, int sides )
{
	b3HullData* hull = b3CreateCone( height, radius1, radius2, sides );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "cone" );
		Vec( (b3Vec3){ height, radius1, radius2 } );
		fprintf( s_file, " %d\n", sides );
	}
	return hull;
}

b3HullData* Record_CreateHull( const b3Vec3* points, int pointCount, int maxVertexCount )
{
	b3HullData* hull = b3CreateHull( points, pointCount, maxVertexCount );
	if ( AddHull( hull ) )
	{
		fprintf( s_file, "points %d %d", maxVertexCount, pointCount );
		for ( int i = 0; i < pointCount; ++i )
		{
			Vec( points[i] );
		}
		Line();
	}
	return hull;
}

b3MeshData* Record_CreateGridMesh( int nx, int nz, float cell, int materials, bool identifyEdges )
{
	b3MeshData* mesh = b3CreateGridMesh( nx, nz, cell, materials, identifyEdges );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "grid %d %d", nx, nz );
		Floats( &cell, 1 );
		fprintf( s_file, " %d %d\n", materials, identifyEdges );
	}
	return mesh;
}

b3MeshData* Record_CreateWaveMesh( int nx, int nz, float cell, float amplitude, float rows, float columns )
{
	b3MeshData* mesh = b3CreateWaveMesh( nx, nz, cell, amplitude, rows, columns );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "wave %d %d", nx, nz );
		Floats( (float[]){ cell, amplitude, rows, columns }, 4 );
		Line();
	}
	return mesh;
}

b3MeshData* Record_CreateTorusMesh( int radial, int tubular, float radius, float thickness )
{
	b3MeshData* mesh = b3CreateTorusMesh( radial, tubular, radius, thickness );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "torus %d %d", radial, tubular );
		Floats( (float[]){ radius, thickness }, 2 );
		Line();
	}
	return mesh;
}

b3MeshData* Record_CreateBoxMesh( b3Vec3 center, b3Vec3 extent, bool identifyEdges )
{
	b3MeshData* mesh = b3CreateBoxMesh( center, extent, identifyEdges );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "box-mesh" );
		Vec( center );
		Vec( extent );
		fprintf( s_file, " %d\n", identifyEdges );
	}
	return mesh;
}

b3MeshData* Record_CreateHollowBoxMesh( b3Vec3 center, b3Vec3 extent )
{
	b3MeshData* mesh = b3CreateHollowBoxMesh( center, extent );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "hollow-box" );
		Vec( center );
		Vec( extent );
		Line();
	}
	return mesh;
}

b3MeshData* Record_CreatePlatformMesh( b3Vec3 center, float height, float top, float bottom )
{
	b3MeshData* mesh = b3CreatePlatformMesh( center, height, top, bottom );
	if ( AddMesh( mesh ) )
	{
		fprintf( s_file, "platform" );
		Vec( center );
		Floats( (float[]){ height, top, bottom }, 3 );
		Line();
	}
	return mesh;
}

b3MeshData* Record_CreateMesh( const b3MeshDef* def, int* degenerates, int capacity )
{
	b3MeshData* mesh = b3CreateMesh( def, degenerates, capacity );
	if ( AddMesh( mesh ) == false )
	{
		return mesh;
	}
	if ( def->stride != 0 && def->stride != sizeof( b3Vec3 ) )
	{
		Fail( "a scene cannot say a stride" );
	}
	fprintf( s_file, "triangles %d", def->weldVertices );
	Floats( &def->weldTolerance, 1 );
	fprintf( s_file, " %d %d %d %d %d %d", def->useMedianSplit, def->identifyEdges, def->clockWiseWinding, def->vertexCount,
			 def->triangleCount, def->materialIndices != NULL );
	Floats( &def->vertices[0].x, 3 * def->vertexCount );
	for ( int i = 0; i < 3 * def->triangleCount; ++i )
	{
		fprintf( s_file, " %d", def->indices[i] );
	}
	for ( int i = 0; def->materialIndices != NULL && i < def->triangleCount; ++i )
	{
		fprintf( s_file, " %d", def->materialIndices[i] );
	}
	Line();
	return mesh;
}

static bool AddField( const b3HeightFieldData* field )
{
	if ( field == NULL || Find( s_fields, s_fieldCount, field->hash ) >= 0 )
	{
		return false;
	}
	s_fields = realloc( s_fields, ( s_fieldCount + 1 ) * sizeof( uint64_t ) );
	s_fields[s_fieldCount++] = field->hash;
	return true;
}

b3HeightFieldData* Record_CreateHeightField( const b3HeightFieldDef* def )
{
	b3HeightFieldData* field = b3CreateHeightField( def );
	if ( AddField( field ) )
	{
		fprintf( s_file, "field %d %d", def->countX, def->countZ );
		Vec( def->scale );
		Floats( &def->globalMinimumHeight, 1 );
		Floats( &def->globalMaximumHeight, 1 );
		fprintf( s_file, " %d %d", def->clockwiseWinding, def->materialIndices != NULL );
		Floats( def->heights, def->countX * def->countZ );
		for ( int i = 0; def->materialIndices != NULL && i < ( def->countX - 1 ) * ( def->countZ - 1 ); ++i )
		{
			fprintf( s_file, " %d", def->materialIndices[i] );
		}
		Line();
	}
	return field;
}

b3HeightFieldData* Record_CreateWave( int rows, int columns, b3Vec3 scale, float rowFrequency, float columnFrequency, bool holes )
{
	b3HeightFieldData* field = b3CreateWave( rows, columns, scale, rowFrequency, columnFrequency, holes );
	if ( AddField( field ) )
	{
		fprintf( s_file, "wave-field %d %d", rows, columns );
		Vec( scale );
		Floats( &rowFrequency, 1 );
		Floats( &columnFrequency, 1 );
		fprintf( s_file, " %d", holes );
		Line();
	}
	return field;
}

b3HeightFieldData* Record_CreateGrid( int rows, int columns, b3Vec3 scale, bool holes )
{
	b3HeightFieldData* field = b3CreateGrid( rows, columns, scale, holes );
	if ( AddField( field ) )
	{
		fprintf( s_file, "flat-field %d %d", rows, columns );
		Vec( scale );
		fprintf( s_file, " %d", holes );
		Line();
	}
	return field;
}

// The materials of a compound, each once. A scene does not say their colors, which change nothing in a step.
static b3SurfaceMaterial* s_materials;
static int s_materialCount;

static int MaterialNumber( const b3SurfaceMaterial* material )
{
	for ( int i = 0; i < s_materialCount; ++i )
	{
		if ( memcmp( s_materials + i, material, sizeof( b3SurfaceMaterial ) ) == 0 )
		{
			return i;
		}
	}
	s_materials = realloc( s_materials, ( s_materialCount + 1 ) * sizeof( b3SurfaceMaterial ) );
	s_materials[s_materialCount] = *material;
	return s_materialCount++;
}

b3CompoundData* Record_CreateCompound( const b3CompoundDef* def )
{
	b3CompoundData* compound = b3CreateCompound( def );
	s_compounds = realloc( s_compounds, ( s_compoundCount + 1 ) * sizeof( b3CompoundData* ) );
	s_compounds[s_compoundCount++] = compound;

	s_materialCount = 0;
	for ( int i = 0; i < def->capsuleCount; ++i )
	{
		MaterialNumber( &def->capsules[i].material );
	}
	for ( int i = 0; i < def->hullCount; ++i )
	{
		MaterialNumber( &def->hulls[i].material );
	}
	for ( int i = 0; i < def->meshCount; ++i )
	{
		for ( int k = 0; k < def->meshes[i].materialCount; ++k )
		{
			MaterialNumber( def->meshes[i].materials + k );
		}
	}
	for ( int i = 0; i < def->sphereCount; ++i )
	{
		MaterialNumber( &def->spheres[i].material );
	}
	fprintf( s_file, "compound %d", s_materialCount );
	for ( int i = 0; i < s_materialCount; ++i )
	{
		const b3SurfaceMaterial* m = s_materials + i;
		Floats( &m->friction, 1 );
		Floats( &m->restitution, 1 );
		Floats( &m->rollingResistance, 1 );
		Vec( m->tangentVelocity );
		fprintf( s_file, " %" PRIu64, m->userMaterialId );
	}
	fprintf( s_file, " %d", def->capsuleCount );
	for ( int i = 0; i < def->capsuleCount; ++i )
	{
		const b3CompoundCapsuleDef* c = def->capsules + i;
		Vec( c->capsule.center1 );
		Vec( c->capsule.center2 );
		Floats( &c->capsule.radius, 1 );
		fprintf( s_file, " %d", MaterialNumber( &c->material ) );
	}
	fprintf( s_file, " %d", def->hullCount );
	for ( int i = 0; i < def->hullCount; ++i )
	{
		const b3CompoundHullDef* h = def->hulls + i;
		int number = Find( s_hulls, s_hullCount, h->hull->hash );
		if ( number < 0 )
		{
			Fail( "a hull that was not made in a way that a scene can say" );
		}
		fprintf( s_file, " %d", number );
		Vec( h->transform.p );
		Quat( h->transform.q );
		fprintf( s_file, " %d", MaterialNumber( &h->material ) );
	}
	fprintf( s_file, " %d", def->meshCount );
	for ( int i = 0; i < def->meshCount; ++i )
	{
		const b3CompoundMeshDef* m = def->meshes + i;
		int number = Find( s_meshes, s_meshCount, m->meshData->hash );
		if ( number < 0 )
		{
			Fail( "a mesh that was not made in a way that a scene can say" );
		}
		fprintf( s_file, " %d", number );
		Vec( m->transform.p );
		Quat( m->transform.q );
		Vec( m->scale );
		fprintf( s_file, " %d", m->materialCount );
		for ( int k = 0; k < m->materialCount; ++k )
		{
			fprintf( s_file, " %d", MaterialNumber( m->materials + k ) );
		}
	}
	fprintf( s_file, " %d", def->sphereCount );
	for ( int i = 0; i < def->sphereCount; ++i )
	{
		const b3CompoundSphereDef* c = def->spheres + i;
		Vec( c->sphere.center );
		Floats( &c->sphere.radius, 1 );
		fprintf( s_file, " %d", MaterialNumber( &c->material ) );
	}
	Line();
	return compound;
}

b3BodyId Record_CreateBody( b3WorldId world, const b3BodyDef* def )
{
	b3BodyDef defaults = b3DefaultBodyDef();
	fprintf( s_file, "body" );
	WriteKeys( s_file, g_bodyKeys, def, &defaults );
	Line();
	b3BodyDef own = *def;
	own.userData = (void*)(intptr_t)( s_bodyCount + 1 );
	b3BodyId id = b3CreateBody( world, &own );
	s_bodies = realloc( s_bodies, ( s_bodyCount + 1 ) * sizeof( b3BodyId ) );
	s_bodies[s_bodyCount++] = id;
	return id;
}

static b3ShapeDef ShapeDef( const b3ShapeDef* def )
{
	b3ShapeDef defaults = b3DefaultShapeDef();
	if ( def->enableCustomFiltering || def->enablePreSolveEvents )
	{
		Fail( "a scene cannot say this of a shape" );
	}
	WriteKeys( s_file, g_shapeKeys, def, &defaults );
	Line();
	b3ShapeDef own = *def;
	own.userData = (void*)(intptr_t)( ++s_shapeCount );
	return own;
}

b3ShapeId Record_CreateSphereShape( b3BodyId body, const b3ShapeDef* def, const b3Sphere* sphere )
{
	fprintf( s_file, "sphere %d", BodyNumber( body ) );
	Vec( sphere->center );
	Floats( &sphere->radius, 1 );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateSphereShape( body, &own, sphere );
}

b3ShapeId Record_CreateCapsuleShape( b3BodyId body, const b3ShapeDef* def, const b3Capsule* capsule )
{
	fprintf( s_file, "capsule %d", BodyNumber( body ) );
	Vec( capsule->center1 );
	Vec( capsule->center2 );
	Floats( &capsule->radius, 1 );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateCapsuleShape( body, &own, capsule );
}

b3ShapeId Record_CreateHullShape( b3BodyId body, const b3ShapeDef* def, const b3HullData* hull )
{
	int number = Find( s_hulls, s_hullCount, hull->hash );
	if ( number < 0 )
	{
		Fail( "a hull that was not made in a way that a scene can say" );
	}
	fprintf( s_file, "hull %d %d", BodyNumber( body ), number );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateHullShape( body, &own, hull );
}

b3ShapeId Record_CreateMeshShape( b3BodyId body, const b3ShapeDef* def, const b3MeshData* mesh, b3Vec3 scale )
{
	int number = Find( s_meshes, s_meshCount, mesh->hash );
	if ( number < 0 )
	{
		Fail( "a mesh that was not made in a way that a scene can say" );
	}
	fprintf( s_file, "mesh %d %d", BodyNumber( body ), number );
	Vec( scale );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateMeshShape( body, &own, mesh, scale );
}

b3ShapeId Record_CreateHeightFieldShape( b3BodyId body, const b3ShapeDef* def, const b3HeightFieldData* field )
{
	int number = Find( s_fields, s_fieldCount, field->hash );
	if ( number < 0 )
	{
		Fail( "a height field that was not made in a way that a scene can say" );
	}
	fprintf( s_file, "field-shape %d %d", BodyNumber( body ), number );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateHeightFieldShape( body, &own, field );
}

b3ShapeId Record_CreateBakedCompoundShape( b3BodyId body, b3ShapeDef* def, const b3CompoundData* compound )
{
	int number = s_compoundCount - 1;
	while ( number >= 0 && s_compounds[number] != compound )
	{
		number -= 1;
	}
	if ( number < 0 )
	{
		Fail( "a compound that was not made in a way that a scene can say" );
	}
	fprintf( s_file, "compound-shape %d %d", BodyNumber( body ), number );
	b3ShapeDef own = ShapeDef( def );
	return b3CreateBakedCompoundShape( body, &own, compound );
}

void Record_ApplyMassFromShapes( b3BodyId body )
{
	fprintf( s_file, "mass-from-shapes %d\n", BodyNumber( body ) );
	b3Body_ApplyMassFromShapes( body );
}

void Record_DestroyBody( b3BodyId body )
{
	fprintf( s_file, "destroy %d\n", BodyNumber( body ) );
	b3DestroyBody( body );
}

void Record_DestroyShape( b3ShapeId shape, bool updateBodyMass )
{
	fprintf( s_file, "destroy-shape %d %d\n", (int)(intptr_t)b3Shape_GetUserData( shape ) - 1, updateBodyMass );
	b3DestroyShape( shape, updateBodyMass );
}

void Record_EnableSensorEvents( b3ShapeId shape, bool flag )
{
	fprintf( s_file, "sensor-events %d %d\n", (int)(intptr_t)b3Shape_GetUserData( shape ) - 1, flag );
	b3Shape_EnableSensorEvents( shape, flag );
}

void Record_SetTransform( b3BodyId body, b3Pos position, b3Quat rotation )
{
	fprintf( s_file, "move %d", BodyNumber( body ) );
	Vec( position );
	Quat( rotation );
	Line();
	b3Body_SetTransform( body, position, rotation );
}

void Record_SetTargetTransform( b3BodyId body, b3WorldTransform target, float timeStep, bool wake )
{
	fprintf( s_file, "target %d", BodyNumber( body ) );
	Vec( target.p );
	Quat( target.q );
	Floats( &timeStep, 1 );
	fprintf( s_file, " %d\n", wake );
	b3Body_SetTargetTransform( body, target, timeStep, wake );
}

void Record_SetLinearVelocity( b3BodyId body, b3Vec3 v )
{
	fprintf( s_file, "velocity %d", BodyNumber( body ) );
	Vec( v );
	Line();
	b3Body_SetLinearVelocity( body, v );
}

void Record_SetAngularVelocity( b3BodyId body, b3Vec3 v )
{
	fprintf( s_file, "spin %d", BodyNumber( body ) );
	Vec( v );
	Line();
	b3Body_SetAngularVelocity( body, v );
}

// The kinds of push: with a point, and without.
static void Push( const char* name, b3BodyId body, b3Vec3 v, const b3Pos* point, bool wake )
{
	fprintf( s_file, "%s %d", name, BodyNumber( body ) );
	Vec( v );
	if ( point != NULL )
	{
		Vec( *point );
	}
	fprintf( s_file, " %d\n", wake );
}

void Record_ApplyForce( b3BodyId body, b3Vec3 force, b3Pos point, bool wake )
{
	Push( "force", body, force, &point, wake );
	b3Body_ApplyForce( body, force, point, wake );
}

void Record_ApplyTorque( b3BodyId body, b3Vec3 torque, bool wake )
{
	Push( "torque", body, torque, NULL, wake );
	b3Body_ApplyTorque( body, torque, wake );
}

void Record_ApplyLinearImpulse( b3BodyId body, b3Vec3 impulse, b3Pos point, bool wake )
{
	Push( "impulse", body, impulse, &point, wake );
	b3Body_ApplyLinearImpulse( body, impulse, point, wake );
}

void Record_ApplyLinearImpulseToCenter( b3BodyId body, b3Vec3 impulse, bool wake )
{
	Push( "center-impulse", body, impulse, NULL, wake );
	b3Body_ApplyLinearImpulseToCenter( body, impulse, wake );
}

void Record_ApplyAngularImpulse( b3BodyId body, b3Vec3 impulse, bool wake )
{
	Push( "angular-impulse", body, impulse, NULL, wake );
	b3Body_ApplyAngularImpulse( body, impulse, wake );
}

void Record_SetAwake( b3BodyId body, bool awake )
{
	fprintf( s_file, "awake %d %d\n", BodyNumber( body ), awake );
	b3Body_SetAwake( body, awake );
}

void Record_Enable( b3BodyId body )
{
	fprintf( s_file, "enable %d 1\n", BodyNumber( body ) );
	b3Body_Enable( body );
}

void Record_Disable( b3BodyId body )
{
	fprintf( s_file, "enable %d 0\n", BodyNumber( body ) );
	b3Body_Disable( body );
}

void Record_SetType( b3BodyId body, b3BodyType type )
{
	fprintf( s_file, "type %d %d\n", BodyNumber( body ), type );
	b3Body_SetType( body, type );
}

void Record_SetMassData( b3BodyId body, b3MassData mass )
{
	fprintf( s_file, "mass %d", BodyNumber( body ) );
	Floats( &mass.mass, 1 );
	Vec( mass.center );
	Vec( mass.inertia.cx );
	Vec( mass.inertia.cy );
	Vec( mass.inertia.cz );
	Line();
	b3Body_SetMassData( body, mass );
}

static int JointNumber( b3JointId id )
{
	return (int)(intptr_t)b3Joint_GetUserData( id ) - 1;
}

b3JointId RecordJoint( b3WorldId world, b3JointType type, const JointDefs* def )
{
	const JointKind* kind = g_jointKinds + type;
	JointDefs defaults;
	kind->defaults( &defaults );
	fprintf( s_file, "joint %s %d %d", kind->name, BodyNumber( def->base.bodyIdA ), BodyNumber( def->base.bodyIdB ) );
	WriteKeys( s_file, g_jointKeys, def, &defaults );
	WriteKeys( s_file, kind->keys, def, &defaults );
	Line();
	JointDefs own = *def;
	own.base.userData = (void*)(intptr_t)( ++s_jointCount );
	return kind->create( world, &own );
}

#define CREATE_JOINT( NAME, FIELD, TYPE )                                                                                            \
	b3JointId Record_Create##NAME##Joint( b3WorldId world, const b3##NAME##JointDef* def )                                           \
	{                                                                                                                                \
		return RecordJoint( world, TYPE, &(JointDefs){ .FIELD = *def } );                                                            \
	}
CREATE_JOINT( Parallel, parallel, b3_parallelJoint )
CREATE_JOINT( Distance, distance, b3_distanceJoint )
CREATE_JOINT( Filter, filter, b3_filterJoint )
CREATE_JOINT( Motor, motor, b3_motorJoint )
CREATE_JOINT( Prismatic, prismatic, b3_prismaticJoint )
CREATE_JOINT( Revolute, revolute, b3_revoluteJoint )
CREATE_JOINT( Spherical, spherical, b3_sphericalJoint )
CREATE_JOINT( Weld, weld, b3_weldJoint )
CREATE_JOINT( Wheel, wheel, b3_wheelJoint )
CREATE_JOINT( Mover, mover, b3_moverJoint )
CREATE_JOINT( Pogo, pogo, b3_pogoJoint )
CREATE_JOINT( MotionLock, motionLock, b3_motionLockJoint )
CREATE_JOINT( Tire, tire, b3_tireJoint )

void Record_DestroyJoint( b3JointId joint, bool wakeAttached )
{
	fprintf( s_file, "destroy-joint %d %d\n", JointNumber( joint ), wakeAttached );
	b3DestroyJoint( joint, wakeAttached );
}

void SetJoint( b3JointId joint, const char* what, const float* f )
{
	const JointSetting* setting = FindJointSetting( what );
	if ( setting == NULL )
	{
		Fail( "no setting of a joint is called %s", what );
	}
	fprintf( s_file, "set-joint %d %s", JointNumber( joint ), what );
	Floats( f, setting->count );
	Line();
	setting->set( joint, f );
}

#define SET_JOINT( FUNCTION, WHAT )                                                                                                  \
	void Record_##FUNCTION( b3JointId joint, float f )                                                                               \
	{                                                                                                                                \
		SetJoint( joint, WHAT, &f );                                                                                                 \
	}
SET_JOINT( RevoluteJoint_SetSpringHertz, "revolute-hertz" )
SET_JOINT( RevoluteJoint_SetSpringDampingRatio, "revolute-damping" )
SET_JOINT( RevoluteJoint_SetMaxMotorTorque, "revolute-torque" )
SET_JOINT( SphericalJoint_SetSpringHertz, "spherical-hertz" )
SET_JOINT( SphericalJoint_SetSpringDampingRatio, "spherical-damping" )
SET_JOINT( SphericalJoint_SetMaxMotorTorque, "spherical-torque" )
SET_JOINT( TireJoint_SetBrakeForce, "tire-brake" )

static void SetFrame( b3JointId joint, const char* what, b3Transform frame )
{
	float f[7] = { frame.p.x, frame.p.y, frame.p.z, frame.q.v.x, frame.q.v.y, frame.q.v.z, frame.q.s };
	SetJoint( joint, what, f );
}

void Record_SetLocalFrameA( b3JointId joint, b3Transform frame )
{
	SetFrame( joint, "frame-a", frame );
}

void Record_SetLocalFrameB( b3JointId joint, b3Transform frame )
{
	SetFrame( joint, "frame-b", frame );
}

void Record_TireJoint_SetContact( b3JointId joint, b3Vec3 point, b3Vec3 normal )
{
	float f[6] = { point.x, point.y, point.z, normal.x, normal.y, normal.z };
	SetJoint( joint, "tire-contact", f );
}
