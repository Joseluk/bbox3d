#include "terrain.h"

#include "meshes.h"
#include "shapes.h"

#include "box3d/math_functions.h"

static float FieldSize( Random* r )
{
	return RandomBelow( r, 6 ) == 0 ? RandomRange( r, 0.02f, 0.2f ) : RandomRange( r, 0.3f, 2.5f );
}

b3HeightFieldData* RandomField( Random* r )
{
	FieldSource s = { 0 };
	if ( RandomBelow( r, 8 ) == 0 )
	{
		// Those that Box3D makes by itself.
		int rows = 2 + (int)RandomBelow( r, 20 );
		int columns = 2 + (int)RandomBelow( r, 20 );
		b3Vec3 scale;
		scale.x = FieldSize( r );
		scale.y = FieldSize( r );
		scale.z = FieldSize( r );
		bool holes = RandomBelow( r, 2 ) == 0;
		float rowFrequency = RandomRange( r, 0.0f, 0.3f );
		float columnFrequency = RandomRange( r, 0.0f, 0.3f );
		return RandomBelow( r, 4 ) == 0 ? b3CreateGrid( rows, columns, scale, holes )
										: b3CreateWave( rows, columns, scale, rowFrequency, columnFrequency, holes );
	}
	int countX = 2 + (int)RandomBelow( r, RandomBelow( r, 4 ) == 0 ? 2 : MOST_POINTS - 1 );
	int countZ = 2 + (int)RandomBelow( r, RandomBelow( r, 4 ) == 0 ? 2 : MOST_POINTS - 1 );
	uint32_t kind = RandomBelow( r, 6 );
	float amplitude = RandomRange( r, 0.05f, 1.5f );
	float rowStep = RandomRange( r, 0.1f, 1.5f );
	float columnStep = RandomRange( r, 0.1f, 1.5f );
	for ( int row = 0; row < countZ; ++row )
	{
		for ( int column = 0; column < countX; ++column )
		{
			float h = 0.0f;
			switch ( kind )
			{
				case 0:
					break;
				case 1:
				case 2:
					h = amplitude * b3ComputeCosSin( rowStep * (float)row ).sine * b3ComputeCosSin( columnStep * (float)column ).cosine;
					break;
				case 3:
					h = RandomRange( r, -amplitude, amplitude );
					break;
				case 4:
					h = amplitude * (float)( ( row / 2 + column / 3 ) % 3 );
					break;
				default:
					h = RandomBelow( r, 8 ) == 0 ? 4.0f * amplitude : 0.0f;
					break;
			}
			s.heights[row * countX + column] = h;
		}
	}
	int cells = ( countX - 1 ) * ( countZ - 1 );
	uint32_t holes = RandomBelow( r, 3 );
	uint32_t materials = 1 + RandomBelow( r, 4 );
	for ( int i = 0; i < cells; ++i )
	{
		bool hole = holes > 0 && RandomBelow( r, 8 ) < holes;
		s.materials[i] = hole ? B3_HEIGHT_FIELD_HOLE : (uint8_t)RandomBelow( r, materials );
	}
	s.def.heights = s.heights;
	s.def.materialIndices = RandomBelow( r, 4 ) == 0 ? NULL : s.materials;
	s.def.countX = countX;
	s.def.countZ = countZ;
	float across = FieldSize( r );
	float up = FieldSize( r );
	float along = RandomBelow( r, 2 ) == 0 ? across : FieldSize( r );
	s.def.scale = (b3Vec3){ across, up, along };
	uint32_t range = RandomBelow( r, 8 );
	s.def.globalMinimumHeight = range == 0 ? 0.0f : range == 1 ? -0.5f * amplitude : range < 4 ? -256.0f : -2.0f;
	s.def.globalMaximumHeight = range == 0 ? 0.0f : range == 1 ? 0.4f * amplitude : range < 4 ? 256.0f : 6.0f;
	s.def.clockwiseWinding = RandomBelow( r, 4 ) == 0;
	return b3CreateHeightField( &s.def );
}

#define MOST_PARTS 48

static b3Transform PartPlace( Random* r, float spread )
{
	b3Transform t;
	t.p = RandomVec3In( r, -spread, spread );
	t.q = RandomTurn( r );
	return t;
}

b3CompoundData* RandomCompound( Random* r )
{
	b3SurfaceMaterial palette[6];
	uint32_t paletteCount = 1 + RandomBelow( r, 6 );
	for ( uint32_t i = 0; i < 6; ++i )
	{
		palette[i] = b3DefaultSurfaceMaterial();
		palette[i].friction = 0.1f * (float)( 1 + i );
		palette[i].restitution = i == 3 ? 0.5f : 0.0f;
		palette[i].rollingResistance = i == 2 ? 0.1f : 0.0f;
		palette[i].tangentVelocity = i == 4 ? (b3Vec3){ 0.5f, 0.0f, 1.0f } : b3Vec3_zero;
		palette[i].userMaterialId = 100 + i;
		palette[i].customColor = i == 5 ? 0x112233u : 0;
	}

	bool crowd = RandomBelow( r, 8 ) == 0;
	uint32_t most = crowd ? MOST_PARTS : 4;
	float spread = crowd ? 8.0f : RandomRange( r, 0.5f, 5.0f );
	uint32_t mostHulls = crowd ? 12 : 4;

	b3CompoundCapsuleDef capsules[MOST_PARTS];
	b3CompoundHullDef hulls[MOST_PARTS];
	b3CompoundMeshDef meshes[4];
	b3CompoundSphereDef spheres[MOST_PARTS];
	b3SurfaceMaterial meshMaterials[4][256];
	int capsuleCount = (int)RandomBelow( r, most );
	for ( int i = 0; i < capsuleCount; ++i )
	{
		capsules[i].capsule = RandomCapsule( r );
		b3Vec3 at = RandomVec3In( r, -spread, spread );
		capsules[i].capsule.center1 = b3Add( capsules[i].capsule.center1, at );
		capsules[i].capsule.center2 = b3Add( capsules[i].capsule.center2, at );
		capsules[i].material = palette[RandomBelow( r, paletteCount )];
	}
	int hullCount = (int)RandomBelow( r, mostHulls );
	b3HullData* made[MOST_PARTS];
	int madeCount = 0;
	for ( int i = 0; i < hullCount; ++i )
	{
		int which = (int)RandomBelow( r, (uint32_t)( madeCount + 1 ) );
		if ( which == madeCount )
		{
			made[madeCount] = RandomHull( r );
			madeCount += 1;
		}
		hulls[i].hull = made[which];
		hulls[i].transform = PartPlace( r, spread );
		hulls[i].material = palette[RandomBelow( r, paletteCount )];
	}
	int meshCount = 0;
	b3MeshData* data[4];
	uint32_t wanted = RandomBelow( r, 3 );
	for ( uint32_t i = 0; i < wanted; ++i )
	{
		bool again = meshCount > 0 && RandomBelow( r, 2 ) == 0;
		data[meshCount] = again ? NULL : RandomMesh( r );
		const b3MeshData* mesh = again ? meshes[0].meshData : data[meshCount];
		if ( mesh == NULL )
		{
			continue;
		}
		meshes[meshCount].meshData = mesh;
		meshes[meshCount].transform = PartPlace( r, spread );
		meshes[meshCount].scale = RandomScale( r );
		meshes[meshCount].materials = meshMaterials[meshCount];
		meshes[meshCount].materialCount = mesh->materialCount;
		for ( int k = 0; k < mesh->materialCount; ++k )
		{
			meshMaterials[meshCount][k] = palette[RandomBelow( r, paletteCount )];
		}
		meshCount += 1;
	}
	int sphereCount = (int)RandomBelow( r, most );
	if ( capsuleCount + hullCount + meshCount + sphereCount == 0 )
	{
		sphereCount = 1;
	}
	for ( int i = 0; i < sphereCount; ++i )
	{
		spheres[i].sphere = RandomSphere( r );
		spheres[i].sphere.center = b3Add( spheres[i].sphere.center, RandomVec3In( r, -spread, spread ) );
		spheres[i].material = palette[RandomBelow( r, paletteCount )];
	}
	b3CompoundDef def = {
		.capsules = capsules,
		.capsuleCount = capsuleCount,
		.hulls = hulls,
		.hullCount = hullCount,
		.meshes = meshes,
		.meshCount = meshCount,
		.spheres = spheres,
		.sphereCount = sphereCount,
	};
	b3CompoundData* compound = b3CreateCompound( &def );
	for ( int i = 0; i < madeCount; ++i )
	{
		b3DestroyHull( made[i] );
	}
	for ( int i = 0; i < meshCount; ++i )
	{
		if ( data[i] != NULL )
		{
			b3DestroyMesh( data[i] );
		}
	}
	return compound;
}
