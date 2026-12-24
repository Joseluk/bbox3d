#include "terrain.h"

#include "box3d/math_functions.h"

static float FieldSize( Random* r )
{
	return RandomBelow( r, 6 ) == 0 ? RandomRange( r, 0.02f, 0.2f ) : RandomRange( r, 0.3f, 2.5f );
}

b3HeightFieldData* RandomField( Random* r )
{
	FieldSource s = { 0 };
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
