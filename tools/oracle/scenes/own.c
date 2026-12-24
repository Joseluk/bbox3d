// The scenes that are ours, from the simplest on.
#include "scenes.h"

#include "box3d/collision.h"

b3BodyId AddGround( b3WorldId world, float halfWidth )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Pos){ 0.0f, -1.0f, 0.0f };
	b3BodyId ground = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull( halfWidth, 1.0f, halfWidth );
	b3CreateHullShape( ground, &shapeDef, &box.base );
	return ground;
}

void AddAnyShape( b3BodyId body, Random* r, const b3ShapeDef* def, float size )
{
	b3HullData* hull;
	switch ( RandomBelow( r, 7 ) )
	{
		case 0:
		{
			b3Sphere sphere = { RandomVec3In( r, -0.1f, 0.1f ), size };
			b3CreateSphereShape( body, def, &sphere );
			return;
		}
		case 1:
		{
			b3Vec3 half = RandomVec3In( r, -1.0f, 1.0f );
			// Not one that is nearly a sphere.
			b3Capsule capsule = { { -size * half.x, -size, -size * half.z }, { size * half.x, size, size * half.z }, 0.5f * size };
			b3CreateCapsuleShape( body, def, &capsule );
			return;
		}
		case 2:
			hull = b3CreateRock( size );
			break;
		case 3:
			hull = b3CreateCylinder( 2.0f * size, 0.7f * size, -size, 5 + (int)RandomBelow( r, 12 ) );
			break;
		case 4:
		{
			b3Vec3 points[16];
			for ( int i = 0; i < 16; ++i )
			{
				points[i] = RandomVec3In( r, -size, size );
			}
			hull = b3CreateHull( points, 16, 16 );
			break;
		}
		case 5:
		{
			b3Transform transform = { RandomVec3In( r, -0.5f * size, 0.5f * size ), RandomRotation( r ) };
			b3BoxHull box = b3MakeTransformedBoxHull( size, 0.5f * size, 0.8f * size, transform );
			b3CreateHullShape( body, def, &box.base );
			return;
		}
		default:
		{
			// Not as arguments: which of those is made first is not the same on Windows as on Linux.
			float hy = RandomRange( r, 0.3f, 1.0f ) * size;
			float hz = RandomRange( r, 0.3f, 1.0f ) * size;
			b3BoxHull box = b3MakeBoxHull( size, hy, hz );
			b3CreateHullShape( body, def, &box.base );
			return;
		}
	}
	b3CreateHullShape( body, def, hull );
	b3DestroyHull( hull );
}

// Alone, it lands flat with the first seed, and as it comes with the others.
void CreateFallingBox( b3WorldId world, Random* r )
{
	static bool turned = false;
	AddGround( world, 20.0f );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 0.0f, 3.0f, 0.0f };
	// The seed is not known here, but its numbers are.
	turned = RandomBelow( r, 3 ) != 0;
	if ( turned )
	{
		bodyDef.rotation = RandomRotation( r );
		bodyDef.angularVelocity = RandomVec3In( r, -3.0f, 3.0f );
	}
	b3BodyId body = b3CreateBody( world, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.enableHitEvents = true;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3CreateHullShape( body, &shapeDef, &box.base );
}

// One of boxes, one of spheres, one of capsules that lie down, and one of all, each a little out of line.
void CreateStacks( b3WorldId world, Random* r )
{
	AddGround( world, 40.0f );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3Sphere sphere = { b3Vec3_zero, 0.5f };
	b3Capsule capsule = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.5f };
	for ( int stack = 0; stack < 4; ++stack )
	{
		for ( int i = 0; i < 10; ++i )
		{
			bodyDef.position.x = 5.0f * (float)stack + RandomRange( r, -0.02f, 0.02f );
			bodyDef.position.y = 0.5f + 1.01f * (float)i;
			bodyDef.position.z = RandomRange( r, -0.02f, 0.02f );
			b3BodyId body = b3CreateBody( world, &bodyDef );
			int which = stack < 3 ? stack : i % 3;
			if ( which == 0 )
			{
				b3CreateHullShape( body, &shapeDef, &box.base );
			}
			else if ( which == 1 )
			{
				b3CreateSphereShape( body, &shapeDef, &sphere );
			}
			else
			{
				b3CreateCapsuleShape( body, &shapeDef, &capsule );
			}
		}
	}
}

// Pyramids of 1 to 9 boxes at the base, that can go to sleep.
void CreateSmallPyramids( b3WorldId world, Random* r )
{
	(void)r;
	AddGround( world, 60.0f );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	for ( int base = 1; base < 10; ++base )
	{
		for ( int i = 0; i < base; ++i )
		{
			for ( int j = 0; j < base - i; ++j )
			{
				bodyDef.position = (b3Pos){ 0.5f * (float)i + (float)j, 0.5f + (float)i, 5.0f * (float)( base - 5 ) };
				b3BodyId body = b3CreateBody( world, &bodyDef );
				b3CreateHullShape( body, &shapeDef, &box.base );
			}
		}
	}
}

// All the shapes there are, some with several in a body, dropped on one another.
void CreatePile( b3WorldId world, Random* r )
{
	AddGround( world, 40.0f );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.enableHitEvents = true;
	for ( int i = 0; i < 150; ++i )
	{
		bodyDef.position = RandomVec3In( r, -3.0f, 3.0f );
		bodyDef.position.y = 1.0f + 0.25f * (float)i;
		bodyDef.rotation = RandomRotation( r );
		shapeDef.baseMaterial.friction = RandomRange( r, 0.0f, 1.0f );
		shapeDef.baseMaterial.rollingResistance = RandomRange( r, 0.0f, 0.3f );
		shapeDef.density = RandomRange( r, 100.0f, 2000.0f );
		b3BodyId body = b3CreateBody( world, &bodyDef );
		AddAnyShape( body, r, &shapeDef, RandomRange( r, 0.2f, 0.6f ) );
		if ( RandomBelow( r, 4 ) == 0 )
		{
			AddAnyShape( body, r, &shapeDef, RandomRange( r, 0.2f, 0.6f ) );
		}
	}
}

// Restitution, conveyor belts, and hits.
void CreateBounces( b3WorldId world, Random* r )
{
	b3BodyId ground = AddGround( world, 40.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.tangentVelocity = (b3Vec3){ 2.0f, 0.0f, 0.5f };
	b3BoxHull belt = b3MakeOffsetBoxHull( 5.0f, 0.5f, 5.0f, (b3Vec3){ 0.0f, 1.2f, 0.0f } );
	b3CreateHullShape( ground, &shapeDef, &belt.base );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.enableHitEvents = true;
	for ( int i = 0; i < 40; ++i )
	{
		bodyDef.position = RandomVec3In( r, -10.0f, 10.0f );
		bodyDef.position.y = RandomRange( r, 3.0f, 12.0f );
		bodyDef.rotation = RandomRotation( r );
		shapeDef.baseMaterial.restitution = RandomRange( r, 0.0f, 1.0f );
		b3BodyId body = b3CreateBody( world, &bodyDef );
		AddAnyShape( body, r, &shapeDef, RandomRange( r, 0.2f, 0.8f ) );
	}
}

// Small and fast ones against thin walls and one another: continuous collision, with and without bullets.
void CreateFast( b3WorldId world, Random* r )
{
	b3BodyId ground = AddGround( world, 40.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.enableHitEvents = true;
	b3BoxHull wall = b3MakeOffsetBoxHull( 0.05f, 6.0f, 20.0f, (b3Vec3){ 10.0f, 7.0f, 0.0f } );
	b3CreateHullShape( ground, &shapeDef, &wall.base );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	// What they go through on their way.
	b3BoxHull thin = b3MakeBoxHull( 0.05f, 1.0f, 1.0f );
	for ( int i = 0; i < 8; ++i )
	{
		bodyDef.position = (b3Pos){ 5.0f, 1.0f, -8.0f + 2.2f * (float)i };
		b3BodyId body = b3CreateBody( world, &bodyDef );
		b3CreateHullShape( body, &shapeDef, &thin.base );
	}
	for ( int i = 0; i < 40; ++i )
	{
		bodyDef.position = RandomVec3In( r, -9.0f, 9.0f );
		bodyDef.position.x = -10.0f;
		bodyDef.position.y = RandomRange( r, 0.5f, 5.0f );
		bodyDef.rotation = RandomRotation( r );
		bodyDef.linearVelocity = (b3Vec3){ RandomRange( r, 20.0f, 300.0f ), RandomRange( r, -20.0f, 20.0f ), RandomRange( r, -5.0f, 5.0f ) };
		bodyDef.angularVelocity = RandomVec3In( r, -20.0f, 20.0f );
		bodyDef.isBullet = RandomBelow( r, 2 ) == 0;
		b3BodyId body = b3CreateBody( world, &bodyDef );
		AddAnyShape( body, r, &shapeDef, RandomRange( r, 0.05f, 0.2f ) );
	}
}

// As the `rain` of Box3D's benchmarks, with single bodies for its ragdolls, which need joints, and a flat ground for its mesh:
// columns of them fall one after another, and once all have, the oldest are destroyed and made again.
#ifdef SCENES_LARGE
#define SHOWER_GRID 10
#define SHOWER_GROUP 33
#else
#define SHOWER_GRID 3
#define SHOWER_GROUP 12
#endif

static b3BodyId s_shower[SHOWER_GRID][SHOWER_GRID][SHOWER_GROUP];
static int s_column;

void CreateShower( b3WorldId world, Random* r )
{
	(void)r;
	s_column = 0;
	AddGround( world, 15.0f * SHOWER_GRID );
}

void StepShower( b3WorldId world, Random* r, int step )
{
	if ( step % 24 != 0 )
	{
		return;
	}
	b3BoxHull box = b3MakeBoxHull( 0.3f, 0.2f, 0.4f );
	b3Sphere sphere = { b3Vec3_zero, 0.3f };
	b3Capsule capsule = { { 0.0f, -0.3f, 0.0f }, { 0.0f, 0.3f, 0.0f }, 0.2f };
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.2f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	int column = s_column % SHOWER_GRID;
	for ( int row = 0; row < SHOWER_GRID; ++row )
	{
		for ( int i = 0; i < SHOWER_GROUP; ++i )
		{
			b3BodyId* body = &s_shower[row][column][i];
			if ( s_column >= SHOWER_GRID )
			{
				b3DestroyBody( *body );
			}
			bodyDef.position.x = 15.0f * ( (float)column - 0.5f * SHOWER_GRID ) + RandomRange( r, -1.0f, 1.0f );
			bodyDef.position.y = 3.0f + 0.5f * (float)i;
			bodyDef.position.z = 15.0f * ( (float)row - 0.5f * SHOWER_GRID ) + RandomRange( r, -1.0f, 1.0f );
			bodyDef.rotation = RandomRotation( r );
			*body = b3CreateBody( world, &bodyDef );
			switch ( i % 3 )
			{
				case 0:
					b3CreateHullShape( *body, &shapeDef, &box.base );
					break;
				case 1:
					b3CreateSphereShape( *body, &shapeDef, &sphere );
					break;
				default:
					b3CreateCapsuleShape( *body, &shapeDef, &capsule );
			}
		}
	}
	s_column += 1;
}
