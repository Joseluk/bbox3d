// What a debug view of a small world draws: every call, in order, with all that it is given. A text goes as its hash.
#include "../joints.h"
#include "../shapes.h"
#include "../stream.h"

#include "box3d/box3d.h"

#include <string.h>

static void* CreateShape( const b3DebugShape* shape, void* context )
{
	(void)context;
	return (void*)(intptr_t)shape->shapeId.index1;
}

static void DestroyShape( void* shape, void* context )
{
	(void)shape, (void)context;
}

static void DrawShape( void* shape, b3WorldTransform transform, b3HexColor color, void* context )
{
	Writer* w = context;
	Begin( w, "draw shape" );
	PutI32( w, "shape", (int)(intptr_t)shape );
	PutTransform( w, "transform", transform );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static void DrawSegment( b3Pos p1, b3Pos p2, b3HexColor color, void* context )
{
	Writer* w = context;
	Begin( w, "draw segment" );
	PutVec3( w, "p1", p1 );
	PutVec3( w, "p2", p2 );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static void DrawTransform( b3WorldTransform transform, void* context )
{
	Writer* w = context;
	Begin( w, "draw transform" );
	PutTransform( w, "transform", transform );
	End( w );
}

static void DrawPoint( b3Pos p, float size, b3HexColor color, void* context )
{
	Writer* w = context;
	Begin( w, "draw point" );
	PutVec3( w, "p", p );
	PutF32( w, "size", size );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static void DrawBox( b3Vec3 extents, b3WorldTransform transform, b3HexColor color, void* context )
{
	Writer* w = context;
	Begin( w, "draw box" );
	PutVec3( w, "extents", extents );
	PutTransform( w, "transform", transform );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static void DrawBounds( b3AABB aabb, b3HexColor color, void* context )
{
	Writer* w = context;
	Begin( w, "draw bounds" );
	PutAABB( w, "aabb", aabb );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static void DrawString( b3Pos p, const char* s, b3HexColor color, void* context )
{
	Writer* w = context;
	int length = (int)strlen( s );
	Begin( w, "draw text" );
	PutVec3( w, "p", p );
	PutI32( w, "length", length );
	PutU32( w, "text", b3Hash( B3_HASH_INIT, (const uint8_t*)s, length ) );
	PutU32( w, "color", (uint32_t)color );
	End( w );
}

static b3BodyId AddBody( Random* r, b3WorldId world )
{
	b3BodyDef def = b3DefaultBodyDef();
	uint32_t kind = RandomBelow( r, 8 );
	def.type = kind == 0 ? b3_staticBody : kind == 1 ? b3_kinematicBody : b3_dynamicBody;
	def.position = RandomVec3In( r, -2.0f, 2.0f );
	def.position.y += 2.0f;
	def.rotation = RandomTurn( r );
	if ( def.type != b3_staticBody )
	{
		float speed = RandomBelow( r, 4 ) == 0 ? 100.0f : 2.0f;
		def.linearVelocity = RandomVec3In( r, -speed, speed );
	}
	def.isBullet = RandomBelow( r, 4 ) == 0;
	def.isAwake = RandomBelow( r, 8 ) != 0;
	def.isEnabled = RandomBelow( r, 8 ) != 0;
	def.sleepThreshold = RandomBelow( r, 4 ) == 0 ? 0.0f : 0.5f;
	def.name = RandomBelow( r, 2 ) == 0 ? "a body" : NULL;
	b3BodyId id = b3CreateBody( world, &def );
	uint32_t count = 1 + RandomBelow( r, 2 );
	for ( uint32_t i = 0; i < count; ++i )
	{
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.isSensor = RandomBelow( r, 6 ) == 0;
		shapeDef.density = RandomBelow( r, 6 ) == 0 ? 0.0f : 1000.0f;
		shapeDef.baseMaterial.customColor =
			RandomBelow( r, 6 ) == 0 ? b3MakeDebugColor( b3_colorBox2DBlue, (b3DebugMaterial)RandomBelow( r, 6 ) ) : 0;
		shapeDef.filter.categoryBits = 1 + RandomBelow( r, 3 );
		Shape s = RandomShape( r, (ShapeKind)RandomBelow( r, 3 ) );
		if ( s.kind == SPHERE )
		{
			b3CreateSphereShape( id, &shapeDef, &s.sphere );
		}
		else if ( s.kind == CAPSULE )
		{
			b3CreateCapsuleShape( id, &shapeDef, &s.capsule );
		}
		else
		{
			b3CreateHullShape( id, &shapeDef, s.hull );
		}
		FreeShape( &s );
	}
	return id;
}

void CaseDraw( Writer* w, Random* r )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.createDebugShape = CreateShape;
	worldDef.destroyDebugShape = DestroyShape;
	worldDef.maximumLinearSpeed = 50.0f;
	b3WorldId world = b3CreateWorld( &worldDef );
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3BoxHull ground = b3MakeOffsetBoxHull( 10.0f, 1.0f, 10.0f, (b3Vec3){ 0.0f, -1.0f, 0.0f } );
	b3CreateHullShape( b3CreateBody( world, &groundDef ), &groundShape, &ground.base );
	int bodies = 2 + (int)RandomBelow( r, 8 );
	b3BodyId last = b3_nullBodyId;
	for ( int i = 0; i < bodies; ++i )
	{
		b3BodyId id = AddBody( r, world );
		if ( i > 0 && RandomBelow( r, 2 ) == 0 )
		{
			b3JointType kind = (b3JointType)RandomBelow( r, 13 );
			JointDefs def;
			RandomJoint( r, kind, last, id, false, &def );
			def.base.drawScale = RandomRange( r, 0.0f, 2.0f );
			g_jointKinds[kind].create( world, &def );
		}
		last = id;
	}
	bool away = false;
	for ( int i = 0; i < 4; ++i )
	{
		int steps = (int)RandomBelow( r, 12 );
		for ( int j = 0; j < steps && away == false; ++j )
		{
			b3World_Step( world, 1.0f / 60.0f, 4 );
			away = RunsAway( world );
		}
		if ( away )
		{
			break;
		}
		if ( RandomBelow( r, 8 ) == 0 )
		{
			b3World_Step( world, 0.0f, 4 );
		}
		b3DebugDraw draw = b3DefaultDebugDraw();
		draw.DrawShapeFcn = DrawShape;
		draw.DrawSegmentFcn = DrawSegment;
		draw.DrawTransformFcn = DrawTransform;
		draw.DrawPointFcn = DrawPoint;
		draw.DrawBoundsFcn = DrawBounds;
		draw.DrawBoxFcn = DrawBox;
		draw.DrawStringFcn = DrawString;
		draw.context = w;
		if ( RandomBelow( r, 4 ) == 0 )
		{
			draw.drawingBounds.lowerBound = RandomVec3In( r, -3.0f, 0.0f );
			draw.drawingBounds.upperBound = RandomVec3In( r, 0.0f, 3.0f );
		}
		uint32_t bits = RandomU32( r );
		draw.drawShapes = bits & 1;
		draw.drawBounds = ( bits >> 1 ) & 1;
		draw.drawMass = ( bits >> 2 ) & 1;
		draw.drawSleep = ( bits >> 3 ) & 1;
		draw.drawBodyNames = ( bits >> 4 ) & 1;
		draw.drawContacts = ( bits >> 5 ) & 1;
		draw.drawAnchorA = ( bits >> 6 ) & 1;
		draw.drawGraphColors = ( bits >> 7 ) & 1;
		draw.drawContactFeatures = ( bits >> 8 ) & 1;
		draw.drawContactNormals = ( bits >> 9 ) & 1;
		draw.drawContactForces = ( bits >> 10 ) & 1;
		draw.drawIslands = ( bits >> 11 ) & 1;
		draw.drawJoints = ( bits >> 12 ) & 1;
		draw.drawJointExtras = ( bits >> 13 ) & 1;
		draw.jointScale = RandomRange( r, 0.0f, 2.0f );
		uint64_t mask = RandomBelow( r, 4 ) == 0 ? 2 : B3_DEFAULT_MASK_BITS;
		Begin( w, "draw" );
		PutU32( w, "options", bits & 0x3FFF );
		End( w );
		b3World_Draw( world, &draw, mask );
	}
	Begin( w, "graph color" );
	uint32_t index = RandomBelow( r, 24 );
	PutU32( w, "index", index );
	PutU32( w, "color", (uint32_t)b3GetGraphColor( (int)index ) );
	End( w );
	b3DestroyWorld( world );
}
