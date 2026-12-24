// Shapes at random, and places for one next to another. pkg/bbox3d-parity/shapes.blood makes the same ones.
#pragma once

#include "random.h"

#include "box3d/collision.h"

typedef enum ShapeKind
{
	SPHERE,
	CAPSULE,
	HULL,
} ShapeKind;

typedef struct Shape
{
	ShapeKind kind;
	b3Sphere sphere;
	b3Capsule capsule;
	b3HullData* hull;
} Shape;

// Boxes, cylinders, cones and rocks, and the hulls of clouds of points. Never NULL: a cloud with none gives a box.
b3HullData* RandomHull( Random* r );
b3Capsule RandomCapsule( Random* r );
b3Sphere RandomSphere( Random* r );
Shape RandomShape( Random* r, ShapeKind kind );
void FreeShape( Shape* shape );

b3ShapeProxy ShapeAsProxy( const Shape* shape );

// Exactly along the axes, almost, a quarter turn, or any rotation.
b3Quat RandomTurn( Random* r );

// Where B is, seen from A: apart, just touching, a little or very deep, or with both centers on one place. Half of the times along an axis, so
// that faces and edges are parallel.
b3Transform RandomPlace( Random* r, const Shape* a, const Shape* b );
