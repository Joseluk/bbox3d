// A scene is a text of commands, one on each line, that both sides play. tools/oracle/scenes writes them, by running code that uses
// Box3D and writing down its calls. So a scene is written once, in C, and those of Box3D itself are used as they are.
//
// Words are separated by one space. A float is the eight hexadecimal digits of its bits, and all else is decimal. Bodies, shapes, joints,
// hulls, meshes, height fields and compounds are numbered from 0 in the order in which they are made. KEYS are pairs of a name and its values, only for what is not
// as in the default definition: scene_keys.c has their names.
//
//   # ANYTHING                                     a comment
//   world KEYS                                     always the first
//   box HX HY HZ PX PY PZ QX QY QZ QS              makes a hull, here of a box at a transform
//   rock RADIUS                                    another
//   complex RADIUS                                 another
//   cylinder HEIGHT RADIUS Y SIDES                 another
//   cone HEIGHT RADIUS RADIUS SIDES                another
//   points MAX N X Y Z ...                         another, of N points, with at most MAX vertices
//   grid NX NZ CELL MATERIALS 0|1                  makes a mesh. The last says whether to look at its edges
//   wave NX NZ CELL AMPLITUDE ROWS COLUMNS         another
//   torus RADIAL TUBULAR RADIUS THICKNESS          another
//   box-mesh X Y Z HX HY HZ 0|1                    another
//   hollow-box X Y Z HX HY HZ                      another
//   platform X Y Z HEIGHT TOP BOTTOM               another
//   triangles WELD TOLERANCE MEDIAN EDGES CLOCKWISE N COUNT MATERIALS X Y Z ... A B C ... M ...
//                                                  another, of N points. MATERIALS says whether there is an M for each triangle
//   field NX NZ SX SY SZ LOWEST HIGHEST CLOCKWISE MATERIALS H ... M ...
//                                                  makes a height field. MATERIALS says whether there is an M for each cell
//   wave-field ROWS COLUMNS SX SY SZ FREQUENCY FREQUENCY 0|1
//                                                  another, of waves along rows and columns. The last says whether it has holes
//   flat-field ROWS COLUMNS SX SY SZ 0|1           another
//   compound K MATERIAL ... N X Y Z X Y Z RADIUS M ... N HULL PX PY PZ QX QY QZ QS M ... N MESH PX PY PZ QX QY QZ QS SX SY SZ COUNT M ... N X Y Z RADIUS M ...
//                                                  makes a compound, of capsules, hulls, meshes and spheres. M is one of the K materials
//   body KEYS                                      makes a body
//   sphere BODY X Y Z RADIUS KEYS                  makes a shape
//   capsule BODY X Y Z X Y Z RADIUS KEYS           another
//   hull BODY HULL KEYS                            another
//   mesh BODY MESH SX SY SZ KEYS                   another, at a scale
//   field-shape BODY FIELD KEYS                    another
//   compound-shape BODY COMPOUND KEYS              another
//   mass-from-shapes BODY                          computes its mass from its shapes
//   destroy BODY
//   destroy-shape SHAPE UPDATE-MASS
//   sensor-events SHAPE 0|1
//   gravity X Y Z
//   sleeping 0|1                                   for the whole world, as is the next one
//   hit-threshold SPEED
//   move BODY X Y Z QX QY QZ QS                    sets the transform
//   target BODY X Y Z QX QY QZ QS DT WAKE          sets the velocity that takes it there
//   velocity BODY X Y Z
//   spin BODY X Y Z
//   force BODY X Y Z PX PY PZ WAKE                 at a point of the world
//   torque BODY X Y Z WAKE
//   impulse BODY X Y Z PX PY PZ WAKE
//   center-impulse BODY X Y Z WAKE
//   angular-impulse BODY X Y Z WAKE
//   awake BODY 0|1
//   enable BODY 0|1
//   type BODY 0|1|2                                static, kinematic, dynamic
//   mass BODY MASS X Y Z XX XY XZ YX YY YZ ZX ZY ZZ  its center, and the columns of its inertia
//   joint KIND BODY BODY KEYS                      makes a joint. scene_joints.c has the kinds, their keys and what can be set
//   set-joint JOINT WHAT F...                      a flag is a float too
//   destroy-joint JOINT WAKE
//   ray X Y Z DX DY DZ                             the closest hit
//   overlap X Y Z X Y Z                            the shapes in a box
//   cast X Y Z DX DY DZ RADIUS                     casts a sphere, for the closest hit
//   step DT SUB-STEPS
//   end HASH                                       always the last: the hash of all transforms where it was written, in hexadecimal
#pragma once

#include "box3d/box3d.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct Key
{
	const char* name;
	// i: int, b: bool, f: float, q: uint64_t, m: the materials of a shape, which are their count, and for each its friction,
	// restitution, rolling resistance, tangent velocity and number
	char type;
	int count;
	size_t offset;
} Key;

extern const Key g_worldKeys[], g_bodyKeys[], g_shapeKeys[];

// Those that differ from the default definition.
void WriteKeys( FILE* file, const Key* keys, const void* def, const void* defaults );

typedef struct Scene Scene;

Scene* LoadScene( const char* path );

typedef struct PlayResult
{
	// How long the steps took but for the first, with what is done between them.
	float milliseconds;
	// How much `allocations` grew in that time.
	uint64_t allocations;
	uint32_t hash;
} PlayResult;

// Plays a scene and writes what comes of each step, or nothing where `w` is null.
typedef struct Writer Writer;
PlayResult PlayScene( const Scene* scene, Writer* w, const uint64_t* allocations );

// How many threads make a step of the worlds that PlayScene makes. One, unless it is set.
extern int g_workerCount;

int CountSteps( const Scene* scene );

// Of the transforms of all the bodies there are, one after another, as Box3D's tests of determinism do it.
uint32_t HashBodies( const b3BodyId* bodies, int count );
