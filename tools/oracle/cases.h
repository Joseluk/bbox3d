// The cases, by name. To add one: a function in a file of its own in cases/, a line here, and the same in pkg/bbox3d-parity.
//
// A function is called once for each input: it draws the input from `r`, writes it, calls Box3D, and writes what comes out.
// Never draw two random numbers in the arguments of one call: which goes first is not the same on Windows as on Linux.
// CASE( name, function, how many inputs with each seed, how many seeds )
// WIDE_CASE is for the wide registers themselves, and is not asked of the build of Box3D that has none.
//
// clang-format off
CASE( "random", CaseRandom, 100000, 2 )
CASE( "scalar", CaseScalar, 100000, 10 )
CASE( "vector", CaseVector, 100000, 10 )
CASE( "rotation", CaseRotation, 100000, 10 )
CASE( "matrix", CaseMatrix, 100000, 10 )
CASE( "box", CaseBox, 100000, 10 )
CASE( "segment", CaseSegment, 100000, 10 )
WIDE_CASE( "wide", CaseWide, 100000, 10 )
CASE( "hull", CaseHull, 50000, 4 )
CASE( "shape", CaseShape, 50000, 4 )
CASE( "spheres", CaseSpheres, 50000, 2 )
CASE( "capsule-sphere", CaseCapsuleSphere, 50000, 2 )
CASE( "capsules", CaseCapsules, 50000, 2 )
CASE( "hull-sphere", CaseHullSphere, 50000, 3 )
CASE( "hull-capsule", CaseHullCapsule, 50000, 3 )
CASE( "hulls", CaseHulls, 25000, 8 )
CASE( "tree", CaseTree, 5000, 4 )
CASE( "impact", CaseImpact, 100000, 2 )
CASE( "bodies", CaseBodies, 20000, 4 )
CASE( "sensors", CaseSensors, 20000, 4 )
CASE( "planes", CasePlanes, 100000, 4 )
CASE( "body-query", CaseBodyQuery, 50000, 4 )
CASE( "mover", CaseMover, 20000, 4 )
CASE( "draw", CaseDraw, 10000, 4 )
