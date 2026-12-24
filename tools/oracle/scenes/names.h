// Goes before the code of a scene: what it calls is not Box3D, but what writes it down and then calls Box3D (record.c).
// What is not here is either a question, which nobody has to write down, or something that a scene cannot say yet: a scene that
// needed it does not end as it did, when it is played.
#pragma once

#define b3CreateWorld Record_CreateWorld
#define b3World_Step Record_Step
#define b3World_SetGravity Record_SetGravity
#define b3World_EnableSleeping Record_EnableSleeping
#define b3World_SetHitEventThreshold Record_SetHitEventThreshold
#define b3World_CastRayClosest Record_CastRayClosest
#define b3World_OverlapAABB Record_OverlapAABB
#define b3World_CastShape Record_CastShape
#define b3MakeBoxHull Record_MakeBoxHull
#define b3MakeOffsetBoxHull Record_MakeOffsetBoxHull
#define b3MakeTransformedBoxHull Record_MakeTransformedBoxHull
#define b3CreateRock Record_CreateRock
#define b3CreateComplexHull Record_CreateComplexHull
#define b3CreateCylinder Record_CreateCylinder
#define b3CreateHull Record_CreateHull
#define b3CreateBody Record_CreateBody
#define b3CreateSphereShape Record_CreateSphereShape
#define b3CreateCapsuleShape Record_CreateCapsuleShape
#define b3CreateHullShape Record_CreateHullShape
#define b3DestroyBody Record_DestroyBody
#define b3DestroyShape Record_DestroyShape
#define b3Shape_EnableSensorEvents Record_EnableSensorEvents
#define b3Body_SetTransform Record_SetTransform
#define b3Body_SetTargetTransform Record_SetTargetTransform
#define b3Body_SetLinearVelocity Record_SetLinearVelocity
#define b3Body_SetAngularVelocity Record_SetAngularVelocity
#define b3Body_ApplyForce Record_ApplyForce
#define b3Body_ApplyTorque Record_ApplyTorque
#define b3Body_ApplyLinearImpulse Record_ApplyLinearImpulse
#define b3Body_ApplyLinearImpulseToCenter Record_ApplyLinearImpulseToCenter
#define b3Body_ApplyAngularImpulse Record_ApplyAngularImpulse
#define b3Body_SetAwake Record_SetAwake
#define b3Body_Enable Record_Enable
#define b3Body_Disable Record_Disable
#define b3Body_SetType Record_SetType
#define b3CreateFilterJoint Record_CreateFilterJoint
#define b3DestroyJoint Record_DestroyJoint
