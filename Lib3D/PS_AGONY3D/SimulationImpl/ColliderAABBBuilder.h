#pragma once
#include "PS_AGONY3D/Objects/AllObjectSoA.h"

namespace PS_AGONY3D
{
	void buildSphereAABBs(ColliderSoA& colliders, const SphereSoA& spheres, IndexRange shapeRange);
	void buildBoxAABBs(ColliderSoA& colliders, const BoxSoA& boxes, IndexRange shapeRange);
	void buildPolyhedronAABBs(ColliderSoA& colliders, const PolyhedronSoA& polyhedra, IndexRange shapeRange);
	void buildCapsuleAABBs(ColliderSoA& colliders, const CapsuleSoA& capsules, IndexRange shapeRange);
}
