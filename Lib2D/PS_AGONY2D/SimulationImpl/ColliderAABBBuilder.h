#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"

namespace PS_AGONY2D
{
	void buildCircleAABBs (ColliderSoA& colliders, const CircleSoA& circles	 , IndexRange shapeRange);
	void buildBoxAABBs	  (ColliderSoA& colliders, const BoxSoA& boxes		 , IndexRange shapeRange);
	void buildPolygonAABBs(ColliderSoA& colliders, const PolygonSoA& polygons, IndexRange shapeRange);
	void buildCapsuleAABBs(ColliderSoA& colliders, const CapsuleSoA& capsules, IndexRange shapeRange);
}

