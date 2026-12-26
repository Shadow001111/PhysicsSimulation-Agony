#include "ColliderAABBBuilder.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void buildSphereAABBs(ColliderSoA& colliders, const SphereSoA& spheres, IndexRange shapeRange)
	{
		if (shapeRange.empty())
		{
			return;
		}

		TRACY_SCOPE_NC("Build sphere AABBs", Profiling::Color::DarkGreen);

		const Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		const Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Real* ECSTASY_RESTRICT worldPosZPtr = colliders.worldPosZ.data();

		const DenseIndex* ECSTASY_RESTRICT colliderIndexPtr = spheres.colliderIndices.data();
		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius.data();

		Real* ECSTASY_RESTRICT aabbMinXPtr = colliders.aabbMinX.data();
		Real* ECSTASY_RESTRICT aabbMinYPtr = colliders.aabbMinY.data();
		Real* ECSTASY_RESTRICT aabbMinZPtr = colliders.aabbMinZ.data();
		Real* ECSTASY_RESTRICT aabbMaxXPtr = colliders.aabbMaxX.data();
		Real* ECSTASY_RESTRICT aabbMaxYPtr = colliders.aabbMaxY.data();
		Real* ECSTASY_RESTRICT aabbMaxZPtr = colliders.aabbMaxZ.data();

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const DenseIndex colliderIndex = colliderIndexPtr[shapeIndex];

			const Real radius = radiusPtr[shapeIndex];

			const Real positionX = worldPosXPtr[colliderIndex];
			const Real positionY = worldPosYPtr[colliderIndex];
			const Real positionZ = worldPosZPtr[colliderIndex];

			aabbMinXPtr[colliderIndex] = positionX - radius;
			aabbMinYPtr[colliderIndex] = positionY - radius;
			aabbMinZPtr[colliderIndex] = positionZ - radius;
			aabbMaxXPtr[colliderIndex] = positionX + radius;
			aabbMaxYPtr[colliderIndex] = positionY + radius;
			aabbMaxZPtr[colliderIndex] = positionZ + radius;
		}
	}
}
