#include "ColliderAABBBuilder.h"

#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	void buildSphereAABBs(ColliderSoA& colliders, const SphereSoA& spheres, IndexRange shapeRange)
	{
		if (shapeRange.empty())
		{
			return;
		}

		PROFILE_SCOPE_NC("Build sphere AABBs", Profiling::Color::DarkGreen);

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

	void buildBoxAABBs(ColliderSoA& colliders, const BoxSoA& boxes, IndexRange shapeRange)
	{
		if (shapeRange.empty())
		{
			return;
		}

		PROFILE_SCOPE_NC("Build box AABBs", Profiling::Color::DarkGreen);

		const Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		const Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Real* ECSTASY_RESTRICT worldPosZPtr = colliders.worldPosZ.data();
		const Quat* ECSTASY_RESTRICT worldRotationPtr = colliders.worldRotation.data();

		const DenseIndex* ECSTASY_RESTRICT colliderIndexPtr = boxes.colliderIndices.data();
		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth.data();
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight.data();
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth.data();

		Real* ECSTASY_RESTRICT aabbMinXPtr = colliders.aabbMinX.data();
		Real* ECSTASY_RESTRICT aabbMinYPtr = colliders.aabbMinY.data();
		Real* ECSTASY_RESTRICT aabbMinZPtr = colliders.aabbMinZ.data();
		Real* ECSTASY_RESTRICT aabbMaxXPtr = colliders.aabbMaxX.data();
		Real* ECSTASY_RESTRICT aabbMaxYPtr = colliders.aabbMaxY.data();
		Real* ECSTASY_RESTRICT aabbMaxZPtr = colliders.aabbMaxZ.data();

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const DenseIndex colliderIndex = colliderIndexPtr[shapeIndex];

			const Real halfWidth = halfWidthPtr[shapeIndex];
			const Real halfHeight = halfHeightPtr[shapeIndex];
			const Real halfDepth = halfDepthPtr[shapeIndex];

			const Real positionX = worldPosXPtr[colliderIndex];
			const Real positionY = worldPosYPtr[colliderIndex];
			const Real positionZ = worldPosZPtr[colliderIndex];

			// Columns are the box axes in world space.
			const Mat3 axes = glm::mat3_cast(worldRotationPtr[colliderIndex]);
			const Vec3 extent = glm::abs(axes[0]) * halfWidth + glm::abs(axes[1]) * halfHeight + glm::abs(axes[2]) * halfDepth;

			aabbMinXPtr[colliderIndex] = positionX - extent.x;
			aabbMinYPtr[colliderIndex] = positionY - extent.y;
			aabbMinZPtr[colliderIndex] = positionZ - extent.z;
			aabbMaxXPtr[colliderIndex] = positionX + extent.x;
			aabbMaxYPtr[colliderIndex] = positionY + extent.y;
			aabbMaxZPtr[colliderIndex] = positionZ + extent.z;
		}
	}

	void buildCapsuleAABBs(ColliderSoA& colliders, const CapsuleSoA& capsules, IndexRange shapeRange)
	{
		if (shapeRange.empty())
		{
			return;
		}

		PROFILE_SCOPE_NC("Build capsule AABBs", Profiling::Color::DarkGreen);

		const Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		const Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Real* ECSTASY_RESTRICT worldPosZPtr = colliders.worldPosZ.data();
		const Quat* ECSTASY_RESTRICT worldRotationPtr = colliders.worldRotation.data();

		const DenseIndex* ECSTASY_RESTRICT colliderIndexPtr = capsules.colliderIndices.data();
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength.data();
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius.data();

		Real* ECSTASY_RESTRICT aabbMinXPtr = colliders.aabbMinX.data();
		Real* ECSTASY_RESTRICT aabbMinYPtr = colliders.aabbMinY.data();
		Real* ECSTASY_RESTRICT aabbMinZPtr = colliders.aabbMinZ.data();
		Real* ECSTASY_RESTRICT aabbMaxXPtr = colliders.aabbMaxX.data();
		Real* ECSTASY_RESTRICT aabbMaxYPtr = colliders.aabbMaxY.data();
		Real* ECSTASY_RESTRICT aabbMaxZPtr = colliders.aabbMaxZ.data();

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const DenseIndex colliderIndex = colliderIndexPtr[shapeIndex];

			const Vec3 axis = worldRotationPtr[colliderIndex] * Vec3(0, 1, 0);
			const Vec3 extent = glm::abs(axis) * halfLengthPtr[shapeIndex] + Vec3(radiusPtr[shapeIndex]);

			const Real positionX = worldPosXPtr[colliderIndex];
			const Real positionY = worldPosYPtr[colliderIndex];
			const Real positionZ = worldPosZPtr[colliderIndex];

			aabbMinXPtr[colliderIndex] = positionX - extent.x;
			aabbMinYPtr[colliderIndex] = positionY - extent.y;
			aabbMinZPtr[colliderIndex] = positionZ - extent.z;
			aabbMaxXPtr[colliderIndex] = positionX + extent.x;
			aabbMaxYPtr[colliderIndex] = positionY + extent.y;
			aabbMaxZPtr[colliderIndex] = positionZ + extent.z;
		}
	}

	void buildPolyhedronAABBs(ColliderSoA& colliders, const PolyhedronSoA& polyhedra, IndexRange shapeRange)
	{
		if (shapeRange.empty())
		{
			return;
		}

		PROFILE_SCOPE_NC("Build polyhedron AABBs", Profiling::Color::DarkGreen);

		const Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		const Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Real* ECSTASY_RESTRICT worldPosZPtr = colliders.worldPosZ.data();
		const Quat* ECSTASY_RESTRICT worldRotationPtr = colliders.worldRotation.data();

		const DenseIndex* ECSTASY_RESTRICT colliderIndexPtr = polyhedra.colliderIndices.data();
		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry.data();

		Real* ECSTASY_RESTRICT aabbMinXPtr = colliders.aabbMinX.data();
		Real* ECSTASY_RESTRICT aabbMinYPtr = colliders.aabbMinY.data();
		Real* ECSTASY_RESTRICT aabbMinZPtr = colliders.aabbMinZ.data();
		Real* ECSTASY_RESTRICT aabbMaxXPtr = colliders.aabbMaxX.data();
		Real* ECSTASY_RESTRICT aabbMaxYPtr = colliders.aabbMaxY.data();
		Real* ECSTASY_RESTRICT aabbMaxZPtr = colliders.aabbMaxZ.data();

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const DenseIndex colliderIndex = colliderIndexPtr[shapeIndex];
			const Mat3 axes = glm::mat3_cast(worldRotationPtr[colliderIndex]);

			Vec3 lower(std::numeric_limits<Real>::max());
			Vec3 upper(-std::numeric_limits<Real>::max());
			for (const Vec3& vertex : geometryPtr[shapeIndex].view().vertices)
			{
				const Vec3 rotated = axes * vertex;
				lower = glm::min(lower, rotated);
				upper = glm::max(upper, rotated);
			}

			aabbMinXPtr[colliderIndex] = worldPosXPtr[colliderIndex] + lower.x;
			aabbMinYPtr[colliderIndex] = worldPosYPtr[colliderIndex] + lower.y;
			aabbMinZPtr[colliderIndex] = worldPosZPtr[colliderIndex] + lower.z;
			aabbMaxXPtr[colliderIndex] = worldPosXPtr[colliderIndex] + upper.x;
			aabbMaxYPtr[colliderIndex] = worldPosYPtr[colliderIndex] + upper.y;
			aabbMaxZPtr[colliderIndex] = worldPosZPtr[colliderIndex] + upper.z;
		}
	}
}
