#include "Raycast.h"
#include "PS_AGONY3D/Geometry/HullQueries.h"

#include "Common/Simd.h"
#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace PS_AGONY3D
{
	namespace
	{
		constexpr Real NO_HIT = std::numeric_limits<Real>::max();
		constexpr uint64_t TRAVERSAL_STACK_SIZE = BroadPhaseInternal::MAX_STACK_CAPACITY;

		__forceinline bool intersectRayAabb(
			Vec3 origin,
			Vec3 inverseDirection,
			const BvhNode& node,
			Real maxDist,
			Real& outTMin
		)
		{
			const Real nearX = ((inverseDirection.x < Real(0) ? node.maxX : node.minX) - origin.x) * inverseDirection.x;
			const Real farX = ((inverseDirection.x < Real(0) ? node.minX : node.maxX) - origin.x) * inverseDirection.x;
			const Real nearY = ((inverseDirection.y < Real(0) ? node.maxY : node.minY) - origin.y) * inverseDirection.y;
			const Real farY = ((inverseDirection.y < Real(0) ? node.minY : node.maxY) - origin.y) * inverseDirection.y;
			const Real nearZ = ((inverseDirection.z < Real(0) ? node.maxZ : node.minZ) - origin.z) * inverseDirection.z;
			const Real farZ = ((inverseDirection.z < Real(0) ? node.minZ : node.maxZ) - origin.z) * inverseDirection.z;

			const Real tMin = std::fmax(std::fmax(nearX, nearY), std::fmax(nearZ, Real(0)));
			const Real tMax = std::fmin(std::fmin(farX, farY), farZ);

			outTMin = tMin;
			return tMax >= tMin && tMin < maxDist;
		}

		__forceinline bool hitSphereLocal(
			Vec3 localOrigin,
			Vec3 localDirection,
			Real radius,
			Real best,
			Real& outT,
			Vec3& outNormal
		)
		{
			const Real excessSquared = glm::dot(localOrigin, localOrigin) - radius * radius;
			const Real originDotDirection = glm::dot(localOrigin, localDirection);
			if (excessSquared <= Real(0) || originDotDirection >= Real(0)) return false; // Inside or moving away.
			if (excessSquared >= -Real(2) * originDotDirection * best) return false;     // Reject before sqrt.

			const Real discriminant = originDotDirection * originDotDirection - excessSquared;
			if (discriminant < Real(0))
			{
				return false;
			}

			const Real hitDistance = excessSquared / (std::sqrt(discriminant) - originDotDirection);
			if (hitDistance >= best)
			{
				return false;
			}

			outT = hitDistance;
			outNormal = (localOrigin + localDirection * hitDistance) * (Real(1) / radius);
			return true;
		}
	}

	void Raycaster::setDataViewers(
		const ColliderSoAViewer& colliders,
		const SphereSoAViewer& spheres,
		const BoxSoAViewer& boxes,
		const PolyhedronSoAViewer& polyhedra,
		const CapsuleSoAViewer& capsules
	)
	{
		this->colliders = colliders;
		this->spheres = spheres;
		this->boxes = boxes;
		this->polyhedra = polyhedra;
		this->capsules = capsules;
	}

	Raycaster::LocalHit Raycaster::raySphere(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const
	{
		LocalHit hit{};
		hitSphereLocal(localOrigin, localDirection, spheres.radius[shapeIndex], best, hit.distance, hit.localNormal);
		return hit;
	}

	Raycaster::LocalHit Raycaster::rayBox(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const
	{
		const Vec3 halfExtents{ boxes.halfWidth[shapeIndex], boxes.halfHeight[shapeIndex], boxes.halfDepth[shapeIndex] };

		// Mirror into the positive octant.
		const Vec3 sign{ std::copysign(Real(1), localOrigin.x), std::copysign(Real(1), localOrigin.y), std::copysign(Real(1), localOrigin.z) };
		const Vec3 origin = localOrigin * sign;
		const Vec3 direction = localDirection * sign;

		const Vec3 gap = origin - halfExtents;
		if (gap.x <= Real(0) && gap.y <= Real(0) && gap.z <= Real(0)) return {}; // Starts inside.

		Real enter = Real(0);
		int enterAxis = 0;
		for (int axis = 0; axis < 3; axis++)
		{
			if (gap[axis] <= Real(0)) continue;
			if (direction[axis] >= Real(0) || gap[axis] >= best * -direction[axis]) return {};

			const Real time = gap[axis] / -direction[axis];
			if (time >= enter)
			{
				enter = time;
				enterAxis = axis;
			}
		}

		for (int axis = 0; axis < 3; axis++)
		{
			if (axis != enterAxis && std::fabs(origin[axis] + direction[axis] * enter) > halfExtents[axis]) return {};
		}

		LocalHit hit{};
		hit.distance = enter;
		hit.localNormal[enterAxis] = sign[enterAxis];
		return hit;
	}

	Raycaster::LocalHit Raycaster::rayPolyhedron(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const
	{
		const HullView& hull = polyhedra.geometry[shapeIndex].view();

		Real enter;
		uint32_t enterFace;
		if (!clipRayByPlanes(hull, localOrigin, localDirection, Real(0), best, enter, enterFace)) return {};
		if (enter == Real(0)) return {}; // Starts inside.

		LocalHit hit{};
		hit.distance = enter;
		hit.localNormal = hull.planes[enterFace].normal;
		return hit;
	}

	Raycaster::LocalHit Raycaster::rayCapsule(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const
	{
		const Real halfLength = capsules.halfLength[shapeIndex];
		const Real radius = capsules.radius[shapeIndex];

		Vec3 fromCore = localOrigin;
		fromCore.y -= std::clamp(localOrigin.y, -halfLength, halfLength);
		if (glm::dot(fromCore, fromCore) <= radius * radius) return {}; // Starts inside.

		LocalHit hit{};

		// Side of the cylinder.
		const Real a = localDirection.x * localDirection.x + localDirection.z * localDirection.z;
		const Real b = localOrigin.x * localDirection.x + localOrigin.z * localDirection.z;
		const Real c = localOrigin.x * localOrigin.x + localOrigin.z * localOrigin.z - radius * radius;
		if (c > Real(0) && b < Real(0))
		{
			const Real discriminant = b * b - a * c;
			if (discriminant >= Real(0))
			{
				const Real time = c / (std::sqrt(discriminant) - b);
				const Vec3 point = localOrigin + localDirection * time;
				if (time < best && std::fabs(point.y) <= halfLength)
				{
					hit.distance = time;
					hit.localNormal = Vec3(point.x, Real(0), point.z) * (Real(1) / radius);
					return hit;
				}
			}
		}

		// Caps.
		for (const Real end : { -halfLength, halfLength })
		{
			if (hitSphereLocal(localOrigin - Vec3(Real(0), end, Real(0)), localDirection, radius, best, hit.distance, hit.localNormal))
			{
				best = hit.distance;
			}
		}
		return hit;
	}

	Raycaster::LocalHit Raycaster::intersectCollider(
		DenseIndex colliderIndex,
		Vec3 origin,
		Vec3 direction,
		Real best
	) const
	{
		const Quat inverseRotation = glm::conjugate(colliders.worldRotation[colliderIndex]);
		const Vec3 relative = origin - Vec3(colliders.worldPosX[colliderIndex], colliders.worldPosY[colliderIndex], colliders.worldPosZ[colliderIndex]);

		const Vec3 localOrigin = inverseRotation * relative;
		const Vec3 localDirection = inverseRotation * direction;

		const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
		switch (ColliderShapeType(colliders.shapeType[colliderIndex]))
		{
		case ColliderShapeType::Sphere:
			return raySphere(shapeIndex, localOrigin, localDirection, best);
		case ColliderShapeType::Box:
			return rayBox(shapeIndex, localOrigin, localDirection, best);
		case ColliderShapeType::Polyhedron:
			return rayPolyhedron(shapeIndex, localOrigin, localDirection, best);
		case ColliderShapeType::Capsule:
			return rayCapsule(shapeIndex, localOrigin, localDirection, best);
		default: [[unlikely]]
			return {};
		}
	}

	template <bool StopOnFirstHit>
	RaycastHit Raycaster::executeRaycast(
		const Ray& ray,
		const BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		RaycastHit result{};
		if (tree.empty() || ray.maxDistance <= Real(0))
		{
			return result;
		}

		const Real squaredLength = glm::dot(ray.direction, ray.direction);
		if (squaredLength <= Real(0))
		{
			return result;
		}
		const Vec3 direction = ray.direction / std::sqrt(squaredLength);

		const Vec3 inverseDirection{ Real(1) / direction.x, Real(1) / direction.y, Real(1) / direction.z };

		const RealV vOx(ray.origin.x);
		const RealV vOy(ray.origin.y);
		const RealV vOz(ray.origin.z);
		const RealV vInvDx(inverseDirection.x);
		const RealV vInvDy(inverseDirection.y);
		const RealV vInvDz(inverseDirection.z);
		const RealV vZero(Real(0));

		const BvhTreeView view = tree.view();
		const BvhNode* ECSTASY_RESTRICT nodes = view.nodes;
		const DenseIndex* ECSTASY_RESTRICT treeColliders = view.indices;

		Real bestDist = ray.maxDistance;
		Vec3 bestLocalNormal{ Real(0), Real(0), Real(0) };

		uint32_t stack[TRAVERSAL_STACK_SIZE];
		uint32_t stackSize = 0;
		stack[stackSize++] = 0;

		while (stackSize != 0)
		{
			const BvhNode& node = nodes[stack[--stackSize]];

			Real nodeTMin;
			if (!intersectRayAabb(ray.origin, inverseDirection, node, bestDist, nodeTMin))
			{
				continue;
			}

			if (node.leftChildIndex != BvhNode::INVALID_INDEX)
			{
				const uint32_t leftIdx = node.leftChildIndex;
				const uint32_t rightIdx = leftIdx + 1;

				Real tLeft = NO_HIT;
				Real tRight = NO_HIT;
				const bool hitLeft = intersectRayAabb(ray.origin, inverseDirection, nodes[leftIdx], bestDist, tLeft);
				const bool hitRight = intersectRayAabb(ray.origin, inverseDirection, nodes[rightIdx], bestDist, tRight);

				// Push closer child last so it pops first.
				if (hitLeft && hitRight)
				{
					if (tLeft < tRight)
					{
						stack[stackSize++] = rightIdx;
						stack[stackSize++] = leftIdx;
					}
					else
					{
						stack[stackSize++] = leftIdx;
						stack[stackSize++] = rightIdx;
					}
				}
				else if (hitLeft)
				{
					stack[stackSize++] = leftIdx;
				}
				else if (hitRight)
				{
					stack[stackSize++] = rightIdx;
				}
				continue;
			}

			// SIMD slab test across packed leaf AABBs.
			const uint32_t srcIndex = node.leafIndex * BvhNode::KD_LEAF_SIZE;
			const Real* ECSTASY_RESTRICT leafMinXPtr = view.leafMinX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMinYPtr = view.leafMinY + srcIndex;
			const Real* ECSTASY_RESTRICT leafMinZPtr = view.leafMinZ + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxXPtr = view.leafMaxX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxYPtr = view.leafMaxY + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxZPtr = view.leafMaxZ + srcIndex;

			const RealV vBestDist(bestDist);
			uint32_t mask = 0;

			for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE; j += RealV::lanes)
			{
				const RealV vMinX = Simd::load(leafMinXPtr + j);
				const RealV vMaxX = Simd::load(leafMaxXPtr + j);
				const RealV vMinY = Simd::load(leafMinYPtr + j);
				const RealV vMinZ = Simd::load(leafMinZPtr + j);
				const RealV vMaxY = Simd::load(leafMaxYPtr + j);
				const RealV vMaxZ = Simd::load(leafMaxZPtr + j);

				const RealV tx1 = (vMinX - vOx) * vInvDx;
				const RealV tx2 = (vMaxX - vOx) * vInvDx;
				const RealV ty1 = (vMinY - vOy) * vInvDy;
				const RealV ty2 = (vMaxY - vOy) * vInvDy;
				const RealV tz1 = (vMinZ - vOz) * vInvDz;
				const RealV tz2 = (vMaxZ - vOz) * vInvDz;

				const RealV tMinX = Simd::min(tx1, tx2);
				const RealV tMaxX = Simd::max(tx1, tx2);
				const RealV tMinY = Simd::min(ty1, ty2);
				const RealV tMaxY = Simd::max(ty1, ty2);
				const RealV tMinZ = Simd::min(tz1, tz2);
				const RealV tMaxZ = Simd::max(tz1, tz2);

				const RealV tEnter = Simd::max(Simd::max(tMinX, tMinY), Simd::max(tMinZ, vZero));
				const RealV tExit = Simd::min(Simd::min(tMaxX, tMaxY), tMaxZ);

				const auto hitMask = (tExit >= tEnter) & (tEnter < vBestDist);
				mask |= Simd::movemask(hitMask) << j;
			}

			// Mask out padded elements past count.
			mask &= static_cast<uint32_t>((1ULL << (node.end - node.begin)) - 1ULL);

			while (mask)
			{
				const uint32_t lane = std::countr_zero(mask);
				mask &= mask - 1;

				const DenseIndex collider = treeColliders[node.begin + lane];
				const DenseIndex body = colliders.bodyIndex[collider];
				if (body == filter.ignoreBody)
				{
					continue;
				}

				const LocalHit hit = intersectCollider(collider, ray.origin, direction, bestDist);
				if (hit.distance < bestDist)
				{
					bestDist = hit.distance;
					bestLocalNormal = hit.localNormal;
					result.colliderIndex = collider;
					result.bodyIndex = body;
					result.hit = true;

					if constexpr (StopOnFirstHit)
					{
						result.distance = bestDist;
						result.point = ray.origin + direction * bestDist;
						result.normal = colliders.worldRotation[collider] * bestLocalNormal;
						return result;
					}
				}
			}
		}

		if (result.hit)
		{
			result.distance = bestDist;
			result.point = ray.origin + direction * bestDist;
			result.normal = colliders.worldRotation[result.colliderIndex] * bestLocalNormal;
		}

		return result;
	}

	RaycastHit Raycaster::raycast(
		const Ray& ray,
		const BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		TRACY_SCOPE_N("Raycast");
		return executeRaycast<false>(ray, tree, filter);
	}

	bool Raycaster::raycastAny(
		const Ray& ray,
		const BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		TRACY_SCOPE_N("RaycastAny");
		return executeRaycast<true>(ray, tree, filter).hit;
	}
}