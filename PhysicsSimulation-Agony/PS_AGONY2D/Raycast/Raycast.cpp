#include "Raycast.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "PS_AGONY2D/Limits.h"

#include "Ecstasy/Core/Portablity.h"
#include "Ecstasy/Core/Simd.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace PS_AGONY2D
{
	namespace
	{
		constexpr Real NO_HIT = std::numeric_limits<Real>::max();
		constexpr uint64_t TRAVERSAL_STACK_SIZE = BroadPhaseInternal::MAX_STACK_CAPACITY;

		__forceinline bool intersectRayAabb(
			Real ox, Real oy,
			Real invDx, Real invDy,
			Real minX, Real minY, Real maxX, Real maxY,
			Real maxDist,
			Real& outTMin
		)
		{
			const Real nearX = ((invDx < Real(0) ? maxX : minX) - ox) * invDx;
			const Real farX  = ((invDx < Real(0) ? minX : maxX) - ox) * invDx;
			const Real nearY = ((invDy < Real(0) ? maxY : minY) - oy) * invDy;
			const Real farY  = ((invDy < Real(0) ? minY : maxY) - oy) * invDy;

			const Real tMin = std::fmax(std::fmax(nearX, nearY), Real(0));
			const Real tMax = std::fmin(farX, farY);

			outTMin = tMin;
			return tMax >= tMin && tMin < maxDist;
		}

		__forceinline bool hitCircleLocal(
			Real mx, Real my,
			Real dx, Real dy,
			Real radius,
			Real best,
			Real& outT,
			Vec2& outNormal
		)
		{
			const Real c = mx * mx + my * my - radius * radius;
			const Real b = mx * dx + my * dy;
			if (c <= Real(0) || b >= Real(0)) return false; // Inside or moving away.
			if (c >= -Real(2) * b * best) return false;     // Reject before sqrt.

			const Real D = b * b - c;
			if (D < Real(0)) return false;

			const Real t = c / (std::sqrt(D) - b);
			if (t >= best) return false;

			const Real invR = Real(1) / radius;
			outT = t;
			outNormal = {
				(mx + dx * t) * invR,
				(my + dy * t) * invR
			};
			return true;
		}
	}

	void Raycaster::setDataViewers(
		const ColliderSoAViewer& colliders,
		const CircleSoAViewer& circles,
		const BoxSoAViewer& boxes,
		const PolygonSoAViewer& polygons,
		const CapsuleSoAViewer& capsules
	)
	{
		this->colliders = colliders;
		this->circles = circles;
		this->boxes = boxes;
		this->polygons = polygons;
		this->capsules = capsules;
	}

	Raycaster::LocalHit Raycaster::rayCircle(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const
	{
		LocalHit hit{};
		hitCircleLocal(q0.x, q0.y, dl.x, dl.y, circles.radius[shapeIndex], best, hit.distance, hit.localNormal);
		return hit;
	}

	Raycaster::LocalHit Raycaster::rayBox(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const
	{
		const Real hw = boxes.halfWidth[shapeIndex];
		const Real hh = boxes.halfHeight[shapeIndex];

		const Real sx = std::copysign(Real(1), q0.x);
		const Real sy = std::copysign(Real(1), q0.y);
		const Real qx = q0.x * sx;
		const Real qy = q0.y * sy;
		const Real vx = dl.x * sx;
		const Real vy = dl.y * sy;

		const Real gapX = qx - hw;
		const Real gapY = qy - hh;
		if (gapX <= Real(0) && gapY <= Real(0)) return {}; // Starts inside.

		Real tx = Real(0);
		if (gapX > Real(0))
		{
			if (vx >= Real(0) || gapX >= best * -vx) return {};
			tx = gapX / -vx;
		}

		Real ty = Real(0);
		if (gapY > Real(0))
		{
			if (vy >= Real(0) || gapY >= best * -vy) return {};
			ty = gapY / -vy;
		}

		if (tx >= ty)
		{
			const Real py = qy + vy * tx;
			if (std::fabs(py) > hh) return {};
			return { tx, { sx, Real(0) } };
		}
		else
		{
			const Real px = qx + vx * ty;
			if (std::fabs(px) > hw) return {};
			return { ty, { Real(0), sy } };
		}
	}

	Raycaster::LocalHit Raycaster::rayPolygon(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const
	{
		const PolygonGeometry& g = polygons.geometry[shapeIndex];
		const Vec2* vertices = g.vertices();
		const Vec2* normals = g.normals();
		const size_t count = g.size();

		Real tEnter = Real(0);
		Real tExit = best;
		size_t enterEdge = 0;

		for (size_t i = 0; i < count; i++)
		{
			const Vec2 n = normals[i];
			const Real speed = glm::dot(n, dl);
			const Real gap = glm::dot(n, q0 - vertices[i]);

			if (speed < Real(0))
			{
				if (gap > Real(0))
				{
					const Real approach = -speed;
					if (gap >= tExit * approach) return {};
					const Real t = gap / approach;
					if (t > tEnter)
					{
						tEnter = t;
						enterEdge = i;
					}
				}
			}
			else if (gap > Real(0))
			{
				return {}; // Outside and moving away or parallel.
			}
			else if (speed > Real(0))
			{
				tExit = std::fmin(tExit, -gap / speed);
			}
		}

		if (tEnter == Real(0) || tEnter >= tExit) return {};
		return { tEnter, normals[enterEdge] };
	}

	Raycaster::LocalHit Raycaster::rayCapsule(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const
	{
		const Real halfLength = capsules.halfLength[shapeIndex];
		const Real radius = capsules.radius[shapeIndex];

		LocalHit hit{};
		hit.distance = best;

		// Check side slabs (capsule local axis is X).
		const Real sy = std::copysign(Real(1), q0.y);
		const Real nvy = -sy * dl.y;
		const Real gap = std::fabs(q0.y) - radius;

		if (nvy > Real(0) && gap >= Real(0) && gap < hit.distance * nvy)
		{
			const Real t = gap / nvy;
			if (std::fabs(q0.x + dl.x * t) <= halfLength)
			{
				hit.distance = t;
				hit.localNormal = { Real(0), sy };
			}
		}

		// Check left and right end-cap circles.
		Real capT = NO_HIT;
		Vec2 capNormal{};
		if (hitCircleLocal(q0.x + halfLength, q0.y, dl.x, dl.y, radius, hit.distance, capT, capNormal))
		{
			hit.distance = capT;
			hit.localNormal = capNormal;
		}
		if (hitCircleLocal(q0.x - halfLength, q0.y, dl.x, dl.y, radius, hit.distance, capT, capNormal))
		{
			hit.distance = capT;
			hit.localNormal = capNormal;
		}

		return hit;
	}

	Raycaster::LocalHit Raycaster::intersectCollider(
		ObjectDenseIndex colliderIndex,
		Vec2 origin,
		Vec2 dir,
		Real best
	) const
	{
		const Real cs = colliders.worldRotationCos[colliderIndex];
		const Real sn = colliders.worldRotationSin[colliderIndex];
		const Real rx = origin.x - colliders.worldPosX[colliderIndex];
		const Real ry = origin.y - colliders.worldPosY[colliderIndex];

		const Vec2 q0 = { cs * rx + sn * ry, cs * ry - sn * rx };
		const Vec2 dl = { cs * dir.x + sn * dir.y, cs * dir.y - sn * dir.x };

		const ObjectDenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
		switch (colliders.shapeType[colliderIndex])
		{
		case ColliderShapeType::Circle:
			return rayCircle(shapeIndex, q0, dl, best);
		case ColliderShapeType::Box:
			return rayBox(shapeIndex, q0, dl, best);
		case ColliderShapeType::Polygon:
			return rayPolygon(shapeIndex, q0, dl, best);
		case ColliderShapeType::Capsule:
			return rayCapsule(shapeIndex, q0, dl, best);
		default: [[unlikely]]
			return {};
		}
	}

	template <bool StopOnFirstHit>
	RaycastHit Raycaster::executeRaycast(
		const Ray& ray,
		const BroadPhaseInternal::BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		using Node = BroadPhaseInternal::BvhNode;
		using RealSimd = Ecstasy::Core::Simd<Real>;

		RaycastHit result{};
		if (tree.empty() || ray.maxDistance <= Real(0)) return result;

		const Real lenSq = glm::dot(ray.direction, ray.direction);
		if (lenSq <= Real(0)) return result;
		const Vec2 dir = ray.direction / std::sqrt(lenSq);

		const Real invDx = Real(1) / dir.x;
		const Real invDy = Real(1) / dir.y;

		const RealSimd vOx(ray.origin.x);
		const RealSimd vOy(ray.origin.y);
		const RealSimd vInvDx(invDx);
		const RealSimd vInvDy(invDy);
		const RealSimd vZero(Real(0));

		const BroadPhaseInternal::BvhTreeView view = tree.view();
		const Node* ECSTASY_RESTRICT nodes = view.nodes;
		const ObjectDenseIndex* ECSTASY_RESTRICT treeColliders = view.indices;

		Real bestDist = ray.maxDistance;
		Vec2 bestLocalNormal{ Real(0), Real(0) };

		uint32_t stack[TRAVERSAL_STACK_SIZE];
		uint32_t stackSize = 0;
		stack[stackSize++] = 0;

		while (stackSize != 0)
		{
			const Node& node = nodes[stack[--stackSize]];

			Real nodeTMin;
			if (!intersectRayAabb(ray.origin.x, ray.origin.y, invDx, invDy, node.minX, node.minY, node.maxX, node.maxY, bestDist, nodeTMin))
			{
				continue;
			}

			if (node.leftChildIndex != Node::INVALID_INDEX)
			{
				const uint32_t leftIdx = node.leftChildIndex;
				const uint32_t rightIdx = leftIdx + 1;

				Real tLeft = NO_HIT;
				Real tRight = NO_HIT;
				const bool hitLeft = intersectRayAabb(
					ray.origin.x, ray.origin.y, invDx, invDy,
					nodes[leftIdx].minX, nodes[leftIdx].minY, nodes[leftIdx].maxX, nodes[leftIdx].maxY,
					bestDist, tLeft
				);
				const bool hitRight = intersectRayAabb(
					ray.origin.x, ray.origin.y, invDx, invDy,
					nodes[rightIdx].minX, nodes[rightIdx].minY, nodes[rightIdx].maxX, nodes[rightIdx].maxY,
					bestDist, tRight
				);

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
			const uint32_t srcIndex = node.leafIndex * Node::KD_LEAF_SIZE;
			const Real* ECSTASY_RESTRICT leafMinXPtr = view.leafMinX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMinYPtr = view.leafMinY + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxXPtr = view.leafMaxX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxYPtr = view.leafMaxY + srcIndex;

			const RealSimd vBestDist(bestDist);
			uint32_t mask = 0;

			for (uint32_t j = 0; j < Node::KD_LEAF_SIZE; j += RealSimd::lanes)
			{
				const RealSimd vMinX = RealSimd::load(leafMinXPtr + j);
				const RealSimd vMaxX = RealSimd::load(leafMaxXPtr + j);
				const RealSimd vMinY = RealSimd::load(leafMinYPtr + j);
				const RealSimd vMaxY = RealSimd::load(leafMaxYPtr + j);

				const RealSimd tx1 = (vMinX - vOx) * vInvDx;
				const RealSimd tx2 = (vMaxX - vOx) * vInvDx;
				const RealSimd ty1 = (vMinY - vOy) * vInvDy;
				const RealSimd ty2 = (vMaxY - vOy) * vInvDy;

				const RealSimd tMinX = RealSimd::min(tx1, tx2);
				const RealSimd tMaxX = RealSimd::max(tx1, tx2);
				const RealSimd tMinY = RealSimd::min(ty1, ty2);
				const RealSimd tMaxY = RealSimd::max(ty1, ty2);

				const RealSimd tEnter = RealSimd::max(RealSimd::max(tMinX, tMinY), vZero);
				const RealSimd tExit = RealSimd::min(tMaxX, tMaxY);

				const RealSimd hitMask = (tExit >= tEnter) & (tEnter < vBestDist);
				mask |= hitMask.movemask() << j;
			}

			while (mask)
			{
				const uint32_t lane = std::countr_zero(mask);
				mask &= mask - 1;

				const ObjectDenseIndex collider = treeColliders[node.start + lane];
				const ObjectDenseIndex body = colliders.bodyIndex[collider];
				if (body == filter.ignoreBody) continue;

				const LocalHit hit = intersectCollider(collider, ray.origin, dir, bestDist);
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
						result.point = ray.origin + dir * bestDist;
						const Real cs = colliders.worldRotationCos[collider];
						const Real sn = colliders.worldRotationSin[collider];
						result.normal = {
							cs * bestLocalNormal.x - sn * bestLocalNormal.y,
							sn * bestLocalNormal.x + cs * bestLocalNormal.y
						};
						return result;
					}
				}
			}
		}

		if (result.hit)
		{
			result.distance = bestDist;
			result.point = ray.origin + dir * bestDist;

			const Real cs = colliders.worldRotationCos[result.colliderIndex];
			const Real sn = colliders.worldRotationSin[result.colliderIndex];
			result.normal = {
				cs * bestLocalNormal.x - sn * bestLocalNormal.y,
				sn * bestLocalNormal.x + cs * bestLocalNormal.y
			};
		}

		return result;
	}

	RaycastHit Raycaster::raycast(
		const Ray& ray,
		const BroadPhaseInternal::BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		TRACY_SCOPE_N("Raycast");
		return executeRaycast<false>(ray, tree, filter);
	}

	bool Raycaster::raycastAny(
		const Ray& ray,
		const BroadPhaseInternal::BvhTree& tree,
		const RaycastFilter& filter
	) const
	{
		TRACY_SCOPE_N("RaycastAny");
		return executeRaycast<true>(ray, tree, filter).hit;
	}
}