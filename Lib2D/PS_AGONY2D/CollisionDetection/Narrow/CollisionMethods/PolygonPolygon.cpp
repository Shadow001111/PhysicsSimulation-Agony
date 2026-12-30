#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"
#include "../HelperMethods.h"

#include "PS_AGONY2D/Limits.h"
#include "Common/Simd.h"
#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D
{
	namespace
	{
		// Vertex counts rounded up to whole SIMD registers.
		constexpr size_t PADDED_VERTEX_COUNT = (MAX_POLYGON_VERTEX_COUNT + RealV::lanes - 1) / RealV::lanes * RealV::lanes;

		// Polygon as separate coordinate arrays. Padding repeats the first edge.
		struct PolygonLanes
		{
			alignas(RealV::bytes) Real vertexX[PADDED_VERTEX_COUNT];
			alignas(RealV::bytes) Real vertexY[PADDED_VERTEX_COUNT];
			alignas(RealV::bytes) Real normalX[PADDED_VERTEX_COUNT];
			alignas(RealV::bytes) Real normalY[PADDED_VERTEX_COUNT];

			void set(size_t index, const Vec2& vertex, const Vec2& normal) noexcept
			{
				vertexX[index] = vertex.x;
				vertexY[index] = vertex.y;
				normalX[index] = normal.x;
				normalY[index] = normal.y;
			}

			void pad(size_t count) noexcept
			{
				const size_t paddedCount = (count + RealV::lanes - 1) / RealV::lanes * RealV::lanes;
				for (size_t i = count; i < paddedCount; i++)
				{
					set(i, { vertexX[0], vertexY[0] }, { normalX[0], normalY[0] });
				}
			}
		};

		// Overlap of 'other' along every edge normal of 'reference'. Returns false on a separating axis.
		[[nodiscard]] inline bool computeOverlaps(
			PolygonLanes& reference,
			uint32_t referenceCount,
			const PolygonLanes& other,
			uint32_t otherCount,
			Real* overlaps
		)
		{
			const RealV zero(Real(0));
			for (uint32_t first = 0; first < referenceCount; first += uint32_t(RealV::lanes))
			{
				const RealV normalX = Simd::load(reference.normalX + first);
				const RealV normalY = Simd::load(reference.normalY + first);

				RealV minProjection(std::numeric_limits<Real>::max());
				for (uint32_t i = 0; i < otherCount; i++)
				{
					const RealV projection = RealV(other.vertexX[i]) * normalX + RealV(other.vertexY[i]) * normalY;
					minProjection = Simd::blendv(minProjection, projection, projection < minProjection);
				}

				const RealV overlap = Simd::load(reference.vertexX + first) * normalX
					+ Simd::load(reference.vertexY + first) * normalY - minProjection;
				if (Simd::movemask(overlap < zero) != 0) return false;

				Simd::store(overlaps + first, overlap);
			}
			return true;
		}
	}

	// Tried to compute 'axisFacing' before projection and compare it to 0, to cull and skip work.
	//    Execution time grew by 20%. Probably because of branch mispredictions.

	void NarrowPhaseCollisionDetector::collisionPolygonPolygon(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Polygon-polygon collision");

		enum class SATAxis : uint32_t
		{
			A_EDGE,
			B_EDGE
		};

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT rotationCosPtr = colliders.worldRotationCos;
		const Real* ECSTASY_RESTRICT rotationSinPtr = colliders.worldRotationSin;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const PolygonGeometry* ECSTASY_RESTRICT polyGeometryPtr = polygons.geometry;

		alignas(std::hardware_destructive_interference_size) Vec2 vertsB_inA[MAX_POLYGON_VERTEX_COUNT];
		alignas(std::hardware_destructive_interference_size) Vec2 normalsB_inA[MAX_POLYGON_VERTEX_COUNT];  // B edge normals rotated into A-local.

		PolygonLanes lanesA;
		PolygonLanes lanesB;
		alignas(RealV::bytes) Real overlapsA[PADDED_VERTEX_COUNT];
		alignas(RealV::bytes) Real overlapsB[PADDED_VERTEX_COUNT];

		for (auto [indexA, indexB] : pairs)
		{
			const Vec2 positionA = { positionXPtr[indexA], positionYPtr[indexA] };
			const Vec2 positionB = { positionXPtr[indexB], positionYPtr[indexB] };

			const Real cosA = rotationCosPtr[indexA];
			const Real sinA = rotationSinPtr[indexA];
			const Real cosB = rotationCosPtr[indexB];
			const Real sinB = rotationSinPtr[indexB];

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const PolygonGeometry& localVertsAContainer = polyGeometryPtr[shapeA];
			const PolygonGeometry& localVertsBContainer = polyGeometryPtr[shapeB];

			const uint32_t countA = localVertsAContainer.size();
			const uint32_t countB = localVertsBContainer.size();

			const Vec2 rightA = { cosA, sinA };
			const Vec2 upA = { -sinA, cosA };

			const Vec2 centerDelta = positionB - positionA;
			const Vec2 bodyDeltaLocal = {
				glm::dot(centerDelta, rightA),
				glm::dot(centerDelta, upA)
			};

			const Real relCos = cosA * cosB + sinA * sinB;
			const Real relSin = cosA * sinB - sinA * cosB;

			const Vec2* localVertsA = localVertsAContainer.vertices();
			const Vec2* normalsA = localVertsAContainer.normals();
			const Vec2* localVertsB = localVertsBContainer.vertices();
			const Vec2* normalsB = localVertsBContainer.normals();

			for (uint32_t i = 0; i < countB; i++)
			{
				const Vec2 v = localVertsB[i];
				vertsB_inA[i] = {
					bodyDeltaLocal.x + relCos * v.x - relSin * v.y,
					bodyDeltaLocal.y + relSin * v.x + relCos * v.y
				};
				const Vec2 nB = normalsB[i];
				normalsB_inA[i] = { relCos * nB.x - relSin * nB.y, relSin * nB.x + relCos * nB.y };
				lanesB.set(i, vertsB_inA[i], normalsB_inA[i]);
			}
			for (uint32_t i = 0; i < countA; i++)
			{
				lanesA.set(i, localVertsA[i], normalsA[i]);
			}
			lanesA.pad(countA);
			lanesB.pad(countB);

			if (!computeOverlaps(lanesA, countA, lanesB, countB, overlapsA)) continue;
			if (!computeOverlaps(lanesB, countB, lanesA, countA, overlapsB)) continue;

			Vec2 normalLocal;
			Real depth = std::numeric_limits<Real>::max();
			SATAxis bestAxisType = SATAxis::A_EDGE;
			uint32_t bestAxisIndex = 0;
			Real bestAxisFacing = std::numeric_limits<Real>::max();

			for (uint32_t i = 0; i < countA; i++)
			{
				const Vec2 axisLocal = normalsA[i];

				const Real overlap = overlapsA[i];

				const Real axisFacing = -glm::dot(axisLocal, bodyDeltaLocal);

				if (overlap > depth) continue;
				if (overlap < depth || axisFacing < bestAxisFacing)
				{
					depth = overlap;
					normalLocal = axisLocal;
					bestAxisType = SATAxis::A_EDGE;
					bestAxisIndex = i;
					bestAxisFacing = axisFacing;
				}
			}

			for (uint32_t i = 0; i < countB; i++)
			{
				const Vec2 axisLocal = normalsB_inA[i];
				const Real overlap = overlapsB[i];

				const Real axisFacing = glm::dot(axisLocal, bodyDeltaLocal);

				if (overlap > depth) continue;
				if (overlap < depth || axisFacing < bestAxisFacing)
				{
					depth = overlap;
					normalLocal = -axisLocal;
					bestAxisType = SATAxis::B_EDGE;
					bestAxisIndex = i;
					bestAxisFacing = axisFacing;
				}
			}

			{
				const bool refIsA = bestAxisType == SATAxis::A_EDGE;

				const Vec2* refVertsPtr = refIsA ? localVertsA : vertsB_inA;
				const size_t refCount = refIsA ? countA : countB;

				const Vec2* incVertsPtr = refIsA ? vertsB_inA : localVertsA;
				const size_t incCount = refIsA ? countB : countA;

				Vec2 refNormalLocal = refIsA ? normalLocal : -normalLocal;
				Vec2 refEdgeStart, refEdgeEnd, refFaceCenter, sideDir;

				{
					const uint32_t i0 = bestAxisIndex;
					const uint32_t i1 = nextIndex(i0, uint32_t(refCount));

					refEdgeStart = refVertsPtr[i0];
					refEdgeEnd = refVertsPtr[i1];
					refFaceCenter = (refEdgeStart + refEdgeEnd) * Real(0.5);

					const Vec2 edge = refEdgeEnd - refEdgeStart;
					const Real edgeLenSquared = glm::dot(edge, edge);

					sideDir = edge * (Real(1) / std::sqrt(edgeLenSquared));
				}

				uint32_t incidentEdgeIndex = 0;
				Real minDot = std::numeric_limits<Real>::max();

				for (uint32_t i = 0; i < uint32_t(incCount); i++)
				{
					const Vec2 nLocal = refIsA ? normalsB_inA[i] : normalsA[i];

					const Real d = glm::dot(refNormalLocal, nLocal);
					if (d < minDot)
					{
						minDot = d;
						incidentEdgeIndex = i;
					}
				}

				Vec2 incEdgeStart = incVertsPtr[incidentEdgeIndex];
				Vec2 incEdgeEnd = incVertsPtr[nextIndex(incidentEdgeIndex, uint32_t(incCount))];

				Vec2 clipped[MAX_CONTACTS_PER_MANIFOLD] = { incEdgeStart, incEdgeEnd };
				if (clipSegment(clipped[0], clipped[1], refEdgeStart, sideDir)) goto nextPair;
				if (clipSegment(clipped[0], clipped[1], refEdgeEnd, -sideDir)) goto nextPair;

				const Real refPlaneDist = glm::dot(refFaceCenter, refNormalLocal);

				const uint32_t bodyTag = refIsA ? REFERENCE_BODY_TAG : 0u;
				const uint32_t id1 = bodyTag | incidentEdgeIndex;
				const uint32_t id2 = bodyTag | nextIndex(incidentEdgeIndex, uint32_t(incCount));

				Vec2 contactPoints[MAX_CONTACTS_PER_MANIFOLD];
				uint32_t contactIds[MAX_CONTACTS_PER_MANIFOLD];
				uint32_t contactCount = 0;

				const Vec2 normalWorld = rightA * normalLocal.x + upA * normalLocal.y;

				for (uint32_t i = 0; i < MAX_CONTACTS_PER_MANIFOLD; i++)
				{
					if (glm::dot(clipped[i], refNormalLocal) <= refPlaneDist + SAT_EPSILON)
					{
						contactPoints[contactCount] = positionA + rightA * clipped[i].x + upA * clipped[i].y;
						contactIds[contactCount] = (i == 0) ? id1 : id2;
						contactCount++;
					}
				}

				if (contactCount == 0) continue;

				outCollisionData.emplace_back(
					indexA, indexB,
					normalWorld,
					depth,
					contactCount,
					contactPoints[0],
					contactPoints[1],
					contactIds[0],
					contactIds[1]
				);
			}
		nextPair:
			continue;
		}
	}
}