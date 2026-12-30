#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"
#include "../HelperMethods.h"

#include "Common/Simd.h"
#include "Common/Profiling/TracyProfiler.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include "Ecstasy/Core/Portability.h"

#include <bit>

namespace PS_AGONY2D
{
	void NarrowPhaseCollisionDetector::collisionBoxBox(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Box-box collision");

		enum class SATAxis : uint32_t
		{
			A_RIGHT,
			A_UP,
			B_RIGHT,
			B_UP
		};

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT rotationCosPtr = colliders.worldRotationCos;
		const Real* ECSTASY_RESTRICT rotationSinPtr = colliders.worldRotationSin;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;

		DensePair pairBatch[RealV::lanes];

		alignas(RealV::bytes) Real positionAXBatch[RealV::lanes];
		alignas(RealV::bytes) Real positionAYBatch[RealV::lanes];
		alignas(RealV::bytes) Real positionBXBatch[RealV::lanes];
		alignas(RealV::bytes) Real positionBYBatch[RealV::lanes];
		alignas(RealV::bytes) Real cosABatch[RealV::lanes];
		alignas(RealV::bytes) Real sinABatch[RealV::lanes];
		alignas(RealV::bytes) Real cosBBatch[RealV::lanes];
		alignas(RealV::bytes) Real sinBBatch[RealV::lanes];
		alignas(RealV::bytes) Real halfWidthABatch[RealV::lanes];
		alignas(RealV::bytes) Real halfHeightABatch[RealV::lanes];
		alignas(RealV::bytes) Real halfWidthBBatch[RealV::lanes];
		alignas(RealV::bytes) Real halfHeightBBatch[RealV::lanes];

		alignas(RealV::bytes) Real overlapBatch[4][RealV::lanes];
		alignas(RealV::bytes) Real centerDeltaOnAxisBatch[4][RealV::lanes];

		const RealV zero(Real(0));
		const auto absMask = Simd::getAbsMask<RealV::ValueType, RealV::bits>();

		const size_t pairCount = pairs.size();
		for (size_t first = 0; first < pairCount; first += RealV::lanes)
		{
			// Unused lanes repeat the last pair and are masked out.
			const size_t batchCount = std::min<size_t>(RealV::lanes, pairCount - first);
			for (size_t j = 0; j < RealV::lanes; j++)
			{
				const DensePair pair = pairs[first + std::min(j, batchCount - 1)];
				pairBatch[j] = pair;

				positionAXBatch[j] = positionXPtr[pair.a];
				positionAYBatch[j] = positionYPtr[pair.a];
				positionBXBatch[j] = positionXPtr[pair.b];
				positionBYBatch[j] = positionYPtr[pair.b];

				cosABatch[j] = rotationCosPtr[pair.a];
				sinABatch[j] = rotationSinPtr[pair.a];
				cosBBatch[j] = rotationCosPtr[pair.b];
				sinBBatch[j] = rotationSinPtr[pair.b];

				const DenseIndex shapeA = shapeIndexPtr[pair.a];
				const DenseIndex shapeB = shapeIndexPtr[pair.b];

				halfWidthABatch[j] = halfWidthPtr[shapeA];
				halfHeightABatch[j] = halfHeightPtr[shapeA];
				halfWidthBBatch[j] = halfWidthPtr[shapeB];
				halfHeightBBatch[j] = halfHeightPtr[shapeB];
			}

			const RealV positionAXV = Simd::load(positionAXBatch);
			const RealV positionAYV = Simd::load(positionAYBatch);
			const RealV positionBXV = Simd::load(positionBXBatch);
			const RealV positionBYV = Simd::load(positionBYBatch);
			const RealV cosAV = Simd::load(cosABatch);
			const RealV sinAV = Simd::load(sinABatch);
			const RealV cosBV = Simd::load(cosBBatch);
			const RealV sinBV = Simd::load(sinBBatch);
			const RealV halfWidthAV = Simd::load(halfWidthABatch);
			const RealV halfHeightAV = Simd::load(halfHeightABatch);
			const RealV halfWidthBV = Simd::load(halfWidthBBatch);
			const RealV halfHeightBV = Simd::load(halfHeightBBatch);

			const RealV absRelativeCosV = absMask & (cosAV * cosBV + sinAV * sinBV);
			const RealV absRelativeSinV = absMask & (cosAV * sinBV - sinAV * cosBV);

			const RealV deltaX = positionBXV - positionAXV;
			const RealV deltaY = positionBYV - positionAYV;

			// Order: A_RIGHT, A_UP, B_RIGHT, B_UP.
			const RealV centerDeltaOnAxis[4] = {
				deltaX * cosAV + deltaY * sinAV,
				deltaY * cosAV - deltaX * sinAV,
				deltaX * cosBV + deltaY * sinBV,
				deltaY * cosBV - deltaX * sinBV
			};
			const RealV radiusSum[4] = {
				halfWidthAV + halfWidthBV * absRelativeCosV + halfHeightBV * absRelativeSinV,
				halfHeightAV + halfWidthBV * absRelativeSinV + halfHeightBV * absRelativeCosV,
				halfWidthBV + halfWidthAV * absRelativeCosV + halfHeightAV * absRelativeSinV,
				halfHeightBV + halfWidthAV * absRelativeSinV + halfHeightAV * absRelativeCosV
			};

			uint32_t separatedMask = 0;
			for (uint32_t axis = 0; axis < 4; axis++)
			{
				const RealV overlap = radiusSum[axis] - (absMask & centerDeltaOnAxis[axis]);
				separatedMask |= uint32_t(Simd::movemask(overlap < zero));
				Simd::store(overlapBatch[axis], overlap);
				Simd::store(centerDeltaOnAxisBatch[axis], centerDeltaOnAxis[axis]);
			}

			uint32_t collisionMask = ~separatedMask & ((1u << batchCount) - 1u);
			while (collisionMask != 0)
			{
				const int lane = std::countr_zero(collisionMask);
				collisionMask &= collisionMask - 1;

				const DenseIndex indexA = pairBatch[lane].a;
				const DenseIndex indexB = pairBatch[lane].b;

				const Vec2 positionA = { positionAXBatch[lane], positionAYBatch[lane] };
				const Vec2 positionB = { positionBXBatch[lane], positionBYBatch[lane] };

				const Real cosA = cosABatch[lane];
				const Real sinA = sinABatch[lane];
				const Real cosB = cosBBatch[lane];
				const Real sinB = sinBBatch[lane];

				const Real halfWidthA = halfWidthABatch[lane];
				const Real halfHeightA = halfHeightABatch[lane];
				const Real halfWidthB = halfWidthBBatch[lane];
				const Real halfHeightB = halfHeightBBatch[lane];

				const Vec2 rightA = { cosA,  sinA };
				const Vec2 upA = { -sinA, cosA };
				const Vec2 rightB = { cosB,  sinB };
				const Vec2 upB = { -sinB, cosB };

				const Real relCos = cosA * cosB + sinA * sinB;
				const Real relSin = cosA * sinB - sinA * cosB;

				const Real overlapArray[4] = { overlapBatch[0][lane], overlapBatch[1][lane], overlapBatch[2][lane], overlapBatch[3][lane] };
				const Real centerDeltaOnAxisArray[4] = { centerDeltaOnAxisBatch[0][lane], centerDeltaOnAxisBatch[1][lane], centerDeltaOnAxisBatch[2][lane], centerDeltaOnAxisBatch[3][lane] };
				const Vec2 axes[4] = { rightA, upA, rightB, upB };

				// Scalar branchless argmin (lowest index wins ties).
				const Real depth = std::fmin(std::fmin(overlapArray[0], overlapArray[1]), std::fmin(overlapArray[2], overlapArray[3]));
				const uint32_t notAxis0 = overlapArray[0] != depth;
				const uint32_t notAxis01 = notAxis0 & (uint32_t)(overlapArray[1] != depth);
				const uint32_t notAxis012 = notAxis01 & (uint32_t)(overlapArray[2] != depth);
				const uint32_t bestAxis = notAxis0 + notAxis01 + notAxis012;

				Vec2 normal = axes[bestAxis];
				flipSignIfNegative(normal, centerDeltaOnAxisArray[bestAxis]);

				//
				const bool refIsA = SATAxis(bestAxis) < SATAxis::B_RIGHT;

				Vec2 positionRef, positionInc;
				Real halfWidthRef, halfHeightRef, halfWidthInc, halfHeightInc;
				Vec2 rightRef, upRef, rightInc, upInc;
				Vec2 refNormal;

				if (refIsA)
				{
					positionRef = positionA;
					halfWidthRef = halfWidthA;
					halfHeightRef = halfHeightA;
					rightRef = rightA;
					upRef = upA;

					positionInc = positionB;
					halfWidthInc = halfWidthB;
					halfHeightInc = halfHeightB;
					rightInc = rightB;
					upInc = upB;

					refNormal = normal;
				}
				else
				{
					positionRef = positionB;
					halfWidthRef = halfWidthB;
					halfHeightRef = halfHeightB;
					rightRef = rightB;
					upRef = upB;

					positionInc = positionA;
					halfWidthInc = halfWidthA;
					halfHeightInc = halfHeightA;
					rightInc = rightA;
					upInc = upA;

					refNormal = -normal;
				}

				// refNormal == sign * (reference face axis), so no dot is needed.
				const Real sign = std::copysign(Real(1), refIsA ? centerDeltaOnAxisArray[bestAxis] : -centerDeltaOnAxisArray[bestAxis]);

				Vec2 refEdgeStart, refEdgeEnd, refFaceCenter, sideDir;
				{
					// The reference face axis is the SAT axis with the minimum overlap.
					const bool useX = SATAxis(bestAxis) == SATAxis::A_RIGHT || SATAxis(bestAxis) == SATAxis::B_RIGHT;

					if (useX)
					{
						refFaceCenter = positionRef + rightRef * (sign * halfWidthRef);
						sideDir = upRef;
					}
					else
					{
						refFaceCenter = positionRef + upRef * (sign * halfHeightRef);
						sideDir = rightRef;
					}
					const Vec2 edgeOffset = sideDir * (useX ? halfHeightRef : halfWidthRef);
					refEdgeStart = refFaceCenter + edgeOffset;
					refEdgeEnd = refFaceCenter - edgeOffset;
				}

				Vec2 incEdgeStart, incEdgeEnd;
				{
					// dot(refAxis, rightInc | upInc) per best axis: 0:(c,-s) 1:(s,c) 2:(c,s) 3:(-s,c), times 'sign'.
					const bool axisIsUp = (bestAxis & 1u) != 0;
					const Real sideTerm = (bestAxis == 0 || bestAxis == 3) ? -relSin : relSin;
					const Real dotX = sign * (axisIsUp ? sideTerm : relCos);
					const Real dotY = sign * (axisIsUp ? relCos : sideTerm);
					const bool useX = std::fabs(dotX) > std::fabs(dotY);
					const Real incSign = -std::copysign(Real(1), useX ? dotX : dotY);

					Vec2 faceCenter, edgeOffset;
					if (useX)
					{
						faceCenter = positionInc + rightInc * (incSign * halfWidthInc);
						edgeOffset = upInc * halfHeightInc;
					}
					else
					{
						faceCenter = positionInc + upInc * (incSign * halfHeightInc);
						edgeOffset = rightInc * halfWidthInc;
					}
					incEdgeStart = faceCenter + edgeOffset;
					incEdgeEnd = faceCenter - edgeOffset;
				}

				Vec2 clipped[MAX_CONTACTS_PER_MANIFOLD] = { incEdgeStart, incEdgeEnd };
				if (clipSegment(clipped[0], clipped[1], refEdgeStart, -sideDir)) continue;
				if (clipSegment(clipped[0], clipped[1], refEdgeEnd, sideDir)) continue;

				Vec2 contactPoints[MAX_CONTACTS_PER_MANIFOLD];
				uint32_t contactIds[MAX_CONTACTS_PER_MANIFOLD];
				uint32_t contactCount = 0;
				const Real refPlaneDist = glm::dot(refFaceCenter, refNormal);
				const uint32_t contactIdBase = (uint32_t)bestAxis << 1;
				for (uint32_t i = 0; i < MAX_CONTACTS_PER_MANIFOLD; i++)
				{
					if (glm::dot(clipped[i], refNormal) <= refPlaneDist + SAT_EPSILON)
					{
						contactPoints[contactCount] = clipped[i];
						contactIds[contactCount] = contactIdBase | i;
						contactCount++;
					}
				}
				if (contactCount == 0) continue;

				outCollisionData.emplace_back(
					indexA, indexB,
					normal,
					depth,
					contactCount,
					contactPoints[0],
					contactPoints[1],
					contactIds[0],
					contactIds[1]
				);
			}
		}
	}
}