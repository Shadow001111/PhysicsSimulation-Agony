#pragma once

// Private helpers shared by the renderer translation units.

#include "FrameContext.h"

#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "Common/Constants.h"
#include "Common/FastCosSin.h"
#include "Ecstasy/Core/Portability.h"

#include <cstdint>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY2D;

	[[nodiscard]] inline AABB getCameraBounds(Camera2D& camera) noexcept
	{
		const Vec2 minCorner = camera.screenToWorldSpace({ -1.0, -1.0 });
		const Vec2 maxCorner = camera.screenToWorldSpace({ 1.0,  1.0 });

		return {
			.minX = std::fmin(minCorner.x, maxCorner.x),
			.minY = std::fmin(minCorner.y, maxCorner.y),
			.maxX = std::fmax(minCorner.x, maxCorner.x),
			.maxY = std::fmax(minCorner.y, maxCorner.y)
		};
	}

	[[nodiscard]] inline uint32_t idToHexColor(uint32_t x) noexcept
	{
		x ^= x >> 16;
		x *= 0x7feb352dU;
		x ^= x >> 15;
		x *= 0x846ca68bU;
		x ^= x >> 16;
		return x & 0xFFFFFF;
	}

	struct CullRect
	{
		float minX, minY, maxX, maxY;

		explicit CullRect(const AABB& aabb) noexcept :
			minX(static_cast<float>(aabb.minX)), minY(static_cast<float>(aabb.minY)),
			maxX(static_cast<float>(aabb.maxX)), maxY(static_cast<float>(aabb.maxY))
		{
		}

		[[nodiscard]] bool contains(float x, float y) const noexcept
		{
			return x >= minX && x <= maxX && y >= minY && y <= maxY;
		}

		[[nodiscard]] bool overlaps(float otherMinX, float otherMinY, float otherMaxX, float otherMaxY) const noexcept
		{
			return otherMaxX >= minX && otherMinX <= maxX && otherMaxY >= minY && otherMinY <= maxY;
		}
	};

	// Result is wrapped into [0, 2*pi) so it can be fed into FastCosSin.
	[[nodiscard]] __forceinline Real interpolateAndWrapRotation(Real rot, Real oldRot, Real wrapCount, Real alpha) noexcept
	{
		const Real fullRotation = rot + wrapCount * Constants::TWO_PI;

		Real interpolatedRotation = oldRot + (fullRotation - oldRot) * alpha;

		const Real wrapMultiple = std::trunc(interpolatedRotation * Constants::INV_TWO_PI);
		interpolatedRotation -= wrapMultiple * Constants::TWO_PI;

		const Real isRotNegativeMask = interpolatedRotation < 0;
		interpolatedRotation += isRotNegativeMask * Constants::TWO_PI;

		return interpolatedRotation;
	}

	struct BodyTransformSample
	{
		Real x, y; // World center of mass.
		Real cosR, sinR;
		Real rotation;
	};

	// Resolves a body's render transform. Built once per frame.
	// With interpolate == false the lerp and rotation wrap are skipped.
	struct BodyTransformContext
	{
		const Vec2* ECSTASY_RESTRICT oldPos;
		const Real* ECSTASY_RESTRICT oldRot;
		const Real* ECSTASY_RESTRICT wrapCount;

		const Vec2* ECSTASY_RESTRICT pos;
		const Real* ECSTASY_RESTRICT rot;

		Real alpha;
		bool interpolate;

		[[nodiscard]] static BodyTransformContext make(const BodySoAViewer& bodies, Real alpha, bool interpolate) noexcept
		{
			return BodyTransformContext{
				bodies.renderOldCom, bodies.renderOldRotation, bodies.renderRotationWrapCount,
				bodies.com, bodies.rotation,
				alpha, interpolate
			};
		}

		[[nodiscard]] __forceinline BodyTransformSample sample(DenseIndex bodyIndex) const noexcept
		{
			const Vec2 pos_ = pos[bodyIndex];
			if (interpolate)
			{
				const Vec2 oldPos_ = oldPos[bodyIndex];

				const Real interpolatedRotation = interpolateAndWrapRotation(rot[bodyIndex], oldRot[bodyIndex], wrapCount[bodyIndex], alpha);
				const auto [c, s] = FastCosSin::scalar(interpolatedRotation);

				return {
					oldPos_.x + (pos_.x - oldPos_.x) * alpha,
					oldPos_.y + (pos_.y - oldPos_.y) * alpha,
					c, s, interpolatedRotation
				};
			}
			else
			{
				const Real rotation = rot[bodyIndex];
				const auto [c, s] = FastCosSin::scalar(rotation);

				return { pos_.x, pos_.y, c, s, rotation };
			}
		}
	};

	struct ColliderPlacement
	{
		float x, y;
		float rotation;
		DenseIndex shapeIndex;
	};

	// Resolves a collider's world transform from its body's render transform.
	struct ColliderPlacer
	{
		const BodyTransformContext& transform;

		const DenseIndex* ECSTASY_RESTRICT bodyIndex;
		const DenseIndex* ECSTASY_RESTRICT shapeIndex;
		const Vec2* ECSTASY_RESTRICT comOffset;
		const Real* ECSTASY_RESTRICT rotation;

		[[nodiscard]] static ColliderPlacer make(const BodySoAViewer&, const ColliderSoAViewer& colliders, const BodyTransformContext& transform) noexcept
		{
			return ColliderPlacer{
				transform,
				colliders.bodyIndex, colliders.shapeIndex,
				colliders.comOffset, colliders.localRotation
			};
		}

		[[nodiscard]] __forceinline ColliderPlacement place(DenseIndex colliderIndex) const noexcept
		{
			const DenseIndex body = bodyIndex[colliderIndex];
			const BodyTransformSample sample = transform.sample(body);

			const Vec2 offset = comOffset[colliderIndex];

			return {
				static_cast<float>(sample.x + (offset.x * sample.cosR - offset.y * sample.sinR)),
				static_cast<float>(sample.y + (offset.x * sample.sinR + offset.y * sample.cosR)),
				static_cast<float>(sample.rotation + rotation[colliderIndex]),
				shapeIndex[colliderIndex]
			};
		}
	};
}
