#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	class Camera2D
	{
	public:
		Vec2 position{ 0.0, 0.0 };
		Real aspectRatio{ 1.0 };
		Real viewRange{ 1.0 }; // Inverse zoom.

		// NDC space.
		Vec2 screenToWorldSpace(const Vec2& screenPoint) const noexcept
		{
			const Real halfRange = viewRange * Real(0.5);
			const Real halfW = halfRange * aspectRatio;
			const Real halfH = halfRange;

			return Vec2(
				screenPoint.x * halfW + position.x,
				screenPoint.y * halfH + position.y
			);
		}

		void setViewRangeW(Real w, Real ratio)
		{
			viewRange = w / ratio;
			aspectRatio = ratio;
		}

		void setViewRangeH(Real h, Real ratio)
		{
			viewRange = h;
			aspectRatio = ratio;
		}

		[[nodiscard]]
		Mat4 getViewMatrix() const noexcept
		{
			return glm::translate(
				Mat4(Real(1.0)),
				Vec3(-position, Real(0.0))
			);
		}

		[[nodiscard]]
		Mat4 getProjectionMatrix() const noexcept
		{
			const Real halfRange = viewRange * Real(0.5);
			const Real halfW = halfRange * aspectRatio;
			const Real halfH = halfRange;

			return glm::ortho(
				-halfW,
				halfW,
				-halfH,
				halfH
			);
		}
	};
}