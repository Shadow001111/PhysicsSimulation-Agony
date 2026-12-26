#pragma once

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/gtx/structured_bindings.hpp>

namespace PS_AGONY_COMMON
{
	#ifdef PS_AGONY_REAL_DOUBLE
	using Real = double;
	#else
	using Real = float;
	#endif

	using Vec2 = glm::vec<2, Real>;
	using Vec3 = glm::vec<3, Real>;
	using Vec4 = glm::vec<4, Real>;

	using Mat3 = glm::mat<3, 3, Real>;
	using Mat4 = glm::mat<4, 4, Real>;

	using Quat = glm::qua<Real>;
}