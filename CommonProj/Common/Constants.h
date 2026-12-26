#pragma once
#include "Types/FloatingPoint.h"

#include <numbers>

namespace PS_AGONY_COMMON::Constants
{
	constexpr double FULL_PI = std::numbers::pi;

	constexpr Real PI = FULL_PI;
	constexpr Real INV_PI = 1.0 / FULL_PI;

	constexpr Real HALF_PI = FULL_PI * 0.5;
	constexpr Real INV_HALF_PI = 1.0 / (FULL_PI * 0.5);

	constexpr Real TWO_PI = FULL_PI * 2.0;
	constexpr Real INV_TWO_PI = 1.0 / (FULL_PI * 2.0);
}