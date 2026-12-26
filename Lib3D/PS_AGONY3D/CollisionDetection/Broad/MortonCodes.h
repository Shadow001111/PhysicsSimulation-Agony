#pragma once

#include "Ecstasy/Core/Portability.h"

#include <concepts>
#include <cstdint>

namespace PS_AGONY3D::MortonCodes
{
	template <typename T>
	concept MortonCode =
		std::same_as<T, uint32_t> || std::same_as<T, uint64_t>;

	template <typename T>
	concept Coordinate =
		std::same_as<T, float> || std::same_as<T, double>;

	void u32_float(
		uint32_t count,
		const float* ECSTASY_RESTRICT xPtr,
		const float* ECSTASY_RESTRICT yPtr,
		const float* ECSTASY_RESTRICT zPtr,
		uint32_t* ECSTASY_RESTRICT mortonCodePtr
	);

	void u32_double(
		uint32_t count,
		const double* ECSTASY_RESTRICT xPtr,
		const double* ECSTASY_RESTRICT yPtr,
		const double* ECSTASY_RESTRICT zPtr,
		uint32_t* ECSTASY_RESTRICT mortonCodePtr
	);

	void u64_float(
		uint32_t count,
		const float* ECSTASY_RESTRICT xPtr,
		const float* ECSTASY_RESTRICT yPtr,
		const float* ECSTASY_RESTRICT zPtr,
		uint64_t* ECSTASY_RESTRICT mortonCodePtr
	);

	void u64_double(
		uint32_t count,
		const double* ECSTASY_RESTRICT xPtr,
		const double* ECSTASY_RESTRICT yPtr,
		const double* ECSTASY_RESTRICT zPtr,
		uint64_t* ECSTASY_RESTRICT mortonCodePtr
	);

	template <MortonCode MortonT, Coordinate RealT>
	inline void encode3D(
		uint32_t count,
		const RealT* ECSTASY_RESTRICT xPtr,
		const RealT* ECSTASY_RESTRICT yPtr,
		const RealT* ECSTASY_RESTRICT zPtr,
		MortonT* ECSTASY_RESTRICT mortonCodePtr
	)
	{
		if constexpr (std::same_as<MortonT, uint32_t>)
		{
			if constexpr (std::same_as<RealT, float>)
			{
				u32_float(count, xPtr, yPtr, zPtr, mortonCodePtr);
			}
			else
			{
				u32_double(count, xPtr, yPtr, zPtr, mortonCodePtr);
			}
		}
		else
		{
			if constexpr (std::same_as<RealT, float>)
			{
				u64_float(count, xPtr, yPtr, zPtr, mortonCodePtr);
			}
			else
			{
				u64_double(count, xPtr, yPtr, zPtr, mortonCodePtr);
			}
		}
	}
}
