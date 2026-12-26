#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Symmetric 3x3 matrix, used for inertia tensors.
	struct SymmetricMat3
	{
		Real xx{ 0 }, yy{ 0 }, zz{ 0 };
		Real xy{ 0 }, xz{ 0 }, yz{ 0 };

		SymmetricMat3& operator+=(const SymmetricMat3& other) noexcept
		{
			xx += other.xx;
			yy += other.yy;
			zz += other.zz;
			xy += other.xy;
			xz += other.xz;
			yz += other.yz;
			return *this;
		}

		SymmetricMat3& operator*=(Real scale) noexcept
		{
			xx *= scale;
			yy *= scale;
			zz *= scale;
			xy *= scale;
			xz *= scale;
			yz *= scale;
			return *this;
		}
	};

	inline Vec3 operator*(const SymmetricMat3& matrix, const Vec3& vector) noexcept
	{
		return Vec3
		(
			matrix.xx * vector.x + matrix.xy * vector.y + matrix.xz * vector.z,
			matrix.xy * vector.x + matrix.yy * vector.y + matrix.yz * vector.z,
			matrix.xz * vector.x + matrix.yz * vector.y + matrix.zz * vector.z
		);
	}

	inline Mat3 toMat3(const SymmetricMat3& matrix) noexcept
	{
		return Mat3
		(
			Vec3(matrix.xx, matrix.xy, matrix.xz),
			Vec3(matrix.xy, matrix.yy, matrix.yz),
			Vec3(matrix.xz, matrix.yz, matrix.zz)
		);
	}

	// Returns zero matrix if not positive definite.
	inline SymmetricMat3 inverseOrZero(const SymmetricMat3& matrix) noexcept
	{
		const Real cofactorXX = matrix.yy * matrix.zz - matrix.yz * matrix.yz;
		const Real cofactorXY = matrix.xz * matrix.yz - matrix.xy * matrix.zz;
		const Real cofactorXZ = matrix.xy * matrix.yz - matrix.xz * matrix.yy;
		const Real cofactorZZ = matrix.xx * matrix.yy - matrix.xy * matrix.xy;
		const Real determinant = matrix.xx * cofactorXX + matrix.xy * cofactorXY + matrix.xz * cofactorXZ;

		if (matrix.xx <= Real(0) || cofactorZZ <= Real(0) || determinant <= Real(0))
		{
			return SymmetricMat3{};
		}

		SymmetricMat3 inverse
		{
			cofactorXX,
			matrix.xx * matrix.zz - matrix.xz * matrix.xz,
			cofactorZZ,
			cofactorXY,
			cofactorXZ,
			matrix.xy * matrix.xz - matrix.xx * matrix.yz
		};
		inverse *= Real(1) / determinant;
		return inverse;
	}

	// R * local * transpose(R)
	inline SymmetricMat3 rotateTensor(const Mat3& rotation, const SymmetricMat3& local) noexcept
	{
		const Vec3 rowX(rotation[0].x, rotation[1].x, rotation[2].x);
		const Vec3 rowY(rotation[0].y, rotation[1].y, rotation[2].y);
		const Vec3 rowZ(rotation[0].z, rotation[1].z, rotation[2].z);

		const Vec3 productX = local * rowX;
		const Vec3 productY = local * rowY;
		const Vec3 productZ = local * rowZ;

		return SymmetricMat3
		{
			glm::dot(rowX, productX),
			glm::dot(rowY, productY),
			glm::dot(rowZ, productZ),
			glm::dot(rowX, productY),
			glm::dot(rowX, productZ),
			glm::dot(rowY, productZ)
		};
	}

	// Inertia of a point mass at 'offset' from the rotation center.
	inline SymmetricMat3 pointMassInertia(Real mass, const Vec3& offset) noexcept
	{
		const Vec3 squared = offset * offset;

		return SymmetricMat3
		{
			mass * (squared.y + squared.z),
			mass * (squared.x + squared.z),
			mass * (squared.x + squared.y),
			-mass * offset.x * offset.y,
			-mass * offset.x * offset.z,
			-mass * offset.y * offset.z
		};
	}
}
