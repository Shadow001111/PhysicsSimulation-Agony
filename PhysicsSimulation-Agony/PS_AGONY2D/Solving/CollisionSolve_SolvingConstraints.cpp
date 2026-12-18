#include "CollisionSolver.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "PS_AGONY2D/Simd.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
	__forceinline void CollisionSolver::solveNormalIterative1P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		Real& outJn
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& contactData = velocityConstraintData.points[0];

		const Real velocityAlongNormal = glm::dot(velocities.linearB - velocities.linearA, normal) +
			contactData.rBn * velocities.angularB - contactData.rAn * velocities.angularA;

		Real& accumulatedJn = collisionData.impulses[0].normalImpulseAccumulator;
		outJn = 0;

		if (!(velocityAlongNormal > 0 && accumulatedJn == 0))
		{
			const Real jn = (contactData.velocityBias - velocityAlongNormal) * contactData.normalMass;
			const Real oldJn = accumulatedJn;
			accumulatedJn = std::fmax(Real(0), oldJn + jn);
			const Real deltaJn = accumulatedJn - oldJn;

			outJn = accumulatedJn;

			const Vec2 impulse = deltaJn * normal;
			velocities.linearA -= impulse * invMassA;
			velocities.angularA -= deltaJn * contactData.rAn * invInertiaA;
			velocities.linearB += impulse * invMassB;
			velocities.angularB += deltaJn * contactData.rBn * invInertiaB;
		}
	}

	__forceinline void CollisionSolver::solveFrictionIterative1P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& tangent,
		Real staticFriction,
		Real dynamicFriction,
		Real jn
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& contactData = velocityConstraintData.points[0];

		const Real currentSlipVel = glm::dot(velocities.linearB - velocities.linearA, tangent) +
			contactData.rBt * velocities.angularB - contactData.rAt * velocities.angularA;

		const Real jt = -currentSlipVel * contactData.tangentMass;

		Real& accumulatedJt = collisionData.impulses[0].tangentImpulseAccumulator;
		const Real oldJt = accumulatedJt;
		Real targetJt = oldJt + jt;

		const Real maxStatic = jn * staticFriction;
		const Real maxDynamic = jn * dynamicFriction;
		const Real dynamicJt = glm::clamp(targetJt, -maxDynamic, maxDynamic);
		accumulatedJt = std::fabs(targetJt) <= maxStatic ? targetJt : dynamicJt;

		const Real deltaJt = accumulatedJt - oldJt;
		const Vec2 impulse = deltaJt * tangent;

		velocities.linearA -= impulse * invMassA;
		velocities.linearB += impulse * invMassB;
		velocities.angularA -= deltaJt * contactData.rAt * invInertiaA;
		velocities.angularB += deltaJt * contactData.rBt * invInertiaB;
	}

	__forceinline void CollisionSolver::solveNormalIterative2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		for (uint32_t i = 0; i < 2; i++)
		{
			const auto& contactData = velocityConstraintData.points[i];

			const Real velocityAlongNormal = glm::dot(velocities.linearB - velocities.linearA, normal) +
				contactData.rBn * velocities.angularB - contactData.rAn * velocities.angularA;

			const Real jn = (contactData.velocityBias - velocityAlongNormal) * contactData.normalMass;

			Real& accumulatedJn = collisionData.impulses[i].normalImpulseAccumulator;
			const Real oldJn = accumulatedJn;
			accumulatedJn = std::fmax(Real(0), oldJn + jn);
			const Real deltaJn = accumulatedJn - oldJn;

			jnArray[i] = accumulatedJn;

			const Vec2 impulse = deltaJn * normal;

			velocities.linearA -= impulse * invMassA;
			velocities.linearB += impulse * invMassB;
			velocities.angularA -= deltaJn * contactData.rAn * invInertiaA;
			velocities.angularB += deltaJn * contactData.rBn * invInertiaB;
		}
	}

	bool CollisionSolver::trySolveBlock2P(
		const VelocityConstraintData& velocityConstraintData,
		Real accumulatedImpulse0,
		Real accumulatedImpulse1,
		Real velocityAlongNormal0,
		Real velocityAlongNormal1,
		Real effectiveMass,
		Real invInertiaA,
		Real invInertiaB,
		Real& outX0,
		Real& outX1
	)
	{
		constexpr Real EPS = Real(1e-6);

		const auto& c0 = velocityConstraintData.points[0];
		const auto& c1 = velocityConstraintData.points[1];

		const Real K00 = effectiveMass + c0.rAn * c0.rAn * invInertiaA + c0.rBn * c0.rBn * invInertiaB;
		const Real K11 = effectiveMass + c1.rAn * c1.rAn * invInertiaA + c1.rBn * c1.rBn * invInertiaB;
		const Real K01 = effectiveMass + c0.rAn * c1.rAn * invInertiaA + c0.rBn * c1.rBn * invInertiaB;

		const Real bPrime0 = c0.velocityBias - velocityAlongNormal0 + K00 * accumulatedImpulse0 + K01 * accumulatedImpulse1;
		const Real bPrime1 = c1.velocityBias - velocityAlongNormal1 + K01 * accumulatedImpulse0 + K11 * accumulatedImpulse1;

		outX0 = 0;
		outX1 = 0;

		// Solves the 2x2 normal LCP:  x >= 0,  w = Kx - b' >= 0,  x.w = 0.
		// Returns true if one of the four complementarity cases gave a valid solution.
		// Returns false only for an ill-conditioned K or rounding at a case boundary.

		// Case 1: both points active. x = K^-1 * b'.
		const Real det = K00 * K11 - K01 * K01;
		const Real maxK = std::fmax(K00, K11);
		if (maxK * maxK < SimulationSettings::MAX_CONDITION_NUMBER * det) // Implies det > 0.
		{
			const Real invDet = Real(1) / det;
			const Real s0 = (K11 * bPrime0 - K01 * bPrime1) * invDet;
			const Real s1 = (K00 * bPrime1 - K01 * bPrime0) * invDet;
			if (s0 >= -EPS && s1 >= -EPS)
			{
				outX0 = std::fmax(s0, Real(0));
				outX1 = std::fmax(s1, Real(0));
				return true;
			}
		}

		// Case 2: only point 1 active. Point 0 needs w0 = K01 * x1 - b'0 >= 0.
		if (K11 > 0)
		{
			const Real s1 = bPrime1 / K11;
			if (s1 >= -EPS && (K01 * s1 - bPrime0) >= -EPS)
			{
				outX0 = 0;
				outX1 = std::fmax(s1, Real(0));
				return true;
			}
		}

		// Case 3: only point 0 active. Point 1 needs w1 = K01 * x0 - b'1 >= 0.
		if (K00 > 0)
		{
			const Real s0 = bPrime0 / K00;
			if (s0 >= -EPS && (K01 * s0 - bPrime1) >= -EPS)
			{
				outX0 = std::fmax(s0, Real(0));
				outX1 = 0;
				return true;
			}
		}

		// Case 4: both points inactive. Valid when w = -b' >= 0 for both.
		if (bPrime0 <= EPS && bPrime1 <= EPS)
		{
			outX0 = 0;
			outX1 = 0;
			return true;
		}

		return false;
	}

	__forceinline void CollisionSolver::solveNormalBlock2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		Real effectiveMass,
		std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& c0 = velocityConstraintData.points[0];
		const auto& c1 = velocityConstraintData.points[1];

		const Real dvn = glm::dot(velocities.linearB - velocities.linearA, normal);
		const Real velocityAlongNormal0 = dvn + c0.rBn * velocities.angularB - c0.rAn * velocities.angularA;
		const Real velocityAlongNormal1 = dvn + c1.rBn * velocities.angularB - c1.rAn * velocities.angularA;

		Real& accumulatedImpulse0 = collisionData.impulses[0].normalImpulseAccumulator;
		Real& accumulatedImpulse1 = collisionData.impulses[1].normalImpulseAccumulator;

		Real x0 = 0, x1 = 0;
		if (!trySolveBlock2P(
			velocityConstraintData,
			accumulatedImpulse0,
			accumulatedImpulse1,
			velocityAlongNormal0,
			velocityAlongNormal1,
			effectiveMass,
			invInertiaA,
			invInertiaB,
			x0,
			x1
		))
		{
			solveNormalIterative2P(
				velocityConstraintData,
				collisionData,
				velocities,
				normal,
				jnArray
			);
		}
		else
		{
			const Real deltaJn0 = x0 - accumulatedImpulse0;
			const Real deltaJn1 = x1 - accumulatedImpulse1;

			accumulatedImpulse0 = x0;
			accumulatedImpulse1 = x1;

			jnArray[0] = x0;
			jnArray[1] = x1;

			const Real jnSum = deltaJn0 + deltaJn1;

			velocities.linearA -= normal * (jnSum * invMassA);
			velocities.linearB += normal * (jnSum * invMassB);
			velocities.angularA -= (deltaJn0 * c0.rAn + deltaJn1 * c1.rAn) * invInertiaA;
			velocities.angularB += (deltaJn0 * c0.rBn + deltaJn1 * c1.rBn) * invInertiaB;
		}
	}

	__forceinline void CollisionSolver::solveFrictionIterative2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& tangent,
		Real staticFriction,
		Real dynamicFriction,
		const std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		for (uint32_t i = 0; i < 2; i++)
		{
			const auto& contactData = velocityConstraintData.points[i];

			const Real currentSlipVel = glm::dot(velocities.linearB - velocities.linearA, tangent) +
				contactData.rBt * velocities.angularB - contactData.rAt * velocities.angularA;

			const Real jt = -currentSlipVel * contactData.tangentMass;

			Real& accumulatedJt = collisionData.impulses[i].tangentImpulseAccumulator;
			const Real oldJt = accumulatedJt;
			Real targetJt = oldJt + jt;
			const Real jn = jnArray[i];

			const Real maxStatic = jn * staticFriction;
			const Real maxDynamic = jn * dynamicFriction;
			const Real dynamicJt = glm::clamp(targetJt, -maxDynamic, maxDynamic);
			accumulatedJt = std::fabs(targetJt) <= maxStatic ? targetJt : dynamicJt;

			const Real deltaJt = accumulatedJt - oldJt;
			const Vec2 impulse = deltaJt * tangent;

			velocities.linearA -= impulse * invMassA;
			velocities.linearB += impulse * invMassB;
			velocities.angularA -= deltaJt * contactData.rAt * invInertiaA;
			velocities.angularB += deltaJt * contactData.rBt * invInertiaB;
		}
	}

	void CollisionSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve collision velocity constraints", PS_AGONY2D::Profiling::Color::Violet);

		VelocityHotData* ECSTASY_RESTRICT collisionDataPtr = velocityHotContainer.data();
		const VelocityConstraintData* ECSTASY_RESTRICT constraintDataPtr = velocityConstraintContainer.data();
		const FrictionData* ECSTASY_RESTRICT frictionDataSpanPtr = frictionDataContainer.data();

		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		for (size_t c = pass.begin; c < pass.begin + pass.size; c++)
		{
			VelocityHotData& collisionData = collisionDataPtr[c];
			const VelocityConstraintData& velocityConstraintData = constraintDataPtr[c];
			const FrictionData& frictionData = frictionDataSpanPtr[c];

			const ObjectDenseIndex bodyIndexA = collisionData.bodyA;
			const ObjectDenseIndex bodyIndexB = collisionData.bodyB;

			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;

			BodyVelocities velocities;
			velocities.linearA = velocityPtr[bodyIndexA];
			velocities.linearB = velocityPtr[bodyIndexB];
			velocities.angularA = angularVelocityPtr[bodyIndexA];
			velocities.angularB = angularVelocityPtr[bodyIndexB];

			const Vec2 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;
			const Vec2 tangent = { -normal.y, normal.x };

			const Real staticFriction = frictionData.staticFriction;
			const Real dynamicFriction = frictionData.dynamicFriction;

			if (contactCount == 1)
			{
				Real jnSingle = 0;
				solveNormalIterative1P(
					velocityConstraintData,
					collisionData,
					velocities,
					normal,
					jnSingle
				);

				solveFrictionIterative1P(
					velocityConstraintData,
					collisionData,
					velocities,
					tangent,
					staticFriction,
					dynamicFriction,
					jnSingle
				);
			}
			else
			{
				const Real effectiveMass = invMassA + invMassB;
				std::array<Real, 2> jnArray{};

				if (SimulationSettings::NORMAL_SOLVER_TYPE == SimulationSettings::SolverType::Block)
				{
					solveNormalBlock2P(
						velocityConstraintData,
						collisionData,
						velocities,
						normal,
						effectiveMass,
						jnArray
					);
				}
				else
				{
					solveNormalIterative2P(
						velocityConstraintData,
						collisionData,
						velocities,
						normal,
						jnArray
					);
				}

				solveFrictionIterative2P(
					velocityConstraintData,
					collisionData,
					velocities,
					tangent,
					staticFriction,
					dynamicFriction,
					jnArray
				);
			}

			// Store results.
			if (invMassA > 0) [[likely]]
			{
				velocityPtr[bodyIndexA] = velocities.linearA;
				angularVelocityPtr[bodyIndexA] = velocities.angularA;
			}
			if (invMassB > 0) [[likely]]
			{
				velocityPtr[bodyIndexB] = velocities.linearB;
				angularVelocityPtr[bodyIndexB] = velocities.angularB;
			}
		}
	}

	//void CollisionSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	//{
	//	TRACY_SCOPE_NC("Solve collision velocity constraints", PS_AGONY2D::Profiling::Color::Violet);
	//
	//	VelocityHotData* ECSTASY_RESTRICT collisionDataPtr = velocityHotContainer.data();
	//	const VelocityConstraintData* ECSTASY_RESTRICT constraintDataPtr = velocityConstraintContainer.data();
	//	const FrictionData* ECSTASY_RESTRICT frictionDataPtr = frictionDataContainer.data();
	//
	//	Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
	//	Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
	//
	//	const size_t begin = pass.begin;
	//	const size_t size = pass.size;
	//
	//	using IRealV = SimdReg<Real, 128>;
	//
	//	constexpr size_t N = IRealV::lanes;
	//
	//	auto solveSingle = [&](size_t c)
	//		{
	//			VelocityHotData& collisionData = collisionDataPtr[c];
	//			const VelocityConstraintData& velocityConstraintData = constraintDataPtr[c];
	//			const FrictionData& frictionData = frictionDataPtr[c];
	//
	//			const ObjectDenseIndex bodyIndexA = collisionData.bodyA;
	//			const ObjectDenseIndex bodyIndexB = collisionData.bodyB;
	//
	//			const Real invMassA = collisionData.invMassA;
	//			const Real invMassB = collisionData.invMassB;
	//
	//			BodyVelocities velocities;
	//			velocities.linearA = velocityPtr[bodyIndexA];
	//			velocities.linearB = velocityPtr[bodyIndexB];
	//			velocities.angularA = angularVelocityPtr[bodyIndexA];
	//			velocities.angularB = angularVelocityPtr[bodyIndexB];
	//
	//			const Vec2 normal = collisionData.normal;
	//			const uint32_t contactCount = collisionData.contactCount;
	//			const Vec2 tangent = { -normal.y, normal.x };
	//
	//			const Real staticFriction = frictionData.staticFriction;
	//			const Real dynamicFriction = frictionData.dynamicFriction;
	//
	//			if (contactCount == 1)
	//			{
	//				Real jnSingle = 0;
	//
	//				solveNormalIterative1P(
	//					velocityConstraintData,
	//					collisionData,
	//					velocities,
	//					normal,
	//					jnSingle
	//				);
	//
	//				solveFrictionIterative1P(
	//					velocityConstraintData,
	//					collisionData,
	//					velocities,
	//					tangent,
	//					staticFriction,
	//					dynamicFriction,
	//					jnSingle
	//				);
	//			}
	//			else
	//			{
	//				const Real effectiveMass = invMassA + invMassB;
	//				std::array<Real, 2> jnArray{};
	//
	//				if (SimulationSettings::NORMAL_SOLVER_TYPE == SimulationSettings::SolverType::Block)
	//				{
	//					solveNormalBlock2P(
	//						velocityConstraintData,
	//						collisionData,
	//						velocities,
	//						normal,
	//						effectiveMass,
	//						jnArray
	//					);
	//				}
	//				else
	//				{
	//					solveNormalIterative2P(
	//						velocityConstraintData,
	//						collisionData,
	//						velocities,
	//						normal,
	//						jnArray
	//					);
	//				}
	//
	//				solveFrictionIterative2P(
	//					velocityConstraintData,
	//					collisionData,
	//					velocities,
	//					tangent,
	//					staticFriction,
	//					dynamicFriction,
	//					jnArray
	//				);
	//			}
	//
	//			if (invMassA > 0) [[likely]]
	//			{
	//				velocityPtr[bodyIndexA] = velocities.linearA;
	//				angularVelocityPtr[bodyIndexA] = velocities.angularA;
	//			}
	//
	//			if (invMassB > 0) [[likely]]
	//			{
	//				velocityPtr[bodyIndexB] = velocities.linearB;
	//				angularVelocityPtr[bodyIndexB] = velocities.angularB;
	//			}
	//		};
	//
	//	const auto solveBatch = [&]<bool TwoPoints>(size_t first)
	//	{
	//		constexpr size_t LANES = IRealV::lanes;
	//		constexpr size_t Bits = IRealV::bits;
	//
	//		VelocityHotData* data = &collisionDataPtr[first];
	//		const VelocityConstraintData* constraints = &constraintDataPtr[first];
	//		const FrictionData* friction = &frictionDataPtr[first];
	//
	//		// set() takes the highest lane first.
	//		const auto makeIndices = [](const auto& value)
	//			{
	//				if constexpr (Bits == 128)
	//					return Simd::set<int32_t, Bits>(value(3), value(2), value(1), value(0));
	//				else
	//					return Simd::set<int32_t, Bits>(value(7), value(6), value(5), value(4), value(3), value(2), value(1), value(0));
	//			};
	//		// Loads 4 floats of lane k (and k + 4) starting at pointer(k).
	//		// HighHalf loads from 4 floats earlier, so that it doesn't read past the object.
	//		const auto loadRows = []<bool HighHalf>(const auto& pointer, size_t k)
	//		{
	//			if constexpr (Bits == 128)
	//				return Simd::loadu<float, Bits>(pointer(k));
	//			else if constexpr (HighHalf)
	//				return Simd::permute2x128<1, 3>(Simd::loadu<float, Bits>(pointer(k) - 4), Simd::loadu<float, Bits>(pointer(k + 4) - 4));
	//			else
	//				return Simd::permute2x128<0, 2>(Simd::loadu<float, Bits>(pointer(k)), Simd::loadu<float, Bits>(pointer(k + 4)));
	//		};
	//		const auto transpose = [](IRealV& r0, IRealV& r1, IRealV& r2, IRealV& r3)
	//			{
	//				const auto t0 = Simd::as<double>(Simd::unpackLow(r0, r1));
	//				const auto t1 = Simd::as<double>(Simd::unpackHigh(r0, r1));
	//				const auto t2 = Simd::as<double>(Simd::unpackLow(r2, r3));
	//				const auto t3 = Simd::as<double>(Simd::unpackHigh(r2, r3));
	//				r0 = Simd::as<float>(Simd::unpackLow(t0, t2));
	//				r1 = Simd::as<float>(Simd::unpackHigh(t0, t2));
	//				r2 = Simd::as<float>(Simd::unpackLow(t1, t3));
	//				r3 = Simd::as<float>(Simd::unpackHigh(t1, t3));
	//			};
	//		// Stores (x, y) of every lane to pointer(lane).
	//		const auto storePairs = [](const auto& pointer, const IRealV& x, const IRealV& y)
	//			{
	//				const auto storeHalf = [&](size_t lane, const Simd::Simd<float, 128>& xHalf, const Simd::Simd<float, 128>& yHalf)
	//					{
	//						const auto lo = Simd::as<int32_t>(Simd::unpackLow(xHalf, yHalf));
	//						const auto hi = Simd::as<int32_t>(Simd::unpackHigh(xHalf, yHalf));
	//						Simd::storeLowerInt64(reinterpret_cast<int32_t*>(pointer(lane)), lo);
	//						Simd::storeLowerInt64(reinterpret_cast<int32_t*>(pointer(lane + 1)), Simd::shuffle<0x4E>(lo));
	//						Simd::storeLowerInt64(reinterpret_cast<int32_t*>(pointer(lane + 2)), hi);
	//						Simd::storeLowerInt64(reinterpret_cast<int32_t*>(pointer(lane + 3)), Simd::shuffle<0x4E>(hi));
	//					};
	//
	//				if constexpr (Bits == 128)
	//				{
	//					storeHalf(0, x, y);
	//				}
	//				else
	//				{
	//					storeHalf(0, Simd::extract128From256<0>(x), Simd::extract128From256<0>(y));
	//					storeHalf(4, Simd::extract128From256<1>(x), Simd::extract128From256<1>(y));
	//				}
	//			};
	//
	//		std::array<ObjectDenseIndex, LANES> indicesA, indicesB;
	//		for (size_t lane = 0; lane < LANES; lane++)
	//		{
	//			indicesA[lane] = data[lane].bodyA;
	//			indicesB[lane] = data[lane].bodyB;
	//		}
	//
	//		static_assert(sizeof(Vec2) == 2 * sizeof(float));
	//		static_assert(sizeof(VelocityHotData) % sizeof(float) == 0);
	//		static_assert(sizeof(FrictionData) % sizeof(float) == 0);
	//
	//		const auto velocityIndicesA = makeIndices([&](size_t k) { return static_cast<int32_t>(2 * indicesA[k]); });
	//		const auto velocityIndicesB = makeIndices([&](size_t k) { return static_cast<int32_t>(2 * indicesB[k]); });
	//		const auto angularIndicesA = makeIndices([&](size_t k) { return static_cast<int32_t>(indicesA[k]); });
	//		const auto angularIndicesB = makeIndices([&](size_t k) { return static_cast<int32_t>(indicesB[k]); });
	//		const auto dataIndices = makeIndices([](size_t k) { return static_cast<int32_t>(k * sizeof(VelocityHotData) / sizeof(float)); });
	//		const auto frictionIndices = makeIndices([](size_t k) { return static_cast<int32_t>(k * sizeof(FrictionData) / sizeof(float)); });
	//
	//		IRealV vAx = Simd::gather<float, Bits>(&velocityPtr->x, velocityIndicesA);
	//		IRealV vAy = Simd::gather<float, Bits>(&velocityPtr->y, velocityIndicesA);
	//		IRealV vBx = Simd::gather<float, Bits>(&velocityPtr->x, velocityIndicesB);
	//		IRealV vBy = Simd::gather<float, Bits>(&velocityPtr->y, velocityIndicesB);
	//		IRealV wA = Simd::gather<float, Bits>(angularVelocityPtr, angularIndicesA);
	//		IRealV wB = Simd::gather<float, Bits>(angularVelocityPtr, angularIndicesB);
	//
	//		const auto invMassPointer = [&](size_t k) { return &data[k].invMassA; };
	//		IRealV invMassA = loadRows.template operator() < true > (invMassPointer, 0);
	//		IRealV invMassB = loadRows.template operator() < true > (invMassPointer, 1);
	//		IRealV invInertiaA = loadRows.template operator() < true > (invMassPointer, 2);
	//		IRealV invInertiaB = loadRows.template operator() < true > (invMassPointer, 3);
	//		transpose(invMassA, invMassB, invInertiaA, invInertiaB);
	//
	//		const IRealV nx = Simd::gather<float, Bits>(&data->normal.x, dataIndices);
	//		const IRealV ny = Simd::gather<float, Bits>(&data->normal.y, dataIndices);
	//
	//		const IRealV staticFriction = Simd::gather<float, Bits>(&friction->staticFriction, frictionIndices);
	//		const IRealV dynamicFriction = Simd::gather<float, Bits>(&friction->dynamicFriction, frictionIndices);
	//
	//		const IRealV zero = Simd::fillLanesWithZero<float, Bits>();
	//
	//		struct Point
	//		{
	//			IRealV rAn, rBn, rAt, rBt, normalMass, tangentMass, velocityBias;
	//			IRealV accumulatedJn, accumulatedJt;
	//		};
	//
	//		const auto loadPoint = [&]<uint32_t I>()
	//		{
	//			Point point;
	//
	//			const auto anglePointer = [&](size_t k) { return &constraints[k].points[I].rAn; };
	//			point.rAn = loadRows.template operator() < I == 1 > (anglePointer, 0);
	//			point.rBn = loadRows.template operator() < I == 1 > (anglePointer, 1);
	//			point.rAt = loadRows.template operator() < I == 1 > (anglePointer, 2);
	//			point.rBt = loadRows.template operator() < I == 1 > (anglePointer, 3);
	//			transpose(point.rAn, point.rBn, point.rAt, point.rBt);
	//
	//			// Loaded from rBt, so that the last point doesn't read past the constraint.
	//			const auto massPointer = [&](size_t k) { return &constraints[k].points[I].rBt; };
	//			IRealV unused = loadRows.template operator() < I == 1 > (massPointer, 0);
	//			point.normalMass = loadRows.template operator() < I == 1 > (massPointer, 1);
	//			point.tangentMass = loadRows.template operator() < I == 1 > (massPointer, 2);
	//			point.velocityBias = loadRows.template operator() < I == 1 > (massPointer, 3);
	//			transpose(unused, point.normalMass, point.tangentMass, point.velocityBias);
	//
	//			point.accumulatedJn = Simd::gather<float, Bits>(&data->impulses[I].normalImpulseAccumulator, dataIndices);
	//			point.accumulatedJt = Simd::gather<float, Bits>(&data->impulses[I].tangentImpulseAccumulator, dataIndices);
	//
	//			return point;
	//		};
	//
	//		const auto storeImpulses = [&](uint32_t i, const IRealV& jn, const IRealV& jt)
	//			{
	//				storePairs([&](size_t k) { return &data[k].impulses[i].normalImpulseAccumulator; }, jn, jt);
	//			};
	//
	//		// Impulses are the accumulated deltas of this iteration.
	//		const auto applyNormal = [&](const IRealV& delta, const IRealV& angularA, const IRealV& angularB)
	//			{
	//				const IRealV px = delta * nx;
	//				const IRealV py = delta * ny;
	//				vAx = Simd::negMulAdd(px, invMassA, vAx);
	//				vAy = Simd::negMulAdd(py, invMassA, vAy);
	//				wA = Simd::negMulAdd(angularA, invInertiaA, wA);
	//				vBx = Simd::mulAdd(px, invMassB, vBx);
	//				vBy = Simd::mulAdd(py, invMassB, vBy);
	//				wB = Simd::mulAdd(angularB, invInertiaB, wB);
	//			};
	//
	//		// Tangent is (-ny, nx).
	//		const auto solveFriction = [&](const Point& point, const IRealV& jn)
	//			{
	//				const IRealV slipVelocity = Simd::mulSub(vBy - vAy, nx, (vBx - vAx) * ny) + Simd::mulSub(point.rBt, wB, point.rAt * wA);
	//
	//				const IRealV targetJt = Simd::negMulAdd(slipVelocity, point.tangentMass, point.accumulatedJt);
	//				const IRealV maxStatic = jn * staticFriction;
	//				const IRealV maxDynamic = jn * dynamicFriction;
	//				const IRealV dynamicJt = Simd::clamp(targetJt, -maxDynamic, maxDynamic);
	//				const IRealV absTargetJt = targetJt & Simd::getAbsMask<float, Bits>();
	//				const IRealV jt = Simd::blendv(dynamicJt, targetJt, absTargetJt <= maxStatic);
	//				const IRealV deltaJt = jt - point.accumulatedJt;
	//
	//				const IRealV qx = deltaJt * ny;
	//				const IRealV qy = deltaJt * nx;
	//				vAx = Simd::mulAdd(qx, invMassA, vAx);
	//				vAy = Simd::negMulAdd(qy, invMassA, vAy);
	//				wA = Simd::negMulAdd(deltaJt * point.rAt, invInertiaA, wA);
	//				vBx = Simd::negMulAdd(qx, invMassB, vBx);
	//				vBy = Simd::mulAdd(qy, invMassB, vBy);
	//				wB = Simd::mulAdd(deltaJt * point.rBt, invInertiaB, wB);
	//
	//				return jt;
	//			};
	//
	//		const Point point0 = loadPoint.template operator() < 0 > ();
	//		const IRealV velocityAlongNormal0 = (vBx - vAx) * nx + (vBy - vAy) * ny + Simd::mulSub(point0.rBn, wB, point0.rAn * wA);
	//
	//		if constexpr (!TwoPoints)
	//		{
	//			const auto skip = (velocityAlongNormal0 > zero) & (point0.accumulatedJn == zero);
	//			const IRealV jn = Simd::blendv(Simd::max(zero,
	//				Simd::mulAdd(point0.velocityBias - velocityAlongNormal0, point0.normalMass, point0.accumulatedJn)), zero, skip);
	//			const IRealV deltaJn = jn - point0.accumulatedJn;
	//
	//			applyNormal(deltaJn, deltaJn * point0.rAn, deltaJn * point0.rBn);
	//
	//			const IRealV jt = solveFriction(point0, jn);
	//			storeImpulses(0, jn, jt);
	//		}
	//		else
	//		{
	//			const Point point1 = loadPoint.template operator() < 1 > ();
	//			const IRealV velocityAlongNormal1 = (vBx - vAx) * nx + (vBy - vAy) * ny + Simd::mulSub(point1.rBn, wB, point1.rAn * wA);
	//
	//			const IRealV a0 = point0.accumulatedJn;
	//			const IRealV a1 = point1.accumulatedJn;
	//
	//			const IRealV effectiveMass = invMassA + invMassB;
	//			const IRealV K00 = effectiveMass + point0.rAn * point0.rAn * invInertiaA + point0.rBn * point0.rBn * invInertiaB;
	//			const IRealV K11 = effectiveMass + point1.rAn * point1.rAn * invInertiaA + point1.rBn * point1.rBn * invInertiaB;
	//			const IRealV K01 = effectiveMass + point0.rAn * point1.rAn * invInertiaA + point0.rBn * point1.rBn * invInertiaB;
	//
	//			// Iterative solution, kept by lanes where no block case is valid.
	//			IRealV x0 = Simd::max(zero, Simd::mulAdd(point0.velocityBias - velocityAlongNormal0, point0.normalMass, a0));
	//			const IRealV updatedVelocity1 = Simd::mulAdd(x0 - a0, K01, velocityAlongNormal1);
	//			IRealV x1 = Simd::max(zero, Simd::mulAdd(point1.velocityBias - updatedVelocity1, point1.normalMass, a1));
	//
	//			if constexpr (SimulationSettings::NORMAL_SOLVER_TYPE == SimulationSettings::SolverType::Block)
	//			{
	//				const IRealV b0 = point0.velocityBias - velocityAlongNormal0 + K00 * a0 + K01 * a1;
	//				const IRealV b1 = point1.velocityBias - velocityAlongNormal1 + K01 * a0 + K11 * a1;
	//
	//				const IRealV epsilon = Simd::fillLanesWith<float, Bits>(1e-6f);
	//				const IRealV negEpsilon = -epsilon;
	//
	//				// Cases are applied from the lowest to the highest priority.
	//
	//				// Both points inactive.
	//				const auto inactive = (b0 <= epsilon) & (b1 <= epsilon);
	//				x0 = Simd::blendv(x0, zero, inactive);
	//				x1 = Simd::blendv(x1, zero, inactive);
	//
	//				// Only point 0 active.
	//				const IRealV only0 = b0 / K00;
	//				const auto valid0 = (K00 > zero) & (only0 >= negEpsilon) & (Simd::mulSub(K01, only0, b1) >= negEpsilon);
	//				x0 = Simd::blendv(x0, Simd::max(only0, zero), valid0);
	//				x1 = Simd::blendv(x1, zero, valid0);
	//
	//				// Only point 1 active.
	//				const IRealV only1 = b1 / K11;
	//				const auto valid1 = (K11 > zero) & (only1 >= negEpsilon) & (Simd::mulSub(K01, only1, b0) >= negEpsilon);
	//				x0 = Simd::blendv(x0, zero, valid1);
	//				x1 = Simd::blendv(x1, Simd::max(only1, zero), valid1);
	//
	//				// Both points active.
	//				const IRealV det = Simd::mulSub(K00, K11, K01 * K01);
	//				const IRealV maxK = Simd::max(K00, K11);
	//				const IRealV invDet = Simd::fillLanesWith<float, Bits>(1.0f) / det;
	//				const IRealV both0 = Simd::mulSub(K11, b0, K01 * b1) * invDet;
	//				const IRealV both1 = Simd::mulSub(K00, b1, K01 * b0) * invDet;
	//				const auto validBoth =
	//					(maxK * maxK < Simd::fillLanesWith<float, Bits>(SimulationSettings::MAX_CONDITION_NUMBER) * det) &
	//					(both0 >= negEpsilon) & (both1 >= negEpsilon);
	//				x0 = Simd::blendv(x0, Simd::max(both0, zero), validBoth);
	//				x1 = Simd::blendv(x1, Simd::max(both1, zero), validBoth);
	//			}
	//
	//			const IRealV delta0 = x0 - a0;
	//			const IRealV delta1 = x1 - a1;
	//
	//			applyNormal(delta0 + delta1,
	//				delta0 * point0.rAn + delta1 * point1.rAn,
	//				delta0 * point0.rBn + delta1 * point1.rBn);
	//
	//			const IRealV jt0 = solveFriction(point0, x0);
	//			const IRealV jt1 = solveFriction(point1, x1);
	//			storeImpulses(0, x0, jt0);
	//			storeImpulses(1, x1, jt1);
	//		}
	//
	//		// Store results. Static bodies may be shared between lanes and are never written.
	//		const auto storeBodies = [&](const std::array<ObjectDenseIndex, LANES>& indices, const IRealV& invMass, const IRealV& vx, const IRealV& vy, const IRealV& w)
	//			{
	//				std::array<Vec2, LANES> linear;
	//				alignas(IRealV::bytes) float angular[LANES];
	//				storePairs([&](size_t k) { return &linear[k].x; }, vx, vy);
	//				Simd::store(angular, w);
	//
	//				const int dynamicMask = Simd::movemask(invMass > zero);
	//				for (size_t lane = 0; lane < LANES; lane++)
	//				{
	//					if (dynamicMask & (1 << lane))
	//					{
	//						velocityPtr[indices[lane]] = linear[lane];
	//						angularVelocityPtr[indices[lane]] = angular[lane];
	//					}
	//				}
	//			};
	//
	//		storeBodies(indicesA, invMassA, vAx, vAy, wA);
	//		storeBodies(indicesB, invMassB, vBx, vBy, wB);
	//	};
	//
	//	size_t current = 0;
	//
	//	// Bodies are unique only within each N-wide block of the pass, so batches must not straddle blocks.
	//	for (; current + N <= size; current += N)
	//	{
	//		size_t onePointCount = 0;
	//		size_t twoPointCount = 0;
	//
	//		for (size_t i = 0; i < N; i++)
	//		{
	//			const uint32_t contactCount = collisionDataPtr[begin + current + i].contactCount;
	//
	//			onePointCount += contactCount == 1;
	//			twoPointCount += contactCount == 2;
	//		}
	//
	//		if (onePointCount == N)
	//			solveBatch.template operator() < false > (begin + current);
	//		else if (twoPointCount == N)
	//			solveBatch.template operator() < true > (begin + current);
	//		else
	//			for (size_t i = 0; i < N; i++)
	//				solveSingle(begin + current + i);
	//	}
	//
	//	while (current < size)
	//		solveSingle(begin + current++);
	//}

	void CollisionSolver::solvePositionConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve collision position constraints", PS_AGONY2D::Profiling::Color::Indigo);

		const PositionHotData* ECSTASY_RESTRICT collisionDataPtr = positionHotContainer.data();

		Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();

		for (size_t c = pass.begin; c < pass.begin + pass.size; c++)
		{
			const auto& data = collisionDataPtr[c];
			const ObjectDenseIndex bodyIndexA = data.bodyA;
			const ObjectDenseIndex bodyIndexB = data.bodyB;

			const Vec2 comA = comPtr[bodyIndexA];
			const Vec2 comB = comPtr[bodyIndexB];

			// Penetration already resolved since measurement is the change of relative position along the normal.
			const Real currentPenetration = data.penetrationBase - glm::dot(comB - comA, data.normal);

			if (currentPenetration <= Real(0)) continue;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];

			const Real totalCorrection = currentPenetration / (invMassA + invMassB) * simulationSettings.positionCorrectionPercent;
			const Real correctionA = invMassA * totalCorrection;
			const Real correctionB = invMassB * totalCorrection;

			const Vec2 correctionAVec = data.normal * correctionA;
			const Vec2 correctionBVec = data.normal * correctionB;

			// Store results.
			if (invMassA > 0) [[likely]]
			{
				comPtr[bodyIndexA] -= correctionAVec;
			}
			if (invMassB > 0) [[likely]]
			{
				comPtr[bodyIndexB] += correctionBVec;
			}
		}
	}
}