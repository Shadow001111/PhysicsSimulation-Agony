#pragma once

#include "Blueprint.h"

#include "PS_AGONY3D/Simulation.h"

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <unordered_set>
#include <vector>

namespace Game
{
	using PS_AGONY3D::Handle;
	using PS_AGONY3D::Simulation;

	struct BlockHit
	{
		Handle body;
		glm::ivec3 cell{ 0 };
		glm::ivec3 face{ 0 };
	};

	struct CellHash
	{
		size_t operator()(const glm::ivec3& cell) const noexcept
		{
			return (static_cast<size_t>(cell.x) * 73856093u)
				^ (static_cast<size_t>(cell.y) * 19349663u)
				^ (static_cast<size_t>(cell.z) * 83492791u);
		}
	};

	using CellSet = std::unordered_set<glm::ivec3, CellHash>;

	// Shapes of a blueprint in its own space, for ghosts.
	struct Preview
	{
		struct Box
		{
			Vec3 position{ 0 };
			Quat rotation{ 1, 0, 0, 0 };
			Vec3 size{ BLOCK_SIZE };
		};

		struct Wheel
		{
			Vec3 position{ 0 };
			Quat rotation{ 1, 0, 0, 0 };
			int axis = 2;
		};

		std::vector<Box> boxes;
		std::vector<Wheel> wheels;
	};

	Preview makePreview(const Blueprint& blueprint);

	// Everything built in the world. Every part is one rigid body of cubes and wheels.
	// Parts are connected only by bearings.
	class Creation
	{
	public:
		std::optional<BlockHit> findBlock(const Simulation& simulation, Handle body, const Vec3& point, const Vec3& normal) const;
		bool isSpaceFree(const Simulation& simulation, const Vec3& center) const;
		// Movable bodies connected to this one through bearings, itself included.
		std::vector<Handle> getCreationBodies(Handle body) const;

		// False for the rim of a wheel.
		bool canAttach(const BlockHit& hit) const;
		// Axis of the bearing, if the body is a lone cube on one.
		std::optional<int> getRotorAxis(Handle body) const;

		void setMaterials(const std::array<PS_AGONY3D::MaterialIndex, BLOCK_TYPE_COUNT>& indices) { materialIndices = indices; }

		void addPart(Simulation& simulation, const Vec3& position);
		void addBlock(Simulation& simulation, Handle body, const glm::ivec3& cell);
		void addWheel(Simulation& simulation, Handle body, const glm::ivec3& center, int axis);
		void replaceWithWheel(Simulation& simulation, Handle body, int axis);
		void addWheelPart(Simulation& simulation, const Vec3& position, int axis);
		void addBearing(Simulation& simulation, const BlockHit& hit, bool isMotor);
		void removeBlock(Simulation& simulation, Handle body, const glm::ivec3& cell);

		void toggleAnchor(Simulation& simulation, Handle body);
		void reverseMotors(Simulation& simulation, Handle body);
		void drive(Simulation& simulation, Real input);

		void clear(Simulation& simulation);
		bool canSpawn(const Simulation& simulation, const Blueprint& blueprint, const Vec3& position, const Quat& rotation) const;
		void spawn(Simulation& simulation, const Blueprint& blueprint, const Vec3& position, const Quat& rotation);

	private:
		struct BoxCollider
		{
			glm::ivec3 minimum{ 0 };
			glm::ivec3 size{ 1 };
			Handle handle;
		};

		struct Wheel
		{
			glm::ivec3 center{ 0 };
			int axis = 2;
			std::vector<Handle> colliders;
		};

		struct Part
		{
			Handle body;
			bool isAnchored = false;
			// Cube cells. Wheels are kept separately.
			CellSet cells;
			std::vector<Wheel> wheels;
			// Sorted like the merged boxes they come from.
			std::vector<BoxCollider> colliders;
		};

		struct Bearing
		{
			Handle bodyA;
			Handle bodyB;
			glm::ivec3 cellA{ 0 };
			glm::ivec3 direction{ 0, 1, 0 };
			bool isMotor = false;
			bool isReversed = false;
			std::optional<Handle> joint;
			std::optional<Handle> motor;
		};

		struct Pose
		{
			Vec3 position{ 0 };
			Quat rotation{ 1, 0, 0, 0 };
			Vec3 velocity{ 0 };
			Vec3 angularVelocity{ 0 };
		};

		std::vector<Part> parts;
		std::vector<Bearing> bearings;
		Real driveInput = 0;
		std::array<PS_AGONY3D::MaterialIndex, BLOCK_TYPE_COUNT> materialIndices{};

		Part* findPart(Handle body);
		const Part* findPart(Handle body) const;

		static const Wheel* findWheel(const Part& part, const glm::ivec3& cell);
		static bool isOccupied(const Part& part, const glm::ivec3& cell);
		static bool isLinked(const Part& part, const glm::ivec3& from, const glm::ivec3& step);
		static Real getMass(const Part& part);
		static Vec3 getCenterOfMass(const Part& part);
		Real getMotorSpeed(const Bearing& bearing) const;

		Handle createPart(Simulation& simulation, const Pose& pose, bool isAnchored,
			std::span<const glm::ivec3> cells, std::span<const BlueprintWheel> wheels = {});
		void createWheelCollider(Simulation& simulation, Handle body, Wheel& wheel);
		void destroyWheel(Simulation& simulation, const Wheel& wheel);
		void updateColliders(Simulation& simulation, Part& part);
		void refreshPart(Simulation& simulation, Handle body);
		void createConstraints(Simulation& simulation, Bearing& bearing);
		void destroyConstraints(Simulation& simulation, Bearing& bearing);
		void splitPart(Simulation& simulation, Handle body);
	};
}