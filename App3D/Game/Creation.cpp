#include "Creation.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <tuple>
#include <unordered_map>

namespace Game
{
	namespace
	{
		constexpr Real MOTOR_SPEED = Real(8);
		constexpr Real MOTOR_MAX_TORQUE = Real(200);
		constexpr Real JOINT_STIFFNESS = Real(1e6);
		constexpr Real JOINT_DAMPING = Real(1e3);

		constexpr glm::ivec3 NEIGHBORS[] = {
			{ 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
		};

		struct CellBox
		{
			glm::ivec3 minimum{ 0 };
			glm::ivec3 size{ 1 };
		};

		bool isSameBody(Handle first, Handle second) noexcept
		{
			return first.slot == second.slot;
		}

		Vec3 toLocal(const glm::ivec3& cell) noexcept
		{
			return Vec3(cell) * BLOCK_SIZE;
		}

		Vec3 getPointVelocity(const auto& bodyData, const Vec3& localPoint) noexcept
		{
			const Vec3 worldPoint = bodyData.position + bodyData.rotation * localPoint;
			return bodyData.velocity + glm::cross(bodyData.angularVelocity, worldPoint - bodyData.worldCenter);
		}

		glm::ivec3 toDominantAxis(const Vec3& vector) noexcept
		{
			const Vec3 magnitude = glm::abs(vector);
			const int axis = magnitude.x > magnitude.y
				? (magnitude.x > magnitude.z ? 0 : 2)
				: (magnitude.y > magnitude.z ? 1 : 2);

			glm::ivec3 result{ 0 };
			result[axis] = vector[axis] < 0 ? -1 : 1;
			return result;
		}

		bool isBefore(const glm::ivec3& first, const glm::ivec3& second) noexcept
		{
			return std::tie(first.z, first.y, first.x) < std::tie(second.z, second.y, second.x);
		}

		// True if the whole layer past the box along the axis is available.
		bool canGrow(const CellSet& cells, const CellBox& box, int axis)
		{
			glm::ivec3 origin = box.minimum;
			origin[axis] += box.size[axis];
			glm::ivec3 extent = box.size;
			extent[axis] = 1;

			for (int z = 0; z < extent.z; z++)
			{
				for (int y = 0; y < extent.y; y++)
				{
					for (int x = 0; x < extent.x; x++)
					{
						if (!cells.contains(origin + glm::ivec3(x, y, z)))
						{
							return false;
						}
					}
				}
			}
			return true;
		}

		// Greedy merge along x, then y, then z. Boxes come out sorted by their minimum.
		std::vector<CellBox> mergeCells(const CellSet& cells)
		{
			std::vector<glm::ivec3> sorted(cells.begin(), cells.end());
			std::sort(sorted.begin(), sorted.end(), isBefore);

			CellSet remaining = cells;
			std::vector<CellBox> boxes;
			for (const glm::ivec3& cell : sorted)
			{
				if (!remaining.contains(cell))
				{
					continue;
				}

				CellBox box{ cell };
				for (int axis = 0; axis < 3; axis++)
				{
					while (canGrow(remaining, box, axis))
					{
						box.size[axis]++;
					}
				}

				for (int z = 0; z < box.size.z; z++)
				{
					for (int y = 0; y < box.size.y; y++)
					{
						for (int x = 0; x < box.size.x; x++)
						{
							remaining.erase(cell + glm::ivec3(x, y, z));
						}
					}
				}
				boxes.push_back(box);
			}
			return boxes;
		}
	}

	Preview makePreview(const Blueprint& blueprint)
	{
		Preview preview;
		for (const BlueprintPart& part : blueprint.parts)
		{
			for (const CellBox& box : mergeCells(CellSet(part.cells.begin(), part.cells.end())))
			{
				const Vec3 center = (Vec3(box.minimum) + Vec3(box.size - 1) * Real(0.5)) * BLOCK_SIZE;
				preview.boxes.push_back({ part.position + part.rotation * center, part.rotation, Vec3(box.size) * BLOCK_SIZE });
			}
			for (const BlueprintWheel& wheel : part.wheels)
			{
				preview.wheels.push_back({ part.position + part.rotation * toLocal(wheel.center), part.rotation, wheel.axis });
			}
		}
		return preview;
	}

	Creation::Part* Creation::findPart(Handle body)
	{
		for (Part& part : parts)
		{
			if (isSameBody(part.body, body))
			{
				return &part;
			}
		}
		return nullptr;
	}

	const Creation::Part* Creation::findPart(Handle body) const
	{
		return const_cast<Creation*>(this)->findPart(body);
	}

	std::optional<BlockHit> Creation::findBlock(const Simulation& simulation, Handle body, const Vec3& point, const Vec3& normal) const
	{
		const auto data = simulation.objects().getBodyDataH(body);
		if (!findPart(body) || !data)
		{
			return std::nullopt;
		}

		const Quat toBody = glm::conjugate(data->rotation);
		const glm::ivec3 face = toDominantAxis(toBody * normal);
		const Vec3 inside = toBody * (point - data->position) - Vec3(face) * (BLOCK_SIZE * Real(0.25));

		return BlockHit{ body, glm::ivec3(glm::round(inside / BLOCK_SIZE)), face };
	}

	bool Creation::isSpaceFree(const Simulation& simulation, const Vec3& center) const
	{
		constexpr Real MIN_CELL_DISTANCE = Real(0.8);

		for (const Part& part : parts)
		{
			const auto data = simulation.objects().getBodyDataH(part.body);
			if (!data)
			{
				continue;
			}

			const Vec3 gridPoint = glm::conjugate(data->rotation) * (center - data->position) / BLOCK_SIZE;
			const glm::ivec3 base = glm::ivec3(glm::floor(gridPoint));
			for (int corner = 0; corner < 8; corner++)
			{
				const glm::ivec3 cell = base + glm::ivec3(corner & 1, (corner >> 1) & 1, corner >> 2);
				const Vec3 delta = gridPoint - Vec3(cell);
				if (glm::dot(delta, delta) < MIN_CELL_DISTANCE * MIN_CELL_DISTANCE && isOccupied(part, cell))
				{
					return false;
				}
			}
		}
		return true;
	}

	std::vector<Handle> Creation::getCreationBodies(Handle body) const
	{
		std::vector<Handle> bodies{ body };
		for (size_t next = 0; next < bodies.size(); next++)
		{
			const Handle current = bodies[next];
			for (const Bearing& bearing : bearings)
			{
				const bool isHost = isSameBody(bearing.bodyA, current);
				if (!isHost && !isSameBody(bearing.bodyB, current))
				{
					continue;
				}
				const Handle other = isHost ? bearing.bodyB : bearing.bodyA;
				if (std::none_of(bodies.begin(), bodies.end(), [other](Handle known) { return isSameBody(known, other); }))
				{
					bodies.push_back(other);
				}
			}
		}

		std::erase_if(bodies, [this](Handle candidate)
			{
				const Part* const part = findPart(candidate);
				return !part || part->isAnchored;
			});
		return bodies;
	}

	const Creation::Wheel* Creation::findWheel(const Part& part, const glm::ivec3& cell)
	{
		for (const Wheel& wheel : part.wheels)
		{
			const glm::ivec3 offset = cell - wheel.center;
			if (offset[wheel.axis] == 0 && std::abs(offset.x) <= 1 && std::abs(offset.y) <= 1 && std::abs(offset.z) <= 1)
			{
				return &wheel;
			}
		}
		return nullptr;
	}

	bool Creation::isOccupied(const Part& part, const glm::ivec3& cell)
	{
		return part.cells.contains(cell) || findWheel(part, cell);
	}

	// Wheels hold on to other blocks only with their flat sides.
	bool Creation::isLinked(const Part& part, const glm::ivec3& from, const glm::ivec3& step)
	{
		const Wheel* const first = findWheel(part, from);
		const Wheel* const second = findWheel(part, from + step);
		if (first == second)
		{
			return true;
		}
		return (!first || step[first->axis] != 0) && (!second || step[second->axis] != 0);
	}

	bool Creation::canAttach(const BlockHit& hit) const
	{
		const Part* const part = findPart(hit.body);
		const Wheel* const wheel = part ? findWheel(*part, hit.cell) : nullptr;
		return part && (!wheel || hit.face[wheel->axis] != 0);
	}

	std::optional<int> Creation::getRotorAxis(Handle body) const
	{
		const Part* const part = findPart(body);
		if (!part || part->cells.size() != 1 || !part->wheels.empty())
		{
			return std::nullopt;
		}

		std::optional<int> axis;
		for (const Bearing& bearing : bearings)
		{
			if (isSameBody(bearing.bodyA, body))
			{
				return std::nullopt;
			}
			if (isSameBody(bearing.bodyB, body))
			{
				axis = bearing.direction.x != 0 ? 0 : (bearing.direction.y != 0 ? 1 : 2);
			}
		}
		return axis;
	}

	Real Creation::getMass(const Part& part)
	{
		return getDefinition(BlockType::Cube).mass * static_cast<Real>(part.cells.size())
			+ getDefinition(BlockType::Wheel).mass * static_cast<Real>(part.wheels.size());
	}

	Vec3 Creation::getCenterOfMass(const Part& part)
	{
		Vec3 cellSum{ 0 };
		for (const glm::ivec3& cell : part.cells)
		{
			cellSum += toLocal(cell);
		}
		Vec3 weightedSum = cellSum * getDefinition(BlockType::Cube).mass;
		for (const Wheel& wheel : part.wheels)
		{
			weightedSum += toLocal(wheel.center) * getDefinition(BlockType::Wheel).mass;
		}
		return weightedSum / getMass(part);
	}

	Real Creation::getMotorSpeed(const Bearing& bearing) const
	{
		return driveInput * (bearing.isReversed ? -MOTOR_SPEED : MOTOR_SPEED);
	}

	Handle Creation::createPart(Simulation& simulation, const Pose& pose, bool isAnchored,
		std::span<const glm::ivec3> cells, std::span<const BlueprintWheel> wheels)
	{
		auto& objects = simulation.objects();

		Part part{ .isAnchored = isAnchored, .cells = CellSet(cells.begin(), cells.end()) };
		for (const BlueprintWheel& wheel : wheels)
		{
			part.wheels.push_back({ wheel.center, wheel.axis });
		}

		const auto body = objects.createBodyH({
			.position = pose.position,
			.velocity = pose.velocity,
			.rotation = pose.rotation,
			.angularVelocity = pose.angularVelocity,
			.mass = isAnchored ? Real(0) : getMass(part),
			.centerOfMass = getCenterOfMass(part)
			});
		if (!body)
		{
			return Handle{};
		}

		part.body = *body;
		updateColliders(simulation, part);
		for (Wheel& wheel : part.wheels)
		{
			createWheelCollider(simulation, part.body, wheel);
		}
		objects.recomputeBodyInertia(*body);

		parts.push_back(std::move(part));
		return *body;
	}

	// Unchanged boxes keep their colliders, so their contacts stay warm started.
	void Creation::updateColliders(Simulation& simulation, Part& part)
	{
		auto& objects = simulation.objects();
		const std::vector<CellBox> boxes = mergeCells(part.cells);

		std::vector<BoxCollider> colliders;
		colliders.reserve(boxes.size());

		auto previous = part.colliders.begin();
		for (const CellBox& box : boxes)
		{
			while (previous != part.colliders.end() && isBefore(previous->minimum, box.minimum))
			{
				objects.destroyCollider((previous++)->handle);
			}

			if (previous != part.colliders.end() && previous->minimum == box.minimum)
			{
				if (previous->size == box.size)
				{
					colliders.push_back(*previous++);
					continue;
				}
				objects.destroyCollider((previous++)->handle);
			}

			const auto collider = objects.createBoxColliderH({
				.base = {
					.bodyHandle = part.body,
					.localOffset = (Vec3(box.minimum) + Vec3(box.size - 1) * Real(0.5)) * BLOCK_SIZE,
					.materialIndex = materialIndices[static_cast<size_t>(BlockType::Cube)]
				},
				.size = Vec3(box.size) * BLOCK_SIZE
				});
			if (collider)
			{
				colliders.push_back({ box.minimum, box.size, *collider });
			}
		}

		while (previous != part.colliders.end())
		{
			objects.destroyCollider((previous++)->handle);
		}
		part.colliders = std::move(colliders);
	}

	void Creation::createWheelCollider(Simulation& simulation, Handle body, Wheel& wheel)
	{
		auto colliders = simulation.objects().createPolyhedronCollider({
			.base = {
				.bodyHandle = body,
				.localOffset = toLocal(wheel.center),
				.materialIndex = materialIndices[static_cast<size_t>(BlockType::Wheel)]
			},
			.localVertices = getWheelVertices(wheel.axis)
			});
		if (colliders)
		{
			wheel.colliders = std::move(*colliders);
		}
	}

	void Creation::destroyWheel(Simulation& simulation, const Wheel& wheel)
	{
		for (const Handle collider : wheel.colliders)
		{
			simulation.objects().destroyCollider(collider);
		}
	}

	// Updates colliders, mass properties and joint anchors after blocks change.
	void Creation::refreshPart(Simulation& simulation, Handle body)
	{
		Part* const part = findPart(body);
		if (!part)
		{
			return;
		}
		updateColliders(simulation, *part);

		auto& objects = simulation.objects();
		auto& constraints = simulation.constraints();

		const Vec3 centerOfMass = getCenterOfMass(*part);
		objects.setBodyLocalCenterOfMass(body, centerOfMass);
		objects.setBodyMass(body, part->isAnchored ? Real(0) : getMass(*part));
		objects.recomputeBodyInertia(body);

		for (const Bearing& bearing : bearings)
		{
			if (!bearing.joint)
			{
				continue;
			}
			const Vec3 pivot = (Vec3(bearing.cellA) + Vec3(bearing.direction) * Real(0.5)) * BLOCK_SIZE;
			if (isSameBody(bearing.bodyA, body))
			{
				constraints.setRevoluteJointLocalAnchorA(*bearing.joint, pivot - centerOfMass);
			}
			if (isSameBody(bearing.bodyB, body))
			{
				constraints.setRevoluteJointLocalAnchorB(*bearing.joint, pivot - centerOfMass);
			}
		}
	}

	void Creation::createConstraints(Simulation& simulation, Bearing& bearing)
	{
		const Part* const partA = findPart(bearing.bodyA);
		const Part* const partB = findPart(bearing.bodyB);
		if (!partA || !partB)
		{
			return;
		}
		auto& constraints = simulation.constraints();

		const Vec3 pivot = (Vec3(bearing.cellA) + Vec3(bearing.direction) * Real(0.5)) * BLOCK_SIZE;
		bearing.joint = constraints.createRevoluteJoint({
			.bodyHandleA = bearing.bodyA,
			.bodyHandleB = bearing.bodyB,
			.localAnchorA = pivot - getCenterOfMass(*partA),
			.localAnchorB = pivot - getCenterOfMass(*partB),
			.localAxisA = Vec3(bearing.direction),
			.stiffness = JOINT_STIFFNESS,
			.damping = JOINT_DAMPING
			});

		if (bearing.isMotor)
		{
			bearing.motor = constraints.createMotor({
				.bodyHandleA = bearing.bodyA,
				.bodyHandleB = bearing.bodyB,
				.localAxisA = Vec3(bearing.direction),
				.targetSpeed = getMotorSpeed(bearing),
				.maxTorque = MOTOR_MAX_TORQUE
				});
		}
	}

	void Creation::destroyConstraints(Simulation& simulation, Bearing& bearing)
	{
		if (bearing.joint)
		{
			simulation.constraints().destroyRevoluteJoint(*bearing.joint);
			bearing.joint.reset();
		}
		if (bearing.motor)
		{
			simulation.constraints().destroyMotor(*bearing.motor);
			bearing.motor.reset();
		}
	}

	void Creation::addPart(Simulation& simulation, const Vec3& position)
	{
		const glm::ivec3 cell{ 0 };
		createPart(simulation, { .position = position }, false, { &cell, 1 });
	}

	void Creation::addBlock(Simulation& simulation, Handle body, const glm::ivec3& cell)
	{
		Part* const part = findPart(body);
		if (!part)
		{
			return;
		}

		part->cells.insert(cell);
		refreshPart(simulation, body);
	}

	void Creation::addWheel(Simulation& simulation, Handle body, const glm::ivec3& center, int axis)
	{
		if (Part* const part = findPart(body))
		{
			createWheelCollider(simulation, body, part->wheels.emplace_back(center, axis));
			refreshPart(simulation, body);
		}
	}

	void Creation::replaceWithWheel(Simulation& simulation, Handle body, int axis)
	{
		Part* const part = findPart(body);
		if (!part || part->cells.empty())
		{
			return;
		}
		const glm::ivec3 center = *part->cells.begin();
		part->cells.clear();
		addWheel(simulation, body, center, axis);
	}

	void Creation::addWheelPart(Simulation& simulation, const Vec3& position, int axis)
	{
		const BlueprintWheel wheel{ glm::ivec3(0), axis };
		createPart(simulation, { .position = position }, false, {}, { &wheel, 1 });
	}

	void Creation::addBearing(Simulation& simulation, const BlockHit& hit, bool isMotor)
	{
		const Part* const part = findPart(hit.body);
		const auto data = simulation.objects().getBodyDataH(hit.body);
		if (!part || !data)
		{
			return;
		}

		const glm::ivec3 cell = hit.cell + hit.face;
		const Vec3 velocity = getPointVelocity(*data, toLocal(cell));
		const Pose pose{ data->position, data->rotation, velocity, data->angularVelocity };
		const Handle rotor = createPart(simulation, pose, false, { &cell, 1 });

		Bearing bearing{ .bodyA = hit.body, .bodyB = rotor, .cellA = hit.cell, .direction = hit.face, .isMotor = isMotor };
		bearings.push_back(bearing);
		createConstraints(simulation, bearings.back());
	}

	void Creation::removeBlock(Simulation& simulation, Handle body, const glm::ivec3& cell)
	{
		Part* const part = findPart(body);
		if (!part)
		{
			return;
		}

		if (const Wheel* const wheel = findWheel(*part, cell))
		{
			destroyWheel(simulation, *wheel);
			part->wheels.erase(part->wheels.begin() + (wheel - part->wheels.data()));
		}
		else if (part->cells.erase(cell) == 0)
		{
			return;
		}

		std::erase_if(bearings, [&](Bearing& bearing)
			{
				const bool isHost = isSameBody(bearing.bodyA, body) && !isOccupied(*part, bearing.cellA);
				const bool isRotor = isSameBody(bearing.bodyB, body) && !isOccupied(*part, bearing.cellA + bearing.direction);
				if (!isHost && !isRotor)
				{
					return false;
				}
				destroyConstraints(simulation, bearing);
				return true;
			});

		if (part->cells.empty() && part->wheels.empty())
		{
			std::erase_if(bearings, [&](Bearing& bearing)
				{
					if (!isSameBody(bearing.bodyA, body) && !isSameBody(bearing.bodyB, body))
					{
						return false;
					}
					destroyConstraints(simulation, bearing);
					return true;
				});
			simulation.objects().destroyBody(body);
			std::erase_if(parts, [body](const Part& candidate) { return isSameBody(candidate.body, body); });
		}
		else
		{
			splitPart(simulation, body);
		}
	}

	// Moves every disconnected group of blocks, except the largest one, to a new part.
	void Creation::splitPart(Simulation& simulation, Handle body)
	{
		Part* part = findPart(body);
		const auto data = simulation.objects().getBodyDataH(body);
		if (!part || !data)
		{
			return;
		}

		CellSet unvisited = part->cells;
		for (const Wheel& wheel : part->wheels)
		{
			for (int index = 0; index < WHEEL_CELL_COUNT; index++)
			{
				unvisited.insert(getWheelCell(wheel.center, wheel.axis, index));
			}
		}

		std::vector<std::vector<glm::ivec3>> groups;
		while (!unvisited.empty())
		{
			std::vector<glm::ivec3> group{ *unvisited.begin() };
			unvisited.erase(unvisited.begin());
			for (size_t next = 0; next < group.size(); next++)
			{
				for (const glm::ivec3& step : NEIGHBORS)
				{
					const glm::ivec3 neighbor = group[next] + step;
					if (unvisited.contains(neighbor) && isLinked(*part, group[next], step))
					{
						unvisited.erase(neighbor);
						group.push_back(neighbor);
					}
				}
			}
			groups.push_back(std::move(group));
		}

		const auto largest = std::max_element(groups.begin(), groups.end(),
			[](const auto& first, const auto& second) { return first.size() < second.size(); });
		std::iter_swap(groups.begin(), largest);

		for (size_t groupIndex = 1; groupIndex < groups.size(); groupIndex++)
		{
			const std::vector<glm::ivec3>& group = groups[groupIndex];

			const CellSet movedCells(group.begin(), group.end());
			Part moved;
			std::vector<BlueprintWheel> movedWheels;
			part = findPart(body);
			for (const Wheel& wheel : part->wheels)
			{
				if (movedCells.contains(wheel.center))
				{
					moved.wheels.push_back(wheel);
					movedWheels.push_back({ wheel.center, wheel.axis });
				}
			}
			for (const glm::ivec3& cell : group)
			{
				if (part->cells.contains(cell))
				{
					moved.cells.insert(cell);
				}
			}

			const std::vector<glm::ivec3> cubes(moved.cells.begin(), moved.cells.end());
			const Vec3 velocity = getPointVelocity(*data, getCenterOfMass(moved));
			const Pose pose{ data->position, data->rotation, velocity, data->angularVelocity };
			const Handle newBody = createPart(simulation, pose, false, cubes, movedWheels);

			part = findPart(body);
			for (const glm::ivec3& cell : cubes)
			{
				part->cells.erase(cell);
			}
			std::erase_if(part->wheels, [&](const Wheel& wheel)
				{
					if (!movedCells.contains(wheel.center))
					{
						return false;
					}
					destroyWheel(simulation, wheel);
					return true;
				});

			for (Bearing& bearing : bearings)
			{
				const bool isHost = isSameBody(bearing.bodyA, body) && movedCells.contains(bearing.cellA);
				const bool isRotor = isSameBody(bearing.bodyB, body) && movedCells.contains(bearing.cellA + bearing.direction);
				if (isHost || isRotor)
				{
					destroyConstraints(simulation, bearing);
					(isHost ? bearing.bodyA : bearing.bodyB) = newBody;
				}
			}
		}

		for (Bearing& bearing : bearings)
		{
			if (!bearing.joint)
			{
				createConstraints(simulation, bearing);
			}
		}

		refreshPart(simulation, body);
	}

	void Creation::toggleAnchor(Simulation& simulation, Handle body)
	{
		if (Part* const part = findPart(body))
		{
			part->isAnchored = !part->isAnchored;
			refreshPart(simulation, body);
		}
	}

	void Creation::reverseMotors(Simulation& simulation, Handle body)
	{
		for (Bearing& bearing : bearings)
		{
			if (bearing.motor && isSameBody(bearing.bodyB, body))
			{
				bearing.isReversed = !bearing.isReversed;
				simulation.constraints().setMotorTargetSpeed(*bearing.motor, getMotorSpeed(bearing));
			}
		}
	}

	void Creation::drive(Simulation& simulation, Real input)
	{
		if (driveInput == input)
		{
			return;
		}
		driveInput = input;

		for (const Bearing& bearing : bearings)
		{
			if (bearing.motor)
			{
				simulation.constraints().setMotorTargetSpeed(*bearing.motor, getMotorSpeed(bearing));
			}
		}
	}

	void Creation::clear(Simulation& simulation)
	{
		// Destroying a body destroys its colliders and constraints.
		for (const Part& part : parts)
		{
			simulation.objects().destroyBody(part.body);
		}
		parts.clear();
		bearings.clear();
	}

	bool Creation::canSpawn(const Simulation& simulation, const Blueprint& blueprint, const Vec3& position, const Quat& rotation) const
	{
		for (const BlueprintPart& part : blueprint.parts)
		{
			const auto isFree = [&](const glm::ivec3& cell)
				{
					const Vec3 center = position + rotation * (part.position + part.rotation * toLocal(cell));
					return center.y >= BLOCK_SIZE * Real(0.25) && isSpaceFree(simulation, center);
				};
			if (!std::all_of(part.cells.begin(), part.cells.end(), isFree))
			{
				return false;
			}
			for (const BlueprintWheel& wheel : part.wheels)
			{
				for (int index = 0; index < WHEEL_CELL_COUNT; index++)
				{
					if (!isFree(getWheelCell(wheel.center, wheel.axis, index)))
					{
						return false;
					}
				}
			}
		}
		return true;
	}

	void Creation::spawn(Simulation& simulation, const Blueprint& blueprint, const Vec3& position, const Quat& rotation)
	{
		std::vector<Handle> bodies;
		bodies.reserve(blueprint.parts.size());
		for (const BlueprintPart& part : blueprint.parts)
		{
			const Pose pose{ .position = position + rotation * part.position, .rotation = rotation * part.rotation };
			bodies.push_back(createPart(simulation, pose, part.isAnchored, part.cells, part.wheels));
		}

		for (const BlueprintBearing& saved : blueprint.bearings)
		{
			bearings.push_back({
				.bodyA = bodies[saved.partA],
				.bodyB = bodies[saved.partB],
				.cellA = saved.cellA,
				.direction = saved.direction,
				.isMotor = saved.isMotor,
				.isReversed = saved.isReversed
				});
			createConstraints(simulation, bearings.back());
		}
	}
}