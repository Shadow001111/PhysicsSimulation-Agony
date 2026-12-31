#include "Creation.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <unordered_map>

namespace Game
{
	namespace
	{
		constexpr Real BLOCK_MASS = Real(1);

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
				if (glm::dot(delta, delta) < MIN_CELL_DISTANCE * MIN_CELL_DISTANCE && part.cells.contains(cell))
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

	Vec3 Creation::getCenterOfMass(const Part& part)
	{
		Vec3 cellSum{ 0 };
		for (const glm::ivec3& cell : part.cells)
		{
			cellSum += toLocal(cell);
		}
		return cellSum / static_cast<Real>(part.cells.size());
	}

	Real Creation::getMotorSpeed(const Bearing& bearing) const
	{
		return driveInput * (bearing.isReversed ? -MOTOR_SPEED : MOTOR_SPEED);
	}

	Handle Creation::createPart(Simulation& simulation, const Pose& pose, bool isAnchored, std::span<const glm::ivec3> cells)
	{
		auto& objects = simulation.objects();

		Part part{ .isAnchored = isAnchored, .cells = CellSet(cells.begin(), cells.end()) };

		const auto body = objects.createBodyH({
			.position = pose.position,
			.velocity = pose.velocity,
			.rotation = pose.rotation,
			.angularVelocity = pose.angularVelocity,
			.mass = isAnchored ? Real(0) : BLOCK_MASS * static_cast<Real>(part.cells.size()),
			.centerOfMass = getCenterOfMass(part)
			});
		if (!body)
		{
			return Handle{};
		}

		part.body = *body;
		updateColliders(simulation, part);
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
					.materialIndex = materialIndex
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
		objects.setBodyMass(body, part->isAnchored ? Real(0) : BLOCK_MASS * static_cast<Real>(part->cells.size()));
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

		if (part->cells.erase(cell) == 0)
		{
			return;
		}

		std::erase_if(bearings, [&](Bearing& bearing)
			{
				const bool isHost = isSameBody(bearing.bodyA, body) && bearing.cellA == cell;
				const bool isRotor = isSameBody(bearing.bodyB, body) && bearing.cellA + bearing.direction == cell;
				if (!isHost && !isRotor)
				{
					return false;
				}
				destroyConstraints(simulation, bearing);
				return true;
			});

		if (part->cells.empty())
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
					if (unvisited.erase(neighbor) > 0)
					{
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

			Vec3 cellSum{ 0 };
			for (const glm::ivec3& cell : group)
			{
				cellSum += toLocal(cell);
			}
			const Vec3 velocity = getPointVelocity(*data, cellSum / static_cast<Real>(group.size()));

			const Pose pose{ data->position, data->rotation, velocity, data->angularVelocity };
			const Handle newBody = createPart(simulation, pose, false, group);

			const CellSet movedCells(group.begin(), group.end());
			part = findPart(body);
			for (const glm::ivec3& cell : group)
			{
				part->cells.erase(cell);
			}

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

	Blueprint Creation::capture(const Simulation& simulation) const
	{
		Blueprint blueprint;
		std::unordered_map<uint32_t, uint32_t> partIndices;

		for (const Part& part : parts)
		{
			const auto data = simulation.objects().getBodyDataH(part.body);
			if (!data)
			{
				continue;
			}

			BlueprintPart saved{ data->position, data->rotation, part.isAnchored, {} };
			saved.cells.assign(part.cells.begin(), part.cells.end());
			partIndices.emplace(part.body.slot, static_cast<uint32_t>(blueprint.parts.size()));
			blueprint.parts.push_back(std::move(saved));
		}

		for (const Bearing& bearing : bearings)
		{
			const auto partA = partIndices.find(bearing.bodyA.slot);
			const auto partB = partIndices.find(bearing.bodyB.slot);
			if (partA != partIndices.end() && partB != partIndices.end())
			{
				blueprint.bearings.push_back({
					partA->second, partB->second, bearing.cellA, bearing.direction, bearing.isMotor, bearing.isReversed
					});
			}
		}
		return blueprint;
	}

	void Creation::spawn(Simulation& simulation, const Blueprint& blueprint)
	{
		std::vector<Handle> bodies;
		bodies.reserve(blueprint.parts.size());
		for (const BlueprintPart& part : blueprint.parts)
		{
			const Pose pose{ .position = part.position, .rotation = part.rotation };
			bodies.push_back(createPart(simulation, pose, part.isAnchored, part.cells));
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