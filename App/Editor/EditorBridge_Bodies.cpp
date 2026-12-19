#include "EditorBridge.h"

namespace PS_AGONY_EDITOR::Bridge
{
	bool isBodyValid(Simulation& sim, Handle body)
	{
		return sim.objects().isBodyValid(body);
	}

	std::optional<BodyInfo> getBodyInfo(Simulation& sim, Handle body)
	{
		const auto data = sim.objects().getBodyDataH(body);
		if (!data) return std::nullopt;

		BodyInfo info;
		info.position = data->position;
		info.rotation = data->rotation;
		info.velocity = data->velocity;
		info.angularVelocity = data->angularVelocity;
		info.mass = data->mass;
		info.inertia = data->inertia;
		info.localCenterOfMass = data->localCenterOfMass;
		info.isStatic = data->invMass == 0;
		return info;
	}

	std::optional<BodyFrame> getBodyFrame(Simulation& sim, Handle body)
	{
		ObjectAPI& objects = sim.objects();
		const ObjectDenseIndex index = objects.getBodyIndex(body);
		if (index == Handle::NULL_DENSE_INDEX) return std::nullopt;

		const BodySoAViewer bodies = objects.getBodies();
		BodyFrame frame;
		frame.center = bodies.com[index];
		frame.rotationCos = bodies.rotationCos[index];
		frame.rotationSin = bodies.rotationSin[index];
		frame.localCenterOfMass = bodies.localCenterOfMass[index];
		frame.isStatic = bodies.invMass[index] == 0;
		return frame;
	}

	void setBodyPosition(Simulation& sim, Handle body, Vec2 position)
	{
		sim.objects().setBodyPosition(body, position);
	}

	void setBodyRotation(Simulation& sim, Handle body, Real rotation)
	{
		sim.objects().setBodyRotation(body, rotation);
	}

	void setBodyVelocity(Simulation& sim, Handle body, Vec2 velocity)
	{
		sim.objects().setBodyVelocity(body, velocity);
	}

	void setBodyAngularVelocity(Simulation& sim, Handle body, Real angularVelocity)
	{
		sim.objects().setBodyAngularVelocity(body, angularVelocity);
	}

	void setBodyMass(Simulation& sim, Handle body, Real mass)
	{
		sim.objects().setBodyMass(body, mass);
	}

	void setBodyInertia(Simulation& sim, Handle body, Real inertia)
	{
		sim.objects().setBodyInertia(body, inertia);
	}

	void setBodyMassFromDensity(Simulation& sim, Handle body, Real density)
	{
		sim.objects().setBodyMassFromDensity(body, density);
	}

	void setBodyLocalCenterOfMass(Simulation& sim, Handle body, Vec2 localCenterOfMass)
	{
		sim.objects().setBodyLocalCenterOfMass(body, localCenterOfMass);
	}

	void recomputeBodyInertia(Simulation& sim, Handle body)
	{
		sim.objects().recomputeBodyInertia(body);
	}

	void destroyBody(Simulation& sim, Handle body)
	{
		sim.objects().destroyBody(body);
	}

	std::optional<Handle> createCircle(Simulation& sim, const CreateParams::Circle& params)
	{
		return sim.objects().createCircleH(params);
	}

	std::optional<Handle> createBox(Simulation& sim, const CreateParams::Box& params)
	{
		return sim.objects().createBoxH(params);
	}

	std::optional<Handle> createCapsule(Simulation& sim, const CreateParams::Capsule& params)
	{
		return sim.objects().createCapsuleH(params);
	}

	std::optional<Handle> createPolygon(Simulation& sim, const CreateParams::Polygon& params)
	{
		return sim.objects().createPolygonH(params);
	}
}
