#pragma once
#include "ObjectAPI.h"
#include "ConstraintAPI.h"
#include "QueryAPI.h"
#include "UpdaterAPI.h"
#include "Common/SimulationAPIs/MaterialAPI.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	// Non-owning bundle of the public sub-APIs.
	struct SimulationAPIs
	{
		ObjectAPI& objects;
		ConstraintAPI& constraints;
		QueryAPI& queries;
		UpdaterAPI& updaters;
		MaterialAPI& materials;

		SimulationAPIs(
			ObjectAPI& objects,
			ConstraintAPI& constraints,
			QueryAPI& queries,
			UpdaterAPI& updaters,
			MaterialAPI& materials
		) noexcept :
			objects(objects),
			constraints(constraints),
			queries(queries),
			updaters(updaters),
			materials(materials)
		{
		}
	};

	// Read-only / const-facade bundle for code that should only inspect state and query.
	struct ConstSimulationAPIs
	{
		const ObjectAPI& objects;
		const ConstraintAPI& constraints;
		const QueryAPI& queries;
		const UpdaterAPI& updaters;
		const MaterialAPI& materials;

		ConstSimulationAPIs(
			const ObjectAPI& objects,
			const ConstraintAPI& constraints,
			const QueryAPI& queries,
			const UpdaterAPI& updaters,
			const MaterialAPI& materials
		) noexcept :
			objects(objects),
			constraints(constraints),
			queries(queries),
			updaters(updaters),
			materials(materials)
		{
		}

		ConstSimulationAPIs(const SimulationAPIs& apis) noexcept :
			objects(apis.objects),
			constraints(apis.constraints),
			queries(apis.queries),
			updaters(apis.updaters),
			materials(apis.materials)
		{
		}
	};
}