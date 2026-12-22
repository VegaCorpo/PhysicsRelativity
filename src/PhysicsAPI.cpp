#include "PhysicsAPI.hpp"
#include <types/ModuleInfo.hpp>
#include <utility>
#include "forces/NewtonianField.hpp"
#include "forces/PostNewtonianField.hpp"
#include "integration/AdaptiveIntegrator.hpp"
#include "RelativityPhysics.hpp"

extern "C" {
    std::unique_ptr<common::IPhysicsEngine> get_engine()
    {
        auto newtonianField = std::make_unique<physics::forces::NewtonianField>();

        return std::make_unique<physics::RelativityPhysics>(
            std::make_unique<physics::forces::PostNewtonianField>(std::move(newtonianField)),
            std::make_unique<physics::integration::AdaptiveIntegrator>());
    }

    common::ModuleInfo get_module_info()
    {
        return {
            .name = ORBITAL_MODULE_NAME,
            .version = ORBITAL_MODULE_VERSION,
            .type = common::ModuleType::PHYSICS,
        };
    }
}
