#pragma once

#include <cstddef>

namespace omo::rt {

class Plan;

// Timed demonstration using synthetic feedback and in-memory writes only.
int bench(Plan& plan, std::size_t commands, double command_hz);

}  // namespace omo::rt
