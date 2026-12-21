#pragma once
#include <cstddef>

namespace minimal_vehicle::native {
// One v4 observation can use the existing whole native outbox. V1-V3
// retain their original one-record bound and historical CDR semantics.
inline constexpr std::size_t observation_limit=16u<<20;
inline constexpr std::size_t legacy_limit=1u<<20; //Compatible v1-v3
}
