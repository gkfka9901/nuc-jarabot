//
// Created by wavem on 25. 5. 26.
//

#pragma once
#include <cstdint>

namespace explore::state {
    constexpr uint32_t NONE = 0;

    constexpr uint32_t READY      = 1 << 0;
    constexpr uint32_t ACTIVE     = 1 << 1;  // STARTED or RUNNING

    constexpr uint32_t WARMING_UP_ACTIVE    = 1 << 3;
    constexpr uint32_t WARMING_UP_DONE      = 1 << 4;

    constexpr uint32_t MOVING_ACTIVE   = 1 << 5;
    constexpr uint32_t MOVING_DONE     = 1 << 6;
    constexpr uint32_t MOVING_FAILED   = 1 << 7;

    constexpr uint32_t COMPLETE   = 1 << 8;
    constexpr uint32_t ERROR      = 1 << 9;
}
