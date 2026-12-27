#pragma once

#include <cstdint>

inline bool status_request_answerable(uint16_t sourcePort, uint16_t statusPort)
{
    return sourcePort != statusPort;
}
