/////////////////////////////////////////////////////////////////////////////////////////
// MIT License
//
// Copyright (c) 2025 SOSLAB Inc.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
///////////////////////////////////////////////////////////////////////////////////////
#ifndef SOSLABLIDAR_PROPERTIES_HPP
#define SOSLABLIDAR_PROPERTIES_HPP

#include <cstdint>

#include <dw/core/base/Types.h>

namespace dw
{
namespace plugin
{
namespace lidar
{

constexpr uint32_t MAX_UDP_PAYLOAD_SIZE = 19997;
constexpr uint32_t POINT_STRIDE         = 4U; // x, y, z and intensity
constexpr uint16_t BUFFER_SIZE          = 10; // raw packet slots in the buffer pool
constexpr uint32_t PAYLOAD_OFFSET       = sizeof(uint32_t) + sizeof(dwTime_t); // [size][host timestamp] header
constexpr float MM_TO_M                 = 0.001f;

#pragma pack(push, 1)
struct rawPacket
{
    uint8_t rawData[MAX_UDP_PAYLOAD_SIZE + PAYLOAD_OFFSET];
};
#pragma pack(pop)

} // namespace lidar
} // namespace plugin
} // namespace dw

#endif // SOSLABLIDAR_PROPERTIES_HPP
