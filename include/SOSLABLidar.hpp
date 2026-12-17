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
#ifndef SOSLABLidar_HPP
#define SOSLABLidar_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <dw/core/base/Types.h>
#include <dw/core/context/Context.h>
#include <dw/sensors/common/Sensors.h>
#include <dw/sensors/lidar/Lidar.h>
#include <dw/sensors/legacy/plugins/lidar/LidarPlugin.h>

#include "BufferPool.hpp"
#include "SOSLABLidar_Properties.hpp"
#include "SOSLABSocket.hpp"

namespace soslab
{
class Sensor;
class FrameData;
template <typename T>
class RingBuffer;
}

namespace dw
{
namespace plugin
{
namespace lidar
{

class SOSLABLidar
{
public:
    static std::vector<std::unique_ptr<SOSLABLidar>> g_sensorContext;

    SOSLABLidar(dwContextHandle_t ctx, const std::string& model);

    bool isValid() const { return m_sensor != nullptr; }
  
    bool configureHeads(const char* params);
    ~SOSLABLidar() = default;

    //Common Sensor Plugin Functions
    dwStatus createSensor(dwSALHandle_t sal, char const* params);
    dwStatus startSensor();
    dwStatus stopSensor();
    dwStatus resetSensor();
    dwStatus releaseSensor();

    dwStatus readRawData(uint8_t const** data,
                         size_t* size,
                         dwTime_t* timestamp,
                         dwTime_t timeout_us);

    dwStatus returnRawData(uint8_t const* data);
    dwStatus pushData(size_t* lenPushed, uint8_t const* data, size_t const size);

    dwStatus parseDataBuffer(dwLidarDecodedPacket* output, const uint64_t hostTimestamp);
    dwStatus getConstants(_dwSensorLidarDecoder_constants* constants);

    bool isVirtualSensor();

    dwStatus closeConnection();

    static dwStatus getParameter(std::string& val, const std::string& param, const char* params);

private:
    dwContextHandle_t m_ctx;
    dwSALHandle_t m_sal = nullptr;

    bool m_isVirtual = true;
    SOSLABSocket m_socket;            // TCP command + UDP data. TCP stays open while running
    std::string m_ip;
    uint16_t m_port = 0;
    std::string m_pcIp = "0.0.0.0";
    uint16_t m_pcPort = 0;
    uint32_t m_udpTimeouts = 0;
    bool m_firstPacket     = true;

    std::shared_ptr<soslab::Sensor> m_sensor;
    std::shared_ptr<soslab::RingBuffer<std::shared_ptr<soslab::FrameData>>> m_frameBuffer;
    std::string m_tcpRxBuffer;
    bool m_tcpLost = false;

    dw::plugins::common::BufferPool<rawPacket> m_dataBuffer{BUFFER_SIZE};
    std::unordered_map<uint8_t*, rawPacket*> m_map;

    _dwSensorLidarDecoder_constants m_constants = {};

    struct Head
    {
        int id;
        float transform[12];
        std::shared_ptr<soslab::FrameData> frame;
    };
    std::vector<Head> m_heads;
    uint32_t m_unknownHeadIds = 0;
    int m_singleHeadId        = -1;

    void writeFrames(dwLidarDecodedPacket* output, const uint64_t hostTimestamp,
                     const soslab::FrameData* const* frames, const float* const* transforms, size_t count);

    bool m_init     = false;
    int m_frequency = 20;
    float m_intensity_scale = 0.0f;


    dwStatus establishConnection();

    enum class AckResult
    {
        Ok,
        Rejected,
        Timeout,
        ConnectionLost,
    };

    
    bool sendStreamCommand(bool run);

    AckResult readAngleTable(int timeoutMs);

    AckResult waitForStreamAck(int timeoutMs);

    int receiveTcpMessages(std::vector<std::string>& messages, int timeoutMs);
};

} // namespace lidar
} // namespace plugin
} // namespace dw
#endif
