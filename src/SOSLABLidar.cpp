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

#include "SOSLABLidar.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <sstream>

#include "BufferPool.hpp"

// SOSLAB SDK (thirdparty/soslab_api)
#include "GeneralMessage.h"
#include "LidarFeature.h"
#include "Sensor.h"
#include "ringBuffer.h"

namespace dw
{
namespace plugin
{
namespace lidar
{

namespace
{
constexpr int RUN_ACK_TIMEOUT_MS   = 3000; 
constexpr int STOP_ACK_TIMEOUT_MS  = 1000;
constexpr int ANGLE_TABLE_TIMEOUT_MS = 5000;
constexpr size_t MAX_TCP_RX_BUFFER = 64 * 1024;
constexpr size_t FRAME_QUEUE_SIZE  = 8;
constexpr int MAX_HEADS            = 4;
constexpr float IDENTITY_TRANSFORM[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

bool parseTransform(const std::string& text, float out[12])
{
    std::string t = text;
    std::replace(t.begin(), t.end(), '{', ' ');
    std::replace(t.begin(), t.end(), '}', ' ');
    std::istringstream in(t);
    for (int i = 0; i < 12; ++i)
    {
        if (!(in >> out[i]))
        {
            return false;
        }
    }
    std::string rest;
    return !(in >> rest); // exactly 12 values
}

void extractJsonMessages(std::string& buffer, std::vector<std::string>& messages)
{
    size_t consumed = 0;
    while (true)
    {
        size_t start = buffer.find('{', consumed);
        if (start == std::string::npos)
        {
            consumed = buffer.size();
            break;
        }

        int depth     = 0;
        bool inString = false;
        bool escape   = false;
        size_t end    = std::string::npos;
        for (size_t i = start; i < buffer.size(); ++i)
        {
            char c = buffer[i];
            if (inString)
            {
                if (escape)
                    escape = false;
                else if (c == '\\')
                    escape = true;
                else if (c == '"')
                    inString = false;
                continue;
            }
            if (c == '"')
                inString = true;
            else if (c == '{')
                ++depth;
            else if (c == '}' && --depth == 0)
            {
                end = i;
                break;
            }
        }

        if (end == std::string::npos)
        {
            consumed = start; 
            break;
        }
        messages.push_back(buffer.substr(start, end - start + 1));
        consumed = end + 1;
    }
    buffer.erase(0, consumed);
}

std::shared_ptr<soslab::Sensor> createSdkSensor(const std::string& model)
{
    std::string m = model.empty() ? "mlx" : model;
    std::transform(m.begin(), m.end(), m.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (m == "mlx" || m == "ml-x")
        return soslab::Sensor::createInstance(soslab::lidarType::MLX);
    if (m == "mla" || m == "ml-a")
        return soslab::Sensor::createInstance(soslab::lidarType::MLA);
    if (m == "mlu" || m == "ml-u")
        return soslab::Sensor::createInstance(soslab::lidarType::MLU);
    if (m == "slu" || m == "sl-u")
        return soslab::Sensor::createInstance(soslab::lidarType::SLU);

    std::cerr << "SOSLABLidar: unknown model '" << model << "' (use mlx, mla, mlu or slu)" << std::endl;
    return nullptr;
}

int toPollTimeoutMs(dwTime_t timeout_us)
{
    if (timeout_us == DW_TIMEOUT_INFINITE)
    {
        return -1;
    }
    if (timeout_us <= 0)
    {
        return 0;
    }
    const dwTime_t ms = (timeout_us + 999) / 1000;
    return (ms > INT_MAX) ? INT_MAX : static_cast<int>(ms);
}

soslab::Request streamEnableRequest()
{
    soslab::Request req;
    req.feature = soslab::Feature::StreamEnable;
    req.mode    = soslab::SetMode::Set;
    return req;
}

soslab::Request angleTableRequest()
{
    soslab::Request req;
    req.feature = soslab::Feature::AngleTableEnable;
    req.mode    = soslab::SetMode::Get;
    return req;
}
} // namespace

SOSLABLidar::SOSLABLidar(dwContextHandle_t ctx, const std::string& model)
    : m_ctx(ctx)
    , m_sensor(createSdkSensor(model))
    , m_frameBuffer(std::make_shared<soslab::RingBuffer<std::shared_ptr<soslab::FrameData>>>(FRAME_QUEUE_SIZE))
{
    if (m_sensor)
    {
        m_sensor->registerFrameBuffer(m_frameBuffer);
    }
}

bool SOSLABLidar::configureHeads(const char* params)
{
    m_heads.clear();
    for (int n = 0; n < MAX_HEADS; ++n)
    {
        std::string idText;
        if (getParameter(idText, "lidarId" + std::to_string(n + 1), params) != DW_SUCCESS || idText.empty())
        {
            break; // lidarId1, lidarId2, ... must be consecutive
        }

        char* end    = nullptr;
        const long id = std::strtol(idText.c_str(), &end, 10);
        if (*end != '\0' || id < 0 || id >= MAX_HEADS)
        {
            std::cerr << "SOSLABLidar: lidarId" << (n + 1) << "=" << idText << " is invalid (use 0.." << (MAX_HEADS - 1)
                      << ")" << std::endl;
            return false;
        }
        for (const Head& h : m_heads)
        {
            if (h.id == id)
            {
                std::cerr << "SOSLABLidar: head id " << id << " is given twice" << std::endl;
                return false;
            }
        }

        Head head{};
        head.id = static_cast<int>(id);
        std::copy(std::begin(IDENTITY_TRANSFORM), std::end(IDENTITY_TRANSFORM), head.transform);

        std::string transformText;
        if (getParameter(transformText, "transform" + std::to_string(n), params) == DW_SUCCESS && !transformText.empty())
        {
            if (!parseTransform(transformText, head.transform))
            {
                std::cerr << "SOSLABLidar: transform" << n << " needs 12 numbers (3x4 row-major): " << transformText
                          << std::endl;
                return false;
            }
        }
        m_heads.push_back(head);
    }

    if (!m_heads.empty())
    {
        std::cout << "SOSLABLidar: merging " << m_heads.size() << " heads (ids";
        for (const Head& h : m_heads)
        {
            std::cout << " " << h.id;
        }
        std::cout << ") into one frame" << std::endl;
    }
    return true;
}

//################################################################################
//###################### Common Sensor Plugin Functions ##########################
//################################################################################
dwStatus SOSLABLidar::createSensor(dwSALHandle_t sal, char const* params)
{
    //Set flag that real sensor is being used
    m_isVirtual = false;

    //Pass SAL handle
    m_sal = sal;

    //Get connections details
    if (getParameter(m_ip, "ip", params) != DW_SUCCESS)
    {
        std::cout << "SOSLABLidar::createSensor: No ip specified in parameter list!" << std::endl;
        return DW_FAILURE;
    }

    // Optional: local (Thor) IP/port to bind TCP. Default 0.0.0.0:0 (routing picks the IP, kernel picks the port);
    // UDP is bound to the resulting local endpoint
    std::string pcIp;
    if (getParameter(pcIp, "pcip", params) == DW_SUCCESS && !pcIp.empty())
    {
        m_pcIp = pcIp;
    }
    std::string pcPort;
    if (getParameter(pcPort, "pcport", params) == DW_SUCCESS && !pcPort.empty())
    {
        m_pcPort = static_cast<uint16_t>(atoi(pcPort.c_str()));
    }
    
    std::cout << "SOSLABLidar: lidar " << m_ip << " / local bind " << m_pcIp << ":" << m_pcPort << std::endl;

    std::string portNumber;
    if (getParameter(portNumber, "port", params) != DW_SUCCESS)
    {
        std::cout << "SOSLABLidar::createSensor: No port specified in parameter list!" << std::endl;
        return DW_FAILURE;
    }
    else
    {
        m_port = static_cast<uint16_t>(atoi(portNumber.c_str()));
    }

    for (uint8_t i = 0; i < BUFFER_SIZE; ++i)
    {
        rawPacket* p_rawPacket = nullptr;
        m_dataBuffer.get(p_rawPacket);
        uint8_t* p_rawData = &(p_rawPacket->rawData[0]);
        m_map[p_rawData]   = p_rawPacket;
        m_dataBuffer.put(p_rawPacket);
    }

    return DW_SUCCESS;
}

dwStatus SOSLABLidar::startSensor()
{
    if (!isVirtualSensor())
    {
        return establishConnection();
    }
    return DW_SUCCESS;
}

dwStatus SOSLABLidar::stopSensor()
{
    if (!isVirtualSensor())
    {
        return closeConnection();
    }
    return DW_SUCCESS;
}

dwStatus SOSLABLidar::resetSensor()
{
    dwStatus status = stopSensor();
    if (status != DW_SUCCESS)
    {
        return status;
    }

    // Clear buffer pool
    for (int i = 0; i < BUFFER_SIZE; ++i)
    {
        // Get pointer to element in buffer
        rawPacket* p_rawPacket = nullptr;
        m_dataBuffer.get(p_rawPacket, 1000);

        // Clear memory
        std::memset(p_rawPacket, 0, sizeof(rawPacket));

        //Return pointer to element
        m_dataBuffer.put(p_rawPacket);
    }

    // Drop parsed frames that were not consumed yet
    m_frameBuffer->clear();
    for (Head& h : m_heads)
    {
        h.frame.reset();
    }

    return startSensor();
}

dwStatus SOSLABLidar::releaseSensor()
{
    if (!isVirtualSensor())
    {
        return closeConnection();
    }

    return DW_SUCCESS;
}

dwStatus SOSLABLidar::readRawData(uint8_t const** data,
                              size_t* size,
                              dwTime_t* timestamp,
                              dwTime_t timeout_us)
{
    rawPacket* p_rawPacket = nullptr;
    if (!m_dataBuffer.get(p_rawPacket, 1))
    {
        std::cerr << "SOSLABLidar::readRawData: Failed to get slot from buffer pool" << std::endl;
        return DW_BUFFER_FULL;
    }

    int rcv = m_socket.receiveData(&(p_rawPacket->rawData[PAYLOAD_OFFSET]), MAX_UDP_PAYLOAD_SIZE,
                                   toPollTimeoutMs(timeout_us));
    if (rcv == 0)
    {
        m_dataBuffer.put(p_rawPacket);
        if ((++m_udpTimeouts % 1000) == 1)
        {
            std::cerr << "SOSLABLidar::readRawData: no UDP packet on " << m_socket.localIp() << ":" << m_socket.localPort()
                      << " (timeouts=" << m_udpTimeouts << ")" << std::endl;
        }
        return DW_TIME_OUT;
    }
    if (rcv < 0)
    {
        m_dataBuffer.put(p_rawPacket);
        std::cerr << "SOSLABLidar::readRawData: failed to receive UDP packet" << std::endl;
        return DW_FAILURE;
    }
    if (m_firstPacket)
    {
        std::cout << "SOSLABLidar: first UDP packet received, " << rcv << " bytes" << std::endl;
        m_firstPacket = false;
    }
    uint32_t bytesReceived = static_cast<uint32_t>(rcv);

    dwTime_t packetTimestamp;
    dwContext_getCurrentTime(&packetTimestamp, m_ctx);

    std::memcpy(&(p_rawPacket->rawData[0]), &bytesReceived, sizeof(uint32_t));
    std::memcpy(&(p_rawPacket->rawData[sizeof(uint32_t)]), &packetTimestamp, sizeof(dwTime_t));
    *timestamp = packetTimestamp;
    *size      = bytesReceived;
    *data      = &(p_rawPacket->rawData[0]);

    return DW_SUCCESS;
}

dwStatus SOSLABLidar::returnRawData(uint8_t const* data)
{
    if (data == nullptr)
    {
        return DW_INVALID_HANDLE;
    }

    //Return object to buffer pool
    bool result = m_dataBuffer.put(const_cast<rawPacket*>(m_map[const_cast<uint8_t*>(data)]));
    if (!result)
    {
        std::cerr << "SOSLABLidar::returnRawData: Failed to return object to buffer pool!" << std::endl;
        return DW_INVALID_ARGUMENT;
    }

    data = nullptr;

    return DW_SUCCESS;
}

dwStatus SOSLABLidar::pushData(size_t* lenPushed,
                           uint8_t const* data,
                           size_t const size)
{
    if (!m_sensor)
    {
        return DW_FAILURE;
    }

    try
    {
        // Parses one row; the sensor pushes a frame to m_frameBuffer after the last row.
        m_sensor->consumePacket(std::vector<uint8_t>(data, data + size));
    }
    catch (const std::exception& e)
    {
        std::cerr << "SOSLABLidar::pushData: exception while parsing packet: " << e.what() << std::endl;
        return DW_FAILURE;
    }

    *lenPushed = size;
    return DW_SUCCESS;
}
//################################################################################
//###################### Lidar Specific Plugin Functions #########################
//################################################################################
dwStatus SOSLABLidar::parseDataBuffer(dwLidarDecodedPacket* output, const uint64_t hostTimestamp)
{
    std::shared_ptr<soslab::FrameData> frame;
    while (m_frameBuffer->try_pop(frame))
    {
        if (!frame)
        {
            continue;
        }

        if (m_heads.empty())
        {
            if (m_singleHeadId < 0)
            {
                m_singleHeadId = frame->lidarId;
            }
            else if (frame->lidarId != m_singleHeadId && !(m_unknownHeadIds & (1u << (frame->lidarId & 31))))
            {
                m_unknownHeadIds |= 1u << (frame->lidarId & 31);
                std::cerr << "SOSLABLidar: frames from head " << static_cast<int>(frame->lidarId) << " and head "
                          << m_singleHeadId << " arrive; set lidarId1=..,lidarId2=.. to merge the heads" << std::endl;
            }
            const soslab::FrameData* frames[] = {frame.get()};
            const float* transforms[]         = {nullptr};
            writeFrames(output, hostTimestamp, frames, transforms, 1);
            return DW_SUCCESS;
        }

        Head* head = nullptr;
        for (Head& h : m_heads)
        {
            if (h.id == frame->lidarId)
            {
                head = &h;
                break;
            }
        }
        if (head == nullptr)
        {
            if (!(m_unknownHeadIds & (1u << (frame->lidarId & 31))))
            {
                m_unknownHeadIds |= 1u << (frame->lidarId & 31);
                std::cerr << "SOSLABLidar: ignoring frames of head " << static_cast<int>(frame->lidarId)
                          << " (not in lidarId1..lidarId" << m_heads.size() << ")" << std::endl;
            }
            continue;
        }

        head->frame = frame;

        bool complete = true;
        for (const Head& h : m_heads)
        {
            complete = complete && (h.frame != nullptr);
        }
        if (complete)
        {
            const soslab::FrameData* frames[MAX_HEADS];
            const float* transforms[MAX_HEADS];
            for (size_t i = 0; i < m_heads.size(); ++i)
            {
                frames[i]     = m_heads[i].frame.get();
                transforms[i] = m_heads[i].transform;
            }
            writeFrames(output, hostTimestamp, frames, transforms, m_heads.size());
            for (Head& h : m_heads)
            {
                h.frame.reset();
            }
            return DW_SUCCESS;
        }
    }
    return DW_NOT_READY;
}

void SOSLABLidar::writeFrames(dwLidarDecodedPacket* output, const uint64_t hostTimestamp,
                              const soslab::FrameData* const* frames, const float* const* transforms, size_t count)
{
    const uint32_t capacity = m_constants.properties.pointsPerPacket; // size of the DW output arrays
    dwLidarPointXYZI* xyzi  = const_cast<dwLidarPointXYZI*>(output->pointsXYZI);
    dwLidarPointRTHI* rthi  = const_cast<dwLidarPointRTHI*>(output->pointsRTHI);

    uint32_t nPoints   = 0;
    uint32_t dropped   = 0;
    bool hasTimestamp  = false;
    uint64_t firstTsNs = 0;

    for (size_t f = 0; f < count; ++f)
    {
        const soslab::FrameData& frame = *frames[f];
        const float* T                 = transforms[f];

        if (!frame.timestamp.empty() && (!hasTimestamp || frame.timestamp[0] < firstTsNs))
        {
            firstTsNs    = frame.timestamp[0];
            hasTimestamp = true;
        }

        const auto& points    = frame.points[0];    // echo 0, mm
        const auto& intensity = frame.intensity[0]; // echo 0, raw
        const size_t n        = std::min(points.size(), intensity.size());

        for (size_t i = 0; i < n; ++i)
        {
            if (nPoints >= capacity)
            {
                dropped += static_cast<uint32_t>(n - i);
                break;
            }

            float x        = points[i].x * MM_TO_M;
            float y        = points[i].y * MM_TO_M;
            float z        = points[i].z * MM_TO_M;
            const float in = std::min(static_cast<float>(intensity[i]) * m_intensity_scale, 1.0f);

            if (T != nullptr)
            {
                const float tx = T[0] * x + T[1] * y + T[2] * z + T[3];
                const float ty = T[4] * x + T[5] * y + T[6] * z + T[7];
                const float tz = T[8] * x + T[9] * y + T[10] * z + T[11];
                x = tx;
                y = ty;
                z = tz;
            }

            xyzi[nPoints].x         = x;
            xyzi[nPoints].y         = y;
            xyzi[nPoints].z         = z;
            xyzi[nPoints].intensity = in;

            // Real spherical coordinates (DW 7 samples convert RTHI -> XYZ)
            const float xy             = std::sqrt(x * x + y * y);
            rthi[nPoints].theta        = std::atan2(y, x);
            rthi[nPoints].phi          = std::atan2(z, xy);
            rthi[nPoints].radius       = std::sqrt(xy * xy + z * z);
            rthi[nPoints].intensity    = in;
            ++nPoints;
        }
    }

    if (dropped > 0)
    {
        std::cerr << "SOSLABLidar::parseDataBuffer: output holds " << capacity << " points; " << dropped
                  << " points dropped" << std::endl;
    }

    output->hostTimestamp = hostTimestamp;
    output->sensorTimestamp = hasTimestamp ? static_cast<dwTime_t>(firstTsNs / 1000ULL)
                                           : static_cast<dwTime_t>(hostTimestamp);
    output->maxPoints       = capacity;
    output->nPoints         = nPoints;
    output->scanComplete    = true;

    output->numReturns               = 1;
    output->returnData[0].type       = DW_LIDAR_RETURN_TYPE_ANY;
    output->returnData[0].maxPoints  = output->maxPoints;
    output->returnData[0].numPoints  = output->nPoints;
    output->returnData[0].pointsRTHI = output->pointsRTHI;
}
dwStatus SOSLABLidar::getConstants(_dwSensorLidarDecoder_constants* constants)
{
    if (!m_init)
    {
        if (!m_sensor)
        {
            std::cerr << "SOSLABLidar::getConstants: no SDK sensor instance" << std::endl;
            return DW_FAILURE;
        }

        const soslab::SensorSpec spec = m_sensor->spec();
        const uint32_t pointsPerHead  = static_cast<uint32_t>(spec.rows) * spec.cols;
        const uint32_t numHeads       = m_heads.empty() ? 1u : static_cast<uint32_t>(m_heads.size());
        const uint32_t pointsPerFrame = pointsPerHead * numHeads; // merged frame of all heads
        if (pointsPerHead == 0 || spec.maxPacketBytes == 0 || spec.defaultFps == 0 || spec.intensityScale <= 0.0f)
        {
            std::cerr << "SOSLABLidar::getConstants: sensor spec incomplete for this model (rows x cols="
                      << pointsPerFrame << ", maxPacketBytes=" << spec.maxPacketBytes << ", fps=" << spec.defaultFps
                      << ", intensityScale=" << spec.intensityScale << ")" << std::endl;
            return DW_FAILURE;
        }
        if (spec.maxPacketBytes > MAX_UDP_PAYLOAD_SIZE)
        {
            std::cerr << "SOSLABLidar::getConstants: packet size " << spec.maxPacketBytes
                      << " exceeds MAX_UDP_PAYLOAD_SIZE " << MAX_UDP_PAYLOAD_SIZE << std::endl;
            return DW_FAILURE;
        }

        m_intensity_scale = spec.intensityScale;

        m_frequency                = spec.defaultFps;
        m_constants.maxPayloadSize = spec.maxPacketBytes;

        dwLidarProperties* properties = &(m_constants.properties);
        properties->pointsPerSpin     = pointsPerFrame;
        properties->pointsPerSecond   = pointsPerFrame * m_frequency;
        properties->packetsPerSpin    = 1;
        properties->spinFrequency     = m_frequency;
        properties->packetsPerSecond  = m_frequency;
        properties->pointsPerPacket   = pointsPerFrame;
        properties->numberOfRows      = spec.rows;
        properties->pointStride       = POINT_STRIDE;
        properties->availableReturns  = DW_LIDAR_RETURN_TYPE_ANY;
        strcpy(properties->deviceString, "CUSTOM_EX");

        std::cout << "SOSLABLidar: " << spec.rows << " x " << spec.cols << " points per frame x " << numHeads
                  << " head(s), " << m_frequency << " Hz, max packet " << spec.maxPacketBytes << " B" << std::endl;

        m_init = true;
    }

    *constants = m_constants;

    return DW_SUCCESS;
}
//################################################################################
//############################## Helper Functions ################################
//################################################################################
bool SOSLABLidar::isVirtualSensor()
{
    return m_isVirtual;
}

bool SOSLABLidar::sendStreamCommand(bool run)
{
    if (!m_sensor)
    {
        std::cerr << "SOSLABLidar: no SDK sensor instance" << std::endl;
        return false;
    }

    try
    {
        soslab::Request req = streamEnableRequest();
        soslab::Message::GeneralMessage<bool> msg;
        msg.data = run;

        std::vector<std::vector<uint8_t>> pages;
        if (!m_sensor->buildCommand(req, msg, pages))
        {
            std::cerr << "SOSLABLidar: failed to build " << (run ? "run" : "stop") << " command" << std::endl;
            return false;
        }

        for (const auto& page : pages)
        {
            if (!m_socket.sendCommand(page.data(), page.size()))
            {
                std::cerr << "SOSLABLidar: failed to send " << (run ? "run" : "stop") << " command" << std::endl;
                return false;
            }
            // std::cout << "SOSLABLidar: sent " << std::string(page.begin(), page.end()) << std::endl;
        }
        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "SOSLABLidar: exception while sending command: " << e.what() << std::endl;
        return false;
    }
}

SOSLABLidar::AckResult SOSLABLidar::readAngleTable(int timeoutMs)
{
    soslab::Request req = angleTableRequest();
    try
    {
        soslab::Message::GeneralMessage<bool> msg;
        msg.data = true;
        std::vector<std::vector<uint8_t>> pages;
        if (!m_sensor->buildCommand(req, msg, pages))
        {
            std::cerr << "SOSLABLidar: failed to build the angle table command" << std::endl;
            return AckResult::Rejected;
        }
        for (const auto& page : pages)
        {
            if (!m_socket.sendCommand(page.data(), page.size()))
            {
                std::cerr << "SOSLABLidar: failed to send the angle table command" << std::endl;
                return AckResult::ConnectionLost;
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "SOSLABLidar: exception while sending the angle table command: " << e.what() << std::endl;
        return AckResult::Rejected;
    }

    using Clock         = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    while (true)
    {
        auto left  = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        int waitMs = (left > 0) ? static_cast<int>(left) : 0;

        std::vector<std::string> messages;
        int result = receiveTcpMessages(messages, waitMs);

        if (!messages.empty())
        {
            const std::string& text = messages.front();
            try
            {
                std::vector<uint8_t> bytes(text.begin(), text.end());
                soslab::Message::GeneralMessage<bool> out;
                bool isFinish = true;
                if (m_sensor->parseCommand(req, bytes, out, isFinish) && isFinish)
                {
                    return AckResult::Ok;
                }
            }
            catch (const std::exception& e)
            {
                std::cerr << "SOSLABLidar: invalid angle table: " << e.what() << std::endl;
            }
            if (text.size() <= 256)
            {
                std::cerr << "SOSLABLidar: angle table reply: " << text << std::endl;
            }
            return AckResult::Rejected;
        }

        if (result < 0)
        {
            return AckResult::ConnectionLost;
        }
        if (waitMs == 0)
        {
            return AckResult::Timeout;
        }
    }
}

SOSLABLidar::AckResult SOSLABLidar::waitForStreamAck(int timeoutMs)
{
    using Clock         = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    soslab::Request req = streamEnableRequest();

    while (true)
    {
        auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        int waitMs = (left > 0) ? static_cast<int>(left) : 0;

        std::vector<std::string> messages;
        int result = receiveTcpMessages(messages, waitMs);

        for (const auto& text : messages)
        {
            try
            {
                std::vector<uint8_t> bytes(text.begin(), text.end());
                soslab::Message::GeneralMessage<bool> out;
                bool isFinish = true;
                if (m_sensor->parseCommand(req, bytes, out, isFinish))
                {
                    return AckResult::Ok;
                }

                auto json = soslab::Sensor::json_t::parse(text, nullptr, false);
                if (!json.is_discarded() && json.is_object() && json.contains("json_ack"))
                {
                    return AckResult::Rejected;
                }
            }
            catch (const std::exception& e)
            {
                std::cerr << "SOSLABLidar: invalid ack: " << e.what() << std::endl;
                return AckResult::Rejected;
            }
        }

        if (result < 0)
        {
            return AckResult::ConnectionLost;
        }
        if (waitMs == 0)
        {
            return AckResult::Timeout;
        }
    }
}

int SOSLABLidar::receiveTcpMessages(std::vector<std::string>& messages, int timeoutMs)
{
    if (!m_socket.isTcpOpen() || m_tcpLost)
    {
        return -1;
    }

    std::vector<uint8_t> chunk;
    int result = m_socket.receiveCommand(chunk, timeoutMs);
    while (result > 0)
    {
        m_tcpRxBuffer.append(chunk.begin(), chunk.end());
        result = m_socket.receiveCommand(chunk, 0); // read what is already there
    }
    if (result < 0)
    {
        m_tcpLost = true;
    }

    extractJsonMessages(m_tcpRxBuffer, messages);
    if (m_tcpRxBuffer.size() > MAX_TCP_RX_BUFFER)
    {
        std::cerr << "SOSLABLidar: dropping " << m_tcpRxBuffer.size() << " bytes of unparsable TCP data" << std::endl;
        m_tcpRxBuffer.clear();
    }

    return m_tcpLost ? -1 : static_cast<int>(messages.size());
}

dwStatus SOSLABLidar::closeConnection()
{
    if (m_socket.isTcpOpen() && !m_tcpLost)
    {
        if (sendStreamCommand(false))
        {
            AckResult ack = waitForStreamAck(STOP_ACK_TIMEOUT_MS);
            if (ack == AckResult::Ok)
            {
            }
            else
            {
                std::cerr << "SOSLABLidar: WARNING: no valid ack for stop" << std::endl;
            }
        }
    }

    m_tcpRxBuffer.clear();
    bool closed = m_socket.close();
    std::cout << "SOSLABLidar: connection closed" << std::endl;
    return closed ? DW_SUCCESS : DW_FAILURE;
}

dwStatus SOSLABLidar::getParameter(std::string& val, const std::string& param, const char* params)
{
    if (params == nullptr)
    {
        return DW_FAILURE;
    }
    std::string paramsString(params);
    std::string searchString(param + "=");
    size_t pos = paramsString.find(searchString);
    while (pos != std::string::npos && pos != 0 && paramsString[pos - 1] != ',')
    {
        pos = paramsString.find(searchString, pos + 1);
    }
    if (pos == std::string::npos)
    {
        return DW_FAILURE;
    }

    val = paramsString.substr(pos + searchString.length());
    pos = val.find_first_of(',');
    val = val.substr(0, pos);

    return DW_SUCCESS;
}


dwStatus SOSLABLidar::establishConnection()
{
    SOSLABSocket::Config config;
    config.lidarIp   = m_ip;
    config.lidarPort = m_port;
    config.pcIp      = m_pcIp;
    config.pcPort    = m_pcPort;

    if (!m_socket.open(config))
    {
        std::cerr << "SOSLABLidar::establishConnection: Failed to open connection to " << m_ip << ":" << m_port << std::endl;
        return DW_FAILURE;
    }

    m_tcpRxBuffer.clear();
    m_tcpLost = false;

    if (m_sensor && m_sensor->type() == soslab::lidarType::SLU)
    {
        AckResult angle = readAngleTable(ANGLE_TABLE_TIMEOUT_MS);
        if (angle == AckResult::Ok)
        {
            // std::cout << "SOSLABLidar: angle table read from the LiDAR" << std::endl;
        }
        else if (angle == AckResult::ConnectionLost)
        {
            std::cerr << "SOSLABLidar::establishConnection: TCP connection lost while reading the angle table ("
                      << m_ip << ":" << m_port << ")" << std::endl;
            m_socket.close();
            return DW_FAILURE;
        }
        else
        {
            std::cerr << "SOSLABLidar: WARNING: "
                      << (angle == AckResult::Timeout ? "no angle table reply within timeout" : "invalid angle table reply")
                      << ", using the built-in angle table" << std::endl;
        }
    }

    if (!sendStreamCommand(true))
    {
        m_socket.close();
        return DW_FAILURE;
    }

    AckResult ack = waitForStreamAck(RUN_ACK_TIMEOUT_MS);
    if (ack != AckResult::Ok)
    {
        const char* reason = (ack == AckResult::Rejected)  ? "the LiDAR rejected the run command"
                             : (ack == AckResult::Timeout) ? "no ack within timeout"
                                                           : "TCP connection lost";
        std::cerr << "SOSLABLidar::establishConnection: run failed: " << reason
                  << " (" << m_ip << ":" << m_port << ")" << std::endl;
        closeConnection();
        return DW_FAILURE;
    }

    return DW_SUCCESS;
}

} // namespace lidar
} // namespace plugin
} // namespace dw
