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
#ifndef SOSLABSOCKET_HPP
#define SOSLABSOCKET_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dw
{
namespace plugin
{
namespace lidar
{

class SOSLABSocket
{
public:
    struct Config
    {
        std::string lidarIp;
        uint16_t lidarPort = 0;      // LiDAR TCP command port
        std::string pcIp   = "0.0.0.0"; // local IP to bind TCP; 0.0.0.0 = interface chosen by routing
        uint16_t pcPort    = 0;         // local TCP port; 0 = chosen by the kernel
    };

    SOSLABSocket() = default;
    ~SOSLABSocket();

    SOSLABSocket(const SOSLABSocket&) = delete;
    SOSLABSocket& operator=(const SOSLABSocket&) = delete;

    /**
     * Opens the TCP command connection and binds the UDP data socket.
     * On failure everything opened so far is closed again.
     *
     * @return true on success.
     */
    bool open(const Config& config);

    /**
     * Closes both sockets. Safe to call more than once.
     *
     * @return false if closing a socket reported an error.
     */
    bool close();

    bool isTcpOpen() const { return m_tcpFd >= 0; }
    bool isUdpOpen() const { return m_udpFd >= 0; }

    const std::string& localIp() const { return m_localIp; }
    uint16_t localPort() const { return m_localPort; }

    /**
     * Sends bytes on the TCP command channel.
     *
     * @return true if all bytes were sent.
     */
    bool sendCommand(const void* data, size_t size);
    bool sendCommand(const std::string& text) { return sendCommand(text.data(), text.size()); }

    /**
     * Receives bytes from the TCP command channel (one recv call).
     *
     * @return >0 number of bytes received,
     *          0 nothing received within timeoutMs,
     *         <0 error or the LiDAR closed the connection.
     */
    int receiveCommand(std::vector<uint8_t>& out, int timeoutMs);

    /**
     * Receives one UDP datagram.
     * A datagram larger than capacity is dropped (never returned truncated).
     *
     * @return >0 number of bytes written to buffer,
     *          0 nothing usable within timeoutMs (timeout, or an oversized datagram was dropped),
     *         <0 error.
     */
    int receiveData(uint8_t* buffer, size_t capacity, int timeoutMs);

private:
    int m_tcpFd = -1;
    int m_udpFd = -1;
    uint32_t m_oversizedPackets = 0; // datagrams dropped because they did not fit the buffer

    bool openTcp(const Config& config);
    bool openUdp();

    std::string m_localIp = "0.0.0.0"; // local endpoint of the TCP connection (getsockname)
    uint16_t m_localPort  = 0;

    /**
     * Waits until fd is readable.
     *
     * @return >0 readable, 0 timeout, <0 error.
     */
    static int waitReadable(int fd, int timeoutMs);
};

} // namespace lidar
} // namespace plugin
} // namespace dw
#endif
