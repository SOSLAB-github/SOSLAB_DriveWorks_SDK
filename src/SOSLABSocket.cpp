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

#include "SOSLABSocket.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iostream>

namespace dw
{
namespace plugin
{
namespace lidar
{

namespace
{
constexpr int UDP_RECEIVE_BUFFER_BYTES = 4 * 1024 * 1024;

bool makeAddress(sockaddr_in& addr, const std::string& ip, uint16_t port)
{
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    return inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) == 1;
}

bool closeFd(int& fd)
{
    if (fd < 0)
    {
        return true;
    }
    int result = ::close(fd);
    fd         = -1;
    return result == 0;
}
} // namespace

SOSLABSocket::~SOSLABSocket()
{
    close();
}

bool SOSLABSocket::open(const Config& config)
{
    close();

    if (!openTcp(config) || !openUdp())
    {
        close();
        return false;
    }
    return true;
}

bool SOSLABSocket::close()
{
    bool tcpOk = closeFd(m_tcpFd);
    bool udpOk = closeFd(m_udpFd);
    if (!tcpOk || !udpOk)
    {
        std::cerr << "SOSLABSocket::close: Failed to close file descriptor!" << std::endl;
        return false;
    }
    return true;
}

bool SOSLABSocket::openTcp(const Config& config)
{
    sockaddr_in localAddr;
    sockaddr_in lidarAddr;
    if (!makeAddress(localAddr, config.pcIp, config.pcPort))
    {
        std::cerr << "SOSLABSocket: invalid pcip " << config.pcIp << std::endl;
        return false;
    }
    if (!makeAddress(lidarAddr, config.lidarIp, config.lidarPort))
    {
        std::cerr << "SOSLABSocket: invalid lidar ip " << config.lidarIp << std::endl;
        return false;
    }

    m_tcpFd = socket(AF_INET, SOCK_STREAM, 0);
    if (m_tcpFd < 0)
    {
        perror("SOSLABSocket: TCP socket creation failed");
        return false;
    }

    int on = 1;
    setsockopt(m_tcpFd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

    if (bind(m_tcpFd, reinterpret_cast<sockaddr*>(&localAddr), sizeof(localAddr)) < 0)
    {
        perror("SOSLABSocket: TCP bind failed");
        return false;
    }

    if (connect(m_tcpFd, reinterpret_cast<sockaddr*>(&lidarAddr), sizeof(lidarAddr)) < 0)
    {
        perror("SOSLABSocket: TCP connection failed");
        return false;
    }

    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    if (getsockname(m_tcpFd, reinterpret_cast<sockaddr*>(&bound), &len) < 0)
    {
        perror("SOSLABSocket: getsockname failed");
        return false;
    }

    char ip[INET_ADDRSTRLEN] = {};
    if (inet_ntop(AF_INET, &bound.sin_addr, ip, sizeof(ip)) == nullptr)
    {
        perror("SOSLABSocket: inet_ntop failed");
        return false;
    }

    m_localIp   = ip;
    m_localPort = ntohs(bound.sin_port);

    std::cout << "SOSLABSocket: TCP " << m_localIp << ":" << m_localPort << " -> " << config.lidarIp << ":"
              << config.lidarPort << " connected" << std::endl;
    return true;
}

bool SOSLABSocket::openUdp()
{
    sockaddr_in localAddr;
    if (!makeAddress(localAddr, m_localIp, m_localPort))
    {
        std::cerr << "SOSLABSocket: invalid local ip " << m_localIp << std::endl;
        return false;
    }

    m_udpFd = socket(AF_INET, SOCK_DGRAM, 0);
    if (m_udpFd < 0)
    {
        std::cerr << "SOSLABSocket: Failed to create UDP socket!" << std::endl;
        return false;
    }

    int on = 1;
    if (setsockopt(m_udpFd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on)) < 0)
    {
        std::cerr << "SOSLABSocket: Failed to set SO_REUSEPORT socket option" << std::endl;
        return false;
    }
    if (setsockopt(m_udpFd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) < 0)
    {
        std::cerr << "SOSLABSocket: Failed to set SO_REUSEADDR socket option" << std::endl;
        return false;
    }
    if (setsockopt(m_udpFd, SOL_SOCKET, SO_TIMESTAMP, &on, sizeof(on)) < 0)
    {
        std::cerr << "SOSLABSocket: Failed to enable kernel timestamping socket options" << std::endl;
        return false;
    }

    int rcvBuf = UDP_RECEIVE_BUFFER_BYTES;
    if (setsockopt(m_udpFd, SOL_SOCKET, SO_RCVBUF, &rcvBuf, sizeof(rcvBuf)) < 0)
    {
        perror("SOSLABSocket: SO_RCVBUF");
    }
    int actual    = 0;
    socklen_t len      = sizeof(actual);
    if (getsockopt(m_udpFd, SOL_SOCKET, SO_RCVBUF, &actual, &len) == 0)
    {
    }

    if (bind(m_udpFd, reinterpret_cast<sockaddr*>(&localAddr), sizeof(localAddr)) < 0)
    {
        perror(("SOSLABSocket: UDP bind " + m_localIp + ":" + std::to_string(m_localPort) + " failed").c_str());
        return false;
    }
    return true;
}

bool SOSLABSocket::sendCommand(const void* data, size_t size)
{
    if (m_tcpFd < 0)
    {
        return false;
    }

    const char* p = static_cast<const char*>(data);
    size_t left   = size;
    while (left > 0)
    {
        ssize_t n = send(m_tcpFd, p, left, MSG_NOSIGNAL);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            perror("SOSLABSocket: TCP send failed");
            return false;
        }
        p += n;
        left -= static_cast<size_t>(n);
    }
    return true;
}

int SOSLABSocket::receiveCommand(std::vector<uint8_t>& out, int timeoutMs)
{
    out.clear();
    if (m_tcpFd < 0)
    {
        return -1;
    }

    int ready = waitReadable(m_tcpFd, timeoutMs);
    if (ready <= 0)
    {
        return ready;
    }

    uint8_t buf[512];
    ssize_t n;
    do
    {
        n = recv(m_tcpFd, buf, sizeof(buf), MSG_DONTWAIT);
    } while (n < 0 && errno == EINTR);

    if (n < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
        {
            return 0;
        }
        perror("SOSLABSocket: TCP recv failed");
        return -1;
    }
    if (n == 0)
    {
        return -1;
    }

    out.assign(buf, buf + n);
    return static_cast<int>(n);
}

int SOSLABSocket::receiveData(uint8_t* buffer, size_t capacity, int timeoutMs)
{
    if (m_udpFd < 0 || buffer == nullptr)
    {
        return -1;
    }

    int ready = waitReadable(m_udpFd, timeoutMs);
    if (ready <= 0)
    {
        return ready;
    }

    ssize_t n;
    do
    {
        n = recvfrom(m_udpFd, buffer, capacity, MSG_TRUNC, nullptr, nullptr);
    } while (n < 0 && errno == EINTR);

    if (n < 0)
    {
        perror("SOSLABSocket: UDP recvfrom failed");
        return -1;
    }
    if (static_cast<size_t>(n) > capacity)
    {
        if ((++m_oversizedPackets % 1000) == 1)
        {
            std::cerr << "SOSLABSocket: dropped UDP packet of " << n << " bytes (buffer " << capacity
                      << " bytes, dropped=" << m_oversizedPackets << ")" << std::endl;
        }
        return 0;
    }
    return static_cast<int>(n);
}

int SOSLABSocket::waitReadable(int fd, int timeoutMs)
{
    pollfd pfd = {fd, POLLIN, 0};
    int result;
    do
    {
        result = poll(&pfd, 1, timeoutMs);
    } while (result < 0 && errno == EINTR);

    if (result < 0)
    {
        perror("SOSLABSocket: poll failed");
    }
    return result;
}

} // namespace lidar
} // namespace plugin
} // namespace dw
