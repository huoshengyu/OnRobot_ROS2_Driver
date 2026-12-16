// Modbus for c++ <https://github.com/Mazurel/Modbus>
// Copyright (c) 2020 Mateusz Mazur aka Mazurel
// Licensed under: MIT License <http://opensource.org/licenses/MIT>
// Patched in Morpheus2/onrobot_driver for big-endian MBAP serialization,
// bounds checks, send() verification, and non-blocking TCP connect timeouts.

#include "TCP/connection.hpp"
#include <arpa/inet.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <sys/poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
void recvExact(
    int sockfd,
    uint8_t *buf,
    size_t len,
    const std::chrono::steady_clock::time_point &deadline)
{
    size_t offset = 0;
    while (offset < len) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            throw MB::ModbusException(MB::utils::Timeout);
        }
        const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const int poll_timeout = static_cast<int>(std::max<long long>(1, remaining_ms));

        pollfd pfd{};
        pfd.fd     = sockfd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, poll_timeout);
        if (pr == 0) {
            throw MB::ModbusException(MB::utils::Timeout);
        }
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw MB::ModbusException(MB::utils::ProtocolError);
        }

        const ssize_t n = ::recv(sockfd, buf + offset, len - offset, 0);
        if (n == 0) {
            throw MB::ModbusException(MB::utils::ConnectionClosed);
        }
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw MB::ModbusException(MB::utils::ProtocolError);
        }
        offset += static_cast<size_t>(n);
    }
}
} // namespace

using namespace MB::TCP;

Connection::Connection(const int sockfd) noexcept {
    _sockfd    = sockfd;
    _messageID = 0;
}

Connection::~Connection() {
    if (_sockfd == -1)
        return;

    ::close(_sockfd);
    _sockfd = -1;
}

std::vector<uint8_t> Connection::sendRequest(const MB::ModbusRequest &req) {
    ++_messageID;
    std::vector<uint8_t> rawReq;
    std::vector<uint8_t> dat = req.toRaw();
    rawReq.reserve(6 + dat.size());

    rawReq.push_back(static_cast<uint8_t>((_messageID >> 8) & 0xFF));
    rawReq.push_back(static_cast<uint8_t>(_messageID & 0xFF));
    rawReq.push_back(0x00);
    rawReq.push_back(0x00);

    const uint16_t size = static_cast<uint16_t>(dat.size());
    rawReq.push_back(static_cast<uint8_t>((size >> 8) & 0xFF));
    rawReq.push_back(static_cast<uint8_t>(size & 0xFF));

    rawReq.insert(rawReq.end(), dat.begin(), dat.end());

    const ssize_t sent = ::send(_sockfd, rawReq.data(), rawReq.size(), MSG_NOSIGNAL);
    if (sent < 0 || static_cast<size_t>(sent) != rawReq.size()) {
        throw MB::ModbusException(MB::utils::ConnectionClosed);
    }

    return rawReq;
}

std::vector<uint8_t> Connection::sendResponse(const MB::ModbusResponse &res) {
    std::vector<uint8_t> rawReq;
    rawReq.reserve(6);

    rawReq.push_back(
        static_cast<const uint8_t &&>(reinterpret_cast<const uint8_t *>(&_messageID)[1]));
    rawReq.push_back(static_cast<uint8_t>(_messageID));
    rawReq.push_back(0x00);
    rawReq.push_back(0x00);

    std::vector<uint8_t> dat = res.toRaw();

    uint32_t size = dat.size();
    rawReq.push_back(
        static_cast<const uint16_t &&>(reinterpret_cast<const uint16_t *>(&size)[1]));
    rawReq.push_back(static_cast<uint16_t>(size));

    rawReq.insert(rawReq.end(), dat.begin(), dat.end());

    ::send(_sockfd, rawReq.begin().base(), rawReq.size(), 0);

    return rawReq;
}

std::vector<uint8_t> Connection::sendException(const MB::ModbusException &ex) {
    std::vector<uint8_t> rawReq;
    rawReq.reserve(6);

    rawReq.push_back(
        static_cast<const uint8_t &&>(reinterpret_cast<const uint8_t *>(&_messageID)[1]));
    rawReq.push_back(static_cast<uint8_t>(_messageID));
    rawReq.push_back(0x00);
    rawReq.push_back(0x00);

    std::vector<uint8_t> dat = ex.toRaw();

    uint32_t size = dat.size();
    rawReq.push_back(
        static_cast<const uint16_t &&>(reinterpret_cast<const uint16_t *>(&size)[1]));
    rawReq.push_back(static_cast<uint16_t>(size));

    rawReq.insert(rawReq.end(), dat.begin(), dat.end());

    ::send(_sockfd, rawReq.begin().base(), rawReq.size(), 0);

    return rawReq;
}

std::vector<uint8_t> Connection::awaitRawMessage() {
    pollfd pfd;
    pfd.fd      = this->_sockfd;
    pfd.events  = POLLIN;
    pfd.revents = POLLIN;
    if (::poll(&pfd, 1, 60 * 1000 /* 1 minute means the connection has died */) <= 0) {
        throw MB::ModbusException(MB::utils::ConnectionClosed);
    }

    std::vector<uint8_t> r(1024);

    auto size = ::recv(_sockfd, r.begin().base(), r.size(), 0);

    if (size == -1)
        throw MB::ModbusException(MB::utils::ProtocolError);
    else if (size == 0) {
        throw MB::ModbusException(MB::utils::ConnectionClosed);
    }

    r.resize(size); // Set vector to proper shape
    r.shrink_to_fit();

    return r;
}

MB::ModbusRequest Connection::awaitRequest() {
    pollfd pfd;
    pfd.fd      = this->_sockfd;
    pfd.events  = POLLIN;
    pfd.revents = POLLIN;
    if (::poll(&pfd, 1, 60 * 1000 /* 1 minute means the connection has died */) <= 0) {
        throw MB::ModbusException(MB::utils::Timeout);
    }

    std::vector<uint8_t> r(1024);

    auto size = ::recv(_sockfd, r.begin().base(), r.size(), 0);

    if (size == -1)
        throw MB::ModbusException(MB::utils::ProtocolError);
    else if (size == 0) {
        throw MB::ModbusException(MB::utils::ConnectionClosed);
    }

    r.resize(size); // Set vector to proper shape
    r.shrink_to_fit();

    if (r.size() < 7)
        throw MB::ModbusException(MB::utils::ProtocolError);

    const uint16_t resultMessageID =
        (static_cast<uint16_t>(r[0]) << 8) | static_cast<uint16_t>(r[1]);

    _messageID = resultMessageID;

    r.erase(r.begin(), r.begin() + 6);

    return MB::ModbusRequest::fromRaw(r);
}

MB::ModbusResponse Connection::awaitResponse() {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, this->_timeout));

    while (true) {
        uint8_t hdr[6]{};
        recvExact(this->_sockfd, hdr, sizeof(hdr), deadline);

        const uint16_t resultMessageID =
            (static_cast<uint16_t>(hdr[0]) << 8) | static_cast<uint16_t>(hdr[1]);
        const uint16_t mbapLength =
            (static_cast<uint16_t>(hdr[4]) << 8) | static_cast<uint16_t>(hdr[5]);

        if (mbapLength < 2 || mbapLength > 260) {
            throw MB::ModbusException(MB::utils::ProtocolError);
        }

        std::vector<uint8_t> payload(mbapLength);
        recvExact(this->_sockfd, payload.data(), payload.size(), deadline);

        if (resultMessageID != this->_messageID) {
            // Discard late/stale response from an earlier timed-out transaction
            continue;
        }

        if (MB::ModbusException::exist(payload))
            throw MB::ModbusException(payload);

        return MB::ModbusResponse::fromRaw(payload);
    }
}

Connection::Connection(Connection &&moved) noexcept {
    if (_sockfd != -1 && moved._sockfd != _sockfd)
        ::close(_sockfd);

    _sockfd       = moved._sockfd;
    _messageID    = moved._messageID;
    moved._sockfd = -1;
}

Connection Connection::with(std::string addr, int port) {
    auto sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock == -1)
        throw std::runtime_error("Cannot open socket, errno = " + std::to_string(errno));

    sockaddr_in server{};
    server.sin_family = AF_INET;
    server.sin_port   = ::htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, addr.c_str(), &server.sin_addr) != 1) {
        ::close(sock);
        throw std::runtime_error("Invalid IPv4 address: " + addr);
    }

    const int flags = ::fcntl(sock, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    }

    int rc = ::connect(sock, reinterpret_cast<struct sockaddr *>(&server), sizeof(server));
    if (rc < 0 && errno == EINPROGRESS) {
        pollfd pfd{};
        pfd.fd     = sock;
        pfd.events = POLLOUT;
        const int pr = ::poll(&pfd, 1, 2000);
        if (pr <= 0) {
            ::close(sock);
            throw std::runtime_error("Cannot connect within timeout, errno = " +
                                     std::to_string(pr == 0 ? ETIMEDOUT : errno));
        }
        int so_err     = 0;
        socklen_t len  = sizeof(so_err);
        if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &len) < 0 || so_err != 0) {
            ::close(sock);
            throw std::runtime_error("Cannot connect, errno = " +
                                     std::to_string(so_err != 0 ? so_err : errno));
        }
        rc = 0;
    } else if (rc < 0) {
        const int err = errno;
        ::close(sock);
        throw std::runtime_error("Cannot connect, errno = " + std::to_string(err));
    }

    if (flags >= 0) {
        ::fcntl(sock, F_SETFL, flags);
    }

    return Connection(sock);
}
