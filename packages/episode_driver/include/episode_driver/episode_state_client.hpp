#pragma once

// 从厂商 episode_app.cpp 提取只读接口与 TCP 协议；不包含运动接口和示例 main。
// 协议保持一致：8 字节大端正文长度 + UTF-8 JSON，每个请求新建一次连接。
#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace episode {
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace detail {
#ifdef _WIN32
using SocketHandle = SOCKET;
constexpr SocketHandle invalid_socket = INVALID_SOCKET;
inline int last_error() { return WSAGetLastError(); }
inline bool interrupted(int error) { return error == WSAEINTR; }
inline bool pending(int error) {
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEALREADY;
}
inline void close_socket(SocketHandle fd) { closesocket(fd); }
#else
using SocketHandle = int;
constexpr SocketHandle invalid_socket = -1;
inline int last_error() { return errno; }
inline bool interrupted(int error) { return error == EINTR; }
inline bool pending(int error) {
    return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS || error == EALREADY;
}
inline void close_socket(SocketHandle fd) { close(fd); }
#endif

[[noreturn]] inline void network_error(const std::string& stage, int error) {
    throw std::runtime_error(stage + " failed (socket error " + std::to_string(error) + ")");
}

// 构造时初始化 Windows 网络库，析构时清理；Linux 不需要这一步。
class NetworkRuntime {
public:
    NetworkRuntime() {
#ifdef _WIN32
        WSADATA data{};
        const int error = WSAStartup(MAKEWORD(2, 2), &data);
        if (error != 0) network_error("WSAStartup", error);
#endif
    }
    ~NetworkRuntime() {
#ifdef _WIN32
        WSACleanup();
#endif
    }
    NetworkRuntime(const NetworkRuntime&) = delete;
    NetworkRuntime& operator=(const NetworkRuntime&) = delete;
};

// 无论正常返回还是抛异常，都关闭连接。
class Socket {
public:
    Socket() : fd_(socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)) {
        if (fd_ == invalid_socket) network_error("socket", last_error());
#ifdef _WIN32
        u_long enabled = 1;
        const bool failed = ioctlsocket(fd_, FIONBIO, &enabled) != 0;
#else
        const int flags = fcntl(fd_, F_GETFL, 0);
        const bool failed = flags < 0 || fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0;
#endif
        if (failed) {
            const int error = last_error();
            close_socket(fd_);
            network_error("nonblocking socket", error);
        }
    }
    ~Socket() { close_socket(fd_); }
    SocketHandle get() const { return fd_; }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
private:
    SocketHandle fd_;
};

inline int socket_error(SocketHandle fd) {
    int error = 0;
#ifdef _WIN32
    int size = sizeof(error);
    const int result = getsockopt(fd, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&error), &size);
#else
    socklen_t size = sizeof(error);
    const int result = getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size);
#endif
    if (result != 0) network_error("getsockopt", last_error());
    return error;
}

// 同一请求共用 deadline；对方零碎地发数据，也不能无限延长等待。
inline void wait_ready(SocketHandle fd, bool writing, Clock::time_point deadline,
                       const std::string& stage) {
    for (;;) {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
        if (remaining.count() <= 0) throw std::runtime_error("timeout during " + stage);
        timeval timeout{};
        timeout.tv_sec = static_cast<long>(remaining.count() / 1000000);
        timeout.tv_usec = static_cast<long>(remaining.count() % 1000000);
        fd_set ready, errors;
#ifndef _WIN32
        if (fd >= FD_SETSIZE) throw std::runtime_error("socket exceeds select FD_SETSIZE");
#endif
        FD_ZERO(&ready);
        FD_ZERO(&errors);
        FD_SET(fd, &ready);
        FD_SET(fd, &errors);
#ifdef _WIN32
        const int nfds = 0; // Windows 的 select 忽略此参数。
#else
        const int nfds = fd + 1;
#endif
        const int result = select(nfds, writing ? nullptr : &ready,
                                  writing ? &ready : nullptr, &errors, &timeout);
        if (result < 0) {
            const int error = last_error();
            if (interrupted(error)) continue;
            network_error(stage, error);
        }
        if (result == 0 || Clock::now() >= deadline)
            throw std::runtime_error("timeout during " + stage);
        if (FD_ISSET(fd, &errors)) network_error(stage, socket_error(fd));
        if (FD_ISSET(fd, &ready)) return;
    }
}

inline void send_all(SocketHandle fd, const char* data, std::size_t size,
                     Clock::time_point deadline) {
    std::size_t sent = 0;
    while (sent < size) {
        wait_ready(fd, true, deadline, "send");
#ifdef MSG_NOSIGNAL
        constexpr int flags = MSG_NOSIGNAL;
#else
        constexpr int flags = 0;
#endif
        const int count = static_cast<int>(send(fd, data + sent, static_cast<int>(size - sent), flags));
        if (count < 0) {
            const int error = last_error();
            if (pending(error) || interrupted(error)) continue;
            network_error("send", error);
        }
        if (count == 0) throw std::runtime_error("peer closed during send");
        sent += static_cast<std::size_t>(count);
    }
}

inline void recv_all(SocketHandle fd, char* data, std::size_t size,
                     Clock::time_point deadline, const std::string& stage) {
    std::size_t received = 0;
    while (received < size) {
        wait_ready(fd, false, deadline, stage);
        const int count = static_cast<int>(recv(fd, data + received, static_cast<int>(size - received), 0));
        if (count < 0) {
            const int error = last_error();
            if (pending(error) || interrupted(error)) continue;
            network_error(stage, error);
        }
        if (count == 0) throw std::runtime_error("peer closed during " + stage);
        received += static_cast<std::size_t>(count);
    }
}
} // namespace detail

class EpisodeStateClient {
private:
    detail::NetworkRuntime runtime_;
    sockaddr_in address_{};
    int timeout_ms_;

public:
    EpisodeStateClient(const std::string& ip = "127.0.0.1", int port = 12345,
                       int timeout_ms = 3000) : timeout_ms_(timeout_ms) {
        if (port < 1 || port > 65535 || timeout_ms < 1 || timeout_ms > 600000)
            throw std::invalid_argument("invalid port or timeout_ms");
        address_.sin_family = AF_INET;
        address_.sin_port = htons(static_cast<unsigned short>(port));
        // 明确只支持 IPv4 字面地址，避免 DNS 解析绕过请求超时。
        if (inet_pton(AF_INET, ip.c_str(), &address_.sin_addr) != 1)
            throw std::invalid_argument("IP must be numeric IPv4, e.g. 127.0.0.1 (not localhost)");
    }

    // 这两个请求的 action/params 与厂商 SDK 一致。
    json get_motor_angles() {
        json command;
        command["action"] = "get_motor_angles";
        return send_command(command);
    }

    json get_pose(const std::string& rotation_order = "xyz") {
        if (rotation_order != "xyz")
            throw std::invalid_argument("day1 reader only supports xyz pose");
        json command;
        command["action"] = "get_pose";
        command["params"] = rotation_order;
        return send_command(command);
    }

    // Python None 在标准 JSON 中是 null；不能把缺失值当成 0。
    static std::vector<double> six_numbers(const json& result) {
        if (result.is_null()) throw std::runtime_error("invalid state: null (Python None)");
        if (!result.is_array() || result.size() != 6)
            throw std::runtime_error("invalid state: expected an array of 6 numbers");
        std::vector<double> values;
        for (const auto& item : result) {
            if (!item.is_number())
                throw std::runtime_error("invalid state: null or non-numeric element");
            const double value = item.get<double>();
            if (!std::isfinite(value)) throw std::runtime_error("invalid state: non-finite number");
            values.push_back(value);
        }
        return values;
    }

private:
    // 私有发送函数只由上面两个只读接口调用，没有运动入口。
    json send_command(const json& command) {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
        detail::Socket socket;
        const auto fd = socket.get();
        if (connect(fd, reinterpret_cast<const sockaddr*>(&address_), sizeof(address_)) != 0) {
            const int error = detail::last_error();
            if (!detail::pending(error)) detail::network_error("connect", error);
            detail::wait_ready(fd, true, deadline, "connect");
            const int connection_error = detail::socket_error(fd);
            if (connection_error != 0) detail::network_error("connect", connection_error);
        }

        const std::string data = command.dump();
        // 直接生成大端字节，等效于厂商 htonll 后发送整数的内存。
        std::array<char, 8> header{};
        const auto length = static_cast<std::uint64_t>(data.size());
        for (int i = 0; i < 8; ++i)
            header[i] = static_cast<char>((length >> (56 - i * 8)) & 0xff);
        detail::send_all(fd, header.data(), header.size(), deadline);
        detail::send_all(fd, data.data(), data.size(), deadline);

        detail::recv_all(fd, header.data(), header.size(), deadline, "response header");
        std::uint64_t response_length = 0;
        for (unsigned char byte : header) response_length = (response_length << 8) | byte;
        if (response_length == 0 || response_length > 65536)
            throw std::runtime_error("invalid response length (must be 1..65536 bytes)");
        std::string response_data(static_cast<std::size_t>(response_length), '\0');
        detail::recv_all(fd, response_data.data(), response_data.size(), deadline, "response body");
        return json::parse(response_data);
    }
};
} // namespace episode
