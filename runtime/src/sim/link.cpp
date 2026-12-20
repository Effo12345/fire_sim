#include "sim/link.hpp"

#include <stdexcept>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace fire_sim::link {
namespace {
constexpr std::size_t kHeader = 8;
constexpr std::size_t kMaxMessage = 1 << 20;

#ifdef _WIN32
using Handle = SOCKET;
using Length = int;

void start() {
    static const int started = [] {
        WSADATA data;
        return WSAStartup(MAKEWORD(2, 2), &data);
    }();
    (void)started;
}

void closeSocket(Handle handle) {
    closesocket(handle);
}

bool wouldWait() {
    return WSAGetLastError() == WSAEWOULDBLOCK;
}

void dontWait(Handle handle) {
    u_long on = 1;
    ioctlsocket(handle, FIONBIO, &on);
}

constexpr int kFlags = 0;
#else
using Handle = int;
using Length = socklen_t;

void start() {}

void closeSocket(Handle handle) {
    ::close(handle);
}

bool wouldWait() {
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}

// Child processes must not keep the socket open either
void dontWait(Handle handle) {
    fcntl(handle, F_SETFL, fcntl(handle, F_GETFL) | O_NONBLOCK);
    fcntl(handle, F_SETFD, FD_CLOEXEC);
}

#ifdef MSG_NOSIGNAL
constexpr int kFlags = MSG_NOSIGNAL;
#else
constexpr int kFlags = 0;
#endif
#endif

sockaddr_in loopback(std::uint16_t port) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    return address;
}
} // namespace

//================================ Connection ===============================//

Connection::Connection(std::intptr_t handle) : handle_(handle) {
    if (!open()) {
        return;
    }

    const auto socket = static_cast<Handle>(handle_);
    const int on = 1;
    dontWait(socket);
    setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char *>(&on), sizeof on);
#ifdef SO_NOSIGPIPE
    setsockopt(socket, SOL_SOCKET, SO_NOSIGPIPE, reinterpret_cast<const char *>(&on), sizeof on);
#endif
}

Connection::~Connection() {
    close();
}

void Connection::close() {
    if (open()) {
        closeSocket(static_cast<Handle>(handle_));
        handle_ = -1;
    }
}

std::intptr_t Connection::connect(std::uint16_t port) {
    start();

    const auto socket = ::socket(AF_INET, SOCK_STREAM, 0);
    const sockaddr_in address = loopback(port);
    if (::connect(socket, reinterpret_cast<const sockaddr *>(&address), sizeof address) != 0) {
        closeSocket(socket);
        return -1;
    }

    return static_cast<std::intptr_t>(socket);
}

void Connection::queue(Kind kind, const std::string &bytes) {
    if (!open()) {
        return;
    }

    const std::uint32_t header[2] = {static_cast<std::uint32_t>(kind), static_cast<std::uint32_t>(bytes.size())};
    out_.append(reinterpret_cast<const char *>(header), kHeader);
    out_ += bytes;
}

void Connection::flush() {
    std::size_t sent = 0;

    while (open() && sent < out_.size()) {
        const auto n = ::send(static_cast<Handle>(handle_), out_.data() + sent, static_cast<Length>(out_.size() - sent),
                              kFlags);
        if (n > 0) {
            sent += static_cast<std::size_t>(n);
        } else if (wouldWait()) {
            break;
        } else {
            close();
        }
    }

    out_.erase(0, sent);
}

bool Connection::receive(Message &message) {
    char buffer[16384];

    while (open()) {
        const auto n = ::recv(static_cast<Handle>(handle_), buffer, sizeof buffer, 0);
        if (n > 0) {
            in_.append(buffer, static_cast<std::size_t>(n));
            continue;
        }

        if (n == 0 || !wouldWait()) {
            close();
        }
        break;
    }

    if (in_.size() < kHeader) {
        return false;
    }

    std::uint32_t header[2];
    std::memcpy(header, in_.data(), kHeader);
    if (header[1] > kMaxMessage) {
        in_.clear();
        close();
        return false;
    }

    if (in_.size() < kHeader + header[1]) {
        return false;
    }

    message.kind = static_cast<Kind>(header[0]);
    message.bytes = in_.substr(kHeader, header[1]);
    in_.erase(0, kHeader + header[1]);

    return true;
}

//================================= Listener ================================//

Listener::Listener() {
    start();

    const auto socket = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address = loopback(0);
    Length length = sizeof address;
    if (::bind(socket, reinterpret_cast<const sockaddr *>(&address), sizeof address) != 0 ||
        ::listen(socket, 4) != 0 || ::getsockname(socket, reinterpret_cast<sockaddr *>(&address), &length) != 0) {
        closeSocket(socket);
        throw std::runtime_error("can't open a local connection for the viewer");
    }

    dontWait(socket);
    handle_ = static_cast<std::intptr_t>(socket);
    port_ = ntohs(address.sin_port);
}

Listener::~Listener() {
    closeSocket(static_cast<Handle>(handle_));
}

std::intptr_t Listener::accept() {
    const auto socket = ::accept(static_cast<Handle>(handle_), nullptr, nullptr);

    return socket == static_cast<Handle>(-1) ? -1 : static_cast<std::intptr_t>(socket);
}

} // namespace fire_sim::link
