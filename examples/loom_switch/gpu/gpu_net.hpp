// Shared by gpu_net (the GPU's server) and gpu_net_peer (the other server): control connection, layout, pattern.
#pragma once
#include <arpa/inet.h>
#include <cstdint>
#include <cstdio>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
constexpr uint32_t NMAGIC = 0x47504e54;
constexpr uint64_t DATA = 64ULL << 20, GPUB = 4ULL << 20, STAGING = 1ULL << 20, PG = 4096;
struct NHello { uint32_t magic, ctid; uint64_t staging_va, data_ref, flag_ref, gpu_ref; };
struct Cmd { char op; uint64_t size, base, rounds; };      // L: rounds echoed, S: one stream, G: peer -> GPU memory, F: fill the peer's memory (the GPU reads it), C: its answer counters, Q: quit
struct Res { uint64_t bad, timeout; };
static inline uint64_t npat(uint64_t i, uint64_t s) { return (0x4c4f4f4d00000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); }
static inline bool wr_full(int fd, const void *p, size_t n) { auto c = static_cast<const char *>(p); while (n) { ssize_t k = ::write(fd, c, n); if (k <= 0) return false; c += k; n -= size_t(k); } return true; }
static inline bool rd_full(int fd, void *p, size_t n) { auto c = static_cast<char *>(p); while (n) { ssize_t k = ::read(fd, c, n); if (k <= 0) return false; c += k; n -= size_t(k); } return true; }
static inline int tcp(const std::string &ip, uint16_t port) {
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port); int one = 1, fd = -1;
    if (ip.empty()) {
        int l = ::socket(AF_INET, SOCK_STREAM, 0); ::setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)); a.sin_addr.s_addr = INADDR_ANY;
        if (::bind(l, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0 || ::listen(l, 1) < 0) return -1;
        fd = ::accept(l, nullptr, nullptr); ::close(l); return fd;
    }
    ::inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
    for (int i = 0; i < 300; i++) { fd = ::socket(AF_INET, SOCK_STREAM, 0); if (!::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a))) return fd; ::close(fd); usleep(100000); }
    return -1;
}
