// Metadata only. Thread-local nonblocking sockets never wait on the recorder.
#pragma once
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <time.h>
#include <atomic>
#include <cstdio>
#include <cstdint>
#include <initializer_list>
namespace openarm_trace {
inline int64_t now() noexcept {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}
// Each call site owns a serial counter, so a missing datagram is detectable.
inline void event(const char *stage, std::atomic<uint64_t> &serial, int64_t when,
                  std::initializer_list<int64_t> fields) noexcept {
    struct Sender {
        int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        sockaddr_in target{};
        Sender() { target.sin_family=AF_INET; target.sin_addr.s_addr=htonl(INADDR_LOOPBACK); target.sin_port=htons(39571); }
        ~Sender() { if(fd >= 0) close(fd); }
    };
    static thread_local Sender s;
    if(s.fd < 0) return;
    char buf[512];
    int len = snprintf(buf, sizeof(buf), "[\"%s\",%lld,%d,%llu",stage,(long long)when,getpid(),
                       (unsigned long long)(serial.fetch_add(1, std::memory_order_relaxed)+1));
    for(auto field : fields) {
        if(len<0 || len+28 >= (int)sizeof(buf)) return;
        len += snprintf(buf+len,sizeof(buf)-len,",%lld",(long long)field);
    }
    buf[len++]=']';
    sendto(s.fd,buf,len,MSG_DONTWAIT|MSG_NOSIGNAL,(sockaddr*)&s.target,sizeof(s.target));
}
}
