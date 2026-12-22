// Diagnostic for the Go1 SDK's receive path. Loopback only, no command objects.
#include <unitree_legged_sdk/udp.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstddef>
#include <iostream>

using namespace UNITREE_LEGGED_SDK;

int main() {
    // Bind the peer first so ICMP port errors cannot mask a transmission.
    int fd = socket(AF_INET, SOCK_DGRAM|SOCK_NONBLOCK, 0);
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    peer.sin_port = htons(39122);
    if (fd < 0 || bind(fd, reinterpret_cast<sockaddr*>(&peer), sizeof(peer))) return 2;
    UDP channel(39121, "127.0.0.1", 39122, LOW_CMD_LENGTH, LOW_STATE_LENGTH);
    LowState state{};
    for (int i=0; i<100; ++i) {
        channel.Recv();
        channel.GetRecv(state);
        usleep(2000);
    }
    char byte;
    const auto n = recv(fd, &byte, 1, MSG_DONTWAIT);
    if (n >= 0 || errno != EAGAIN) return 3;
    std::cout << "receive_calls=100 peer_datagrams=0 command_bytes=" << LOW_CMD_LENGTH
              << " state_bytes=" << LOW_STATE_LENGTH
              << " expanded_bytes=" << sizeof(state)
              << " bandwidth_offset=" << offsetof(LowState,bandWidth)
              << " expanded_soc_offset=" << offsetof(LowState,bms)+offsetof(BmsState,SOC)
              << " expanded_tick_offset=" << offsetof(LowState,tick) << "\n";
    close(fd);
}
