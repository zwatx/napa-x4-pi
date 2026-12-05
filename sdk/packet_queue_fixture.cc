#undef NDEBUG
#include "packets.h"
#include <cassert>

int main() {
    int pipe_fd[2];
    assert(pipe2(pipe_fd, O_NONBLOCK) == 0);
    {
        Packets writer(pipe_fd[1]);
        const uint8_t payload[] = {3, 7, 9};
        writer.OnVideoData(payload, sizeof(payload), 42, 0, 0);
        writer.finish();
        assert(!writer.failure());
        int64_t header[3];
        uint8_t received[3];
        assert(read(pipe_fd[0], header, sizeof(header)) == sizeof(header));
        assert(header[0] == 3 && header[1] == 42 && header[2] > 0);
        assert(read(pipe_fd[0], received, sizeof(received)) == sizeof(received));
        assert(received[0] == 3 && received[1] == 7 && received[2] == 9);
    }
    close(pipe_fd[0]);
    assert(pipe2(pipe_fd, O_NONBLOCK) == 0);
    {
        Packets writer(pipe_fd[1]);
        std::vector<uint8_t> payload(200000);
        for (int i = 0; i < 30; ++i) writer.OnVideoData(payload.data(), payload.size(), i, 0, 0);
        writer.finish();
        assert(writer.failure());
    }
    close(pipe_fd[0]);
    assert(pipe2(pipe_fd, O_NONBLOCK) == 0);
    {
        Packets writer(pipe_fd[1]);
        std::vector<uint8_t> payload(8 * 1024 * 1024);
        writer.OnVideoData(payload.data(), payload.size(), 0, 0, 0);
        writer.finish();
        assert(writer.failure());
    }
    close(pipe_fd[0]);
}
