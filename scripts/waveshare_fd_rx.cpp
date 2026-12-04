#include <array>
#include <charconv>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <time.h>

#include "controlcanfd.h"

namespace {
volatile std::sig_atomic_t stop_requested = 0;

void stop(int)
{
    stop_requested = 1;
}

bool parse_uint(const char *text, UINT &value)
{
    const char *end = text + std::strlen(text);
    const auto result = std::from_chars(text, end, value);
    return result.ec == std::errc{} && result.ptr == end;
}

int fail(const char *operation)
{
    std::fprintf(stderr, "%s failed\n", operation);
    return 1;
}

int receive(DEVICE_HANDLE device, UINT index, UINT arbitration, UINT data)
{
    if (ZCAN_SetAbitBaud(device, index, arbitration) != STATUS_OK)
        return fail("ZCAN_SetAbitBaud");
    if (ZCAN_SetDbitBaud(device, index, data) != STATUS_OK)
        return fail("ZCAN_SetDbitBaud");

    ZCAN_CHANNEL_INIT_CONFIG config{};
    config.can_type = TYPE_CANFD;
    config.canfd.acc_mask = 0xFFFFFFFFU;
    config.canfd.filter = 1;
    config.canfd.mode = 1; // Vendor API listen-only mode.
    const auto channel = ZCAN_InitCAN(device, index, &config);
    if (!channel)
        return fail("ZCAN_InitCAN");

    int result = 0;
    if (ZCAN_StartCAN(channel) != STATUS_OK) {
        result = fail("ZCAN_StartCAN");
    } else {
        const std::array<unsigned, 16> dlc_lengths{
            0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
        };
        std::array<ZCAN_ReceiveFD_Data, 128> batch{};
        while (!stop_requested) {
            const UINT count = ZCAN_ReceiveFD(channel, batch.data(), batch.size(), 0);
            if (count > batch.size()) {
                result = fail("ZCAN_ReceiveFD");
                break;
            }
            if (count == 0) {
                const timespec delay{0, 2'000'000};
                nanosleep(&delay, nullptr);
                continue;
            }
            for (UINT i = 0; i < count; ++i) {
                const auto &entry = batch[i];
                const auto &frame = entry.frame;
                unsigned dlc = 0;
                while (dlc < dlc_lengths.size() && dlc_lengths[dlc] != frame.len)
                    ++dlc;
                if (dlc == dlc_lengths.size()) {
                    std::fprintf(stderr, "Invalid CAN FD length %u\n", unsigned(frame.len));
                    continue;
                }
                std::printf("timestamp_us=%llu id=%0*X dlc=%u len=%u flags=%02X data=",
                            static_cast<unsigned long long>(entry.timestamp),
                            IS_EFF(frame.can_id) ? 8 : 3, GET_ID(frame.can_id),
                            dlc, unsigned(frame.len), unsigned(frame.flags));
                for (unsigned j = 0; j < frame.len; ++j)
                    std::printf("%02X", unsigned(frame.data[j]));
                std::putchar('\n');
            }
        }
    }
    if (ZCAN_ResetCAN(channel) != STATUS_OK)
        result = fail("ZCAN_ResetCAN");
    return result;
}
}

int main(int argc, char **argv)
{
    const bool probe = argc == 2 && std::strcmp(argv[1], "--probe") == 0;
    UINT channel = 0;
    UINT arbitration = 0;
    UINT data = 0;
    if (!probe && (argc != 4 || !parse_uint(argv[1], channel) || channel > 1 ||
                   !parse_uint(argv[2], arbitration) || arbitration == 0 ||
                   !parse_uint(argv[3], data) || data < arbitration)) {
        std::fprintf(stderr, "Usage: %s --probe | CHANNEL ARBITRATION_BPS DATA_BPS\n", argv[0]);
        return 2;
    }

    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    const auto device = ZCAN_OpenDevice(USBCANFD_200U, 0, 0);
    if (!device)
        return fail("ZCAN_OpenDevice");

    int result = 0;
    if (probe)
        std::puts("USB device opened");
    else if (!stop_requested)
        result = receive(device, channel, arbitration, data);
    if (ZCAN_CloseDevice(device) != STATUS_OK)
        result = fail("ZCAN_CloseDevice");
    return result;
}
