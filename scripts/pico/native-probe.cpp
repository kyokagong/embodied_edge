// Native C ABI diagnostic only: no device-control or byte-send calls.
#include <cstdint>
#include <cstddef>
#include "PXREARobotSDK.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
static_assert(sizeof(PXREAClientCallbackType) == 4);
static_assert(sizeof(PXREADevStateJson) == 16384);
static_assert(alignof(PXREADevStateJson) == 1);
static_assert(offsetof(PXREADevStateJson, stateJson) == 32);
static_assert(sizeof(PXREADevCustomMessage) == 48);
static_assert(alignof(PXREADevCustomMessage) == 8);
static_assert(offsetof(PXREADevCustomMessage, dataSize) == 32);
static_assert(offsetof(PXREADevCustomMessage, dataPtr) == 40);
namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
struct Context {
    std::atomic<unsigned> callbacks{0}, states{0}, rejected{0}, connects{0}, disconnects{0};
    std::string output;
    std::mutex mutex;
};
void callback(void* opaque, PXREAClientCallbackType type, int status, void* data) {
    auto& ctx = *static_cast<Context*>(opaque);
    std::lock_guard<std::mutex> guard(ctx.mutex);
    ++ctx.callbacks;
    std::printf("\ncallback type=%u status=%d", static_cast<unsigned>(type), status);
    if (type == PXREAServerConnect) ++ctx.connects;
    if (type == PXREAServerDisconnect) ++ctx.disconnects;
    if (type == PXREADeviceStateJson) {
        if (!data) { ++ctx.rejected; std::printf(" rejected=null"); }
        else {
            const auto* state = static_cast<const PXREADevStateJson*>(data);
            const size_t idlen = strnlen(state->devID, sizeof(state->devID));
            const size_t len = strnlen(state->stateJson, sizeof(state->stateJson));
            if (idlen == sizeof(state->devID) || len == sizeof(state->stateJson)) {
                ++ctx.rejected; std::printf(" rejected=missing_nul");
            } else {
                const unsigned number = ++ctx.states;
                std::printf(" device=%.*s json_bytes=%zu", static_cast<int>(idlen), state->devID, len);
                if (number <= 100) {
                    std::ofstream file(ctx.output + "/callback-" + std::to_string(number) + ".json", std::ios::binary);
                    file.write(state->stateJson, static_cast<std::streamsize>(len));
                }
            }
        }
    } else if (data && (type == PXREADeviceFind || type == PXREADeviceMissing || type == PXREADeviceConnect)) {
        const size_t len = strnlen(static_cast<const char*>(data), 32);
        if (len == 32) { ++ctx.rejected; std::printf(" rejected=device_id_unterminated"); }
        else std::printf(" device=%.*s", static_cast<int>(len), static_cast<const char*>(data));
    }
    std::printf("\n"); std::fflush(stdout);
}
}
int main(int argc, char** argv) {
    if (argc != 4) { std::fprintf(stderr, "usage: native-probe SDK_LIBRARY SECONDS OUTPUT_DIRECTORY\n"); return 2; }
    char* end = nullptr;
    const long seconds = std::strtol(argv[2], &end, 10);
    if (*end || seconds < 1 || seconds > 300) return 2;
    std::filesystem::create_directories(argv[3]);
    Context ctx; ctx.output = argv[3];
    void* library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    if (!library) { std::fprintf(stderr, "dlopen: %s\n", dlerror()); return 2; }
    auto init = reinterpret_cast<int(*)(void*, pfPXREAClientCallback, unsigned)>(dlsym(library, "PXREAInit"));
    auto deinit = reinterpret_cast<int(*)()>(dlsym(library, "PXREADeinit"));
    if (!init || !deinit) { std::fprintf(stderr, "required C ABI symbol absent\n"); return 2; }
    std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
    constexpr unsigned mask = PXREAServerConnect | PXREAServerDisconnect | PXREADeviceFind | PXREADeviceMissing | PXREADeviceConnect | PXREADeviceStateJson;
    std::printf("abi enum=4 state=16384 state_json_offset=32 custom=48\n");
    const int result = init(&ctx, callback, mask);
    std::printf("\nPXREAInit=%d (not proof of connection)\n", result); std::fflush(stdout);
    if (result != 0) return 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
    while (!stopping && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::printf("\nPXREADeinit starting\n"); std::fflush(stdout);
    const auto start = std::chrono::steady_clock::now();
    const int closed = deinit();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    std::printf("\nPXREADeinit=%d elapsed_ms=%lld\nsummary callbacks=%u server_connects=%u server_disconnects=%u state_packets=%u rejected=%u\n", closed, static_cast<long long>(elapsed), ctx.callbacks.load(), ctx.connects.load(), ctx.disconnects.load(), ctx.states.load(), ctx.rejected.load());
    return closed == 0 ? 0 : 1;
}
