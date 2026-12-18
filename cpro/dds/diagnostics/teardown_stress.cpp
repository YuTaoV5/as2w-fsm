// Read-only DDS subscription teardown stress for the header-only lifetime fix.
// Creates a subscription to rt/lowstate, waits for text traffic, then closes it
// while callbacks are still active. No publisher, no RPC, no device writes.
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>

using Clock = std::chrono::steady_clock;
using Low = unitree_hg::msg::dds_::LowState_;

int main(int argc, char** argv) {
    std::setbuf(stdout, nullptr);
    const int iterations = argc > 1 ? std::atoi(argv[1]) : 50;
    unitree::robot::ChannelFactory::Instance()->Init(0, "eth1");
    for (int i = 0; i < iterations; ++i) {
        auto count = std::make_shared<std::atomic<long long>>(0);
        {
            unitree::robot::ChannelSubscriber<Low> rx("rt/lowstate");
            rx.InitChannel([count](const void*) { count->fetch_add(1, std::memory_order_relaxed); }, 1);
            const auto deadline = Clock::now() + std::chrono::milliseconds(300);
            while (count->load(std::memory_order_relaxed) == 0 && Clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            // Vary the phase of CloseChannel relative to the callback thread.
            std::this_thread::sleep_for(std::chrono::microseconds((i * 137) % 1500));
            rx.CloseChannel();
        }
        if (i % 5 == 0)
            std::printf("iteration %d callbacks_seen=%lld\n", i, (long long)count->load(std::memory_order_relaxed));
    }
    std::printf("STRESS_PASS iterations=%d\n", iterations);
    return 0;
}
