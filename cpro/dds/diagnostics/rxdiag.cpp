// Read-only DDS receive-gap diagnostic for AS2-W CPRO.
// No LowCmd publisher, no RPC, no device writes.
//
// Subscribes rt/lowstate, records callback inter-arrival gaps > 5 ms, and in a
// second thread samples the NIC's rx_packets/rx_bytes via sysfs about every
// 1 ms. After the run each callback gap is matched to the NIC counter window:
// if NIC RX keeps moving at its normal rate while callbacks stop, the stall is
// after NIC receive completion (DDS delivery or user-space scheduling), not a
// carrier drop or absent RX packets during that window.
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace std::chrono;
using Low = unitree_hg::msg::dds_::LowState_;
using Clock = steady_clock;

static int64_t us() {
    return duration_cast<microseconds>(Clock::now().time_since_epoch()).count();
}

struct RxGap {
    int64_t start_us = 0, end_us = 0;
    uint32_t prev_tick = 0, tick = 0;
    unsigned long tick_delta = 0;
    bool backward = false;
};

struct Sample {
    int64_t t_us;
    unsigned long long packets;
    unsigned long long bytes;
    unsigned long long errors;
    unsigned long long dropped;
};

static bool read_u64(int fd, unsigned long long* out) {
    char buf[64];
    const ssize_t n = ::pread(fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) return false;
    buf[n] = 0;
    char* end = nullptr;
    *out = std::strtoull(buf, &end, 10);
    return end != buf;
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: rxdiag NIC SECONDS\n");
        return 2;
    }
    const std::string nic = argv[1];
    const int sec = std::atoi(argv[2]);
    if (sec < 1 || sec > 300) return 2;

    unitree::robot::ChannelFactory::Instance()->Init(0, nic.c_str());

    std::atomic<long long> last_us{0};
    std::atomic<unsigned> last_tick{0};
    std::atomic<long long> callbacks{0}, repeats{0}, forward_jumps{0}, backward_ticks{0};
    std::atomic<long long> gaps5{0}, gaps10{0}, gaps20{0}, max_gap_us{0};
    std::mutex gaps_mutex;
    std::vector<RxGap> gaps;

    unitree::robot::ChannelSubscriber<Low> rx("rt/lowstate");
    rx.InitChannel([&](const void* msg) {
        const auto now = us();
        const auto& s = *static_cast<const Low*>(msg);
        const uint32_t k = static_cast<uint32_t>(s.tick());
        const long long prev = last_us.exchange(now, std::memory_order_acq_rel);
        const uint32_t old = last_tick.exchange(k, std::memory_order_acq_rel);
        if (prev > 0) {
            const long long d = now - prev;
            long long oldmax = max_gap_us.load(std::memory_order_relaxed);
            while (d > oldmax && !max_gap_us.compare_exchange_weak(oldmax, d)) {}
            if (k == old) ++repeats;
            if (k < old) ++backward_ticks;
            if (k > old && static_cast<uint32_t>(k - old) > 1u) ++forward_jumps;
            if (d >= 5000) {
                ++gaps5;
                if (d >= 10000) ++gaps10;
                if (d >= 20000) ++gaps20;
                std::lock_guard<std::mutex> lk(gaps_mutex);
                gaps.push_back({prev, now, old, k,
                                k >= old ? static_cast<unsigned long>(k - old)
                                         : static_cast<unsigned long>(old - k),
                                k < old});
            }
        }
        ++callbacks;
    }, 1);

    const std::string base = "/sys/class/net/" + nic + "/statistics/";
    const int f_pkts = ::open((base + "rx_packets").c_str(), O_RDONLY | O_CLOEXEC);
    const int f_bytes = ::open((base + "rx_bytes").c_str(), O_RDONLY | O_CLOEXEC);
    const int f_err = ::open((base + "rx_errors").c_str(), O_RDONLY | O_CLOEXEC);
    const int f_drop = ::open((base + "rx_dropped").c_str(), O_RDONLY | O_CLOEXEC);
    if (f_pkts < 0 || f_bytes < 0 || f_err < 0 || f_drop < 0) {
        std::fprintf(stderr, "cannot open sysfs counters\n");
        return 3;
    }

    const int64_t begin_us = us();
    const int64_t end_us = begin_us + static_cast<int64_t>(sec) * 1000000LL;
    std::vector<Sample> samples;
    samples.reserve(static_cast<size_t>(sec) * 1300);

    std::thread mon([&] {
        auto next = Clock::now();
        int64_t late_total_us = 0;
        long long late_max_us = 0;
        while (true) {
            const auto now = Clock::now();
            if (now >= Clock::time_point(microseconds(end_us))) break;
            const auto w0 = us();
            unsigned long long pkts = 0, bytes = 0, err = 0, drop = 0;
            read_u64(f_pkts, &pkts);
            read_u64(f_bytes, &bytes);
            read_u64(f_err, &err);
            read_u64(f_drop, &drop);
            const auto w1 = us();
            samples.push_back({(w0 + w1) / 2, pkts, bytes, err, drop});
            const long long late = w0 - duration_cast<microseconds>(next.time_since_epoch()).count();
            if (late > 0) {
                late_total_us += late;
                if (late > late_max_us) late_max_us = late;
            }
            next += microseconds(1000);
            // Do not replay a backlog of missed sample slots.
            const auto after = Clock::now();
            if (after > next + milliseconds(2)) next = after;
            std::this_thread::sleep_until(next);
        }
        std::printf("monitor samples=%zu late_max_us=%lld late_total_us=%lld\n",
                    samples.size(), late_max_us, (long long)late_total_us);
    });
    mon.join();
    const int64_t finished_us = us();
    rx.CloseChannel();

    unsigned long long p0 = 0, p1 = 0, b0 = 0, b1 = 0, e0 = 0, e1 = 0, d0 = 0, d1 = 0;
    if (samples.size() >= 2) {
        p0 = samples.front().packets; p1 = samples.back().packets;
        b0 = samples.front().bytes; b1 = samples.back().bytes;
        e0 = samples.front().errors; e1 = samples.back().errors;
        d0 = samples.front().dropped; d1 = samples.back().dropped;
    }
    std::printf("duration_s=%d callbacks=%lld repeats=%lld forward_jumps=%lld backward_ticks=%lld\n",
                sec, callbacks.load(), repeats.load(), forward_jumps.load(), backward_ticks.load());
    std::printf("gap>=5ms=%lld gap>=10ms=%lld gap>=20ms=%lld max_gap_us=%lld\n",
                gaps5.load(), gaps10.load(), gaps20.load(), max_gap_us.load());
    std::printf("rx_delta_packets=%llu rx_delta_bytes=%llu rx_errors=%llu->%llu rx_dropped=%llu->%llu\n",
                p1 - p0, b1 - b0, e0, e1, d0, d1);
    std::printf("window_us=%lld monitor_rate_hz=%.1f\n", (long long)(finished_us - begin_us),
                samples.empty() ? 0.0 : samples.size() * 1e6 / (samples.back().t_us - samples.front().t_us));

    std::sort(gaps.begin(), gaps.end(), [](const RxGap& a, const RxGap& b) {
        return (a.end_us - a.start_us) > (b.end_us - b.start_us);
    });
    auto less_t = [](const Sample& s, int64_t t) { return s.t_us < t; };
    for (size_t i = 0; i < gaps.size() && i < 20; ++i) {
        const RxGap& g = gaps[i];
        const auto it0 = std::lower_bound(samples.begin(), samples.end(), g.start_us, less_t);
        const auto it1 = std::lower_bound(samples.begin(), samples.end(), g.end_us, less_t);
        const Sample* a = it0 == samples.begin() ? &samples.front() : &*(it0 - 1);
        const Sample* b = it1 == samples.end() ? &samples.back() : &*it1;
        const unsigned long long dp = b->packets - a->packets;
        const unsigned long long db = b->bytes - a->bytes;
        std::printf("GAP#%zu start_ms=%.3f gap_us=%lld prev_tick=%u tick=%u tick_delta=%lu backward=%d "
                    "rx_window_ms=%.2f rx_pkts_delta=%llu rx_bytes_delta=%llu\n",
                    i, (g.start_us - begin_us) / 1000.0, (long long)(g.end_us - g.start_us),
                    g.prev_tick, g.tick, g.tick_delta, g.backward ? 1 : 0,
                    (b->t_us - a->t_us) / 1000.0, dp, db);
    }

    unsigned long long gap_pkts = 0, gap_bytes = 0;
    long long gap_window_us = 0;
    for (const RxGap& g : gaps) {
        const auto it0 = std::lower_bound(samples.begin(), samples.end(), g.start_us, less_t);
        const auto it1 = std::lower_bound(samples.begin(), samples.end(), g.end_us, less_t);
        const Sample* a = it0 == samples.begin() ? &samples.front() : &*(it0 - 1);
        const Sample* b = it1 == samples.end() ? &samples.back() : &*it1;
        gap_pkts += b->packets - a->packets;
        gap_bytes += b->bytes - a->bytes;
        gap_window_us += b->t_us - a->t_us;
    }
    const double total_ms = (samples.back().t_us - samples.front().t_us) / 1000.0;
    const double gap_ms = gap_window_us / 1000.0;
    std::printf("gap_windows_total_ms=%.3f rx_pkts_in_gaps=%llu rx_bytes_in_gaps=%llu "
                "avg_pkts_per_ms_in_gaps=%.3f avg_bytes_per_ms_in_gaps=%.1f\n",
                gap_ms, gap_pkts, gap_bytes,
                gap_ms > 0 ? gap_pkts / gap_ms : 0.0,
                gap_ms > 0 ? gap_bytes / gap_ms : 0.0);
    std::printf("whole_run_avg_pkts_per_ms=%.3f avg_bytes_per_ms=%.1f\n",
                total_ms > 0 ? (p1 - p0) / total_ms : 0.0,
                total_ms > 0 ? (b1 - b0) / total_ms : 0.0);
    return callbacks.load() > 0 ? 0 : 1;
}
