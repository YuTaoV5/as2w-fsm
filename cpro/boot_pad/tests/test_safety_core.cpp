// AS2-W CPRO offline safety-core tests (synthetic only).
// No DDS, no /dev/input access, no LowCmd, no mode RPC, no hardware writes.
#include "health_gate.hpp"
#include "nic_gate.hpp"
#include "pad_gate.hpp"  // only for the legacy pulse control comparison
#include "publisher_lease.hpp"
#include "supervisor.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <utility>
#include <vector>

using namespace cpro;

static int g_checks = 0;
static int g_failures = 0;
#define CHECK(expr)                                                        \
    do {                                                                   \
        ++g_checks;                                                        \
        if (!(expr)) {                                                     \
            ++g_failures;                                                  \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr);  \
        }                                                                  \
    } while (0)

static DataHealth::Report grade(DataHealth::Grade g) {
    DataHealth::Report r;
    r.grade = g;
    return r;
}

static Status ai_status() {
    Status s;
    s.owner = Owner::AI;
    s.fresh = s.stationary = s.centered = s.connected = s.exclusive = true;
    s.healthy = s.preflight = true;
    s.ai_damping = s.no_writer = s.modes_zero = true;
    for (float& q : s.calf) q = -2.75f;
    return s;
}

static Status low_status() {
    Status s = ai_status();
    s.owner = Owner::Low;
    s.ai_damping = false;
    s.no_writer = false;
    s.low_passive = true;
    return s;
}

static void test_chord_gate() {
    std::printf("[chord_gate]\n");
    const int axes[6] = {128, 127, 128, 0, 0, 127};
    constexpr uint32_t chord = (1u << 8) | (1u << 9);

    {
        ChordGate g;
        CHECK(!g.held(0, true, 0, axes));   // observed released first
        CHECK(g.armed());
        for (int64_t t = 10; t <= 5000; t += 10)
            CHECK(g.held(t, true, chord, axes)); // still held, still true (no timer)
        CHECK(!g.held(5010, true, chord | 2u, axes)); // any extra key -> reject
        CHECK(!g.armed());
        CHECK(!g.held(5020, true, chord, axes)); // still wrong since not released
        CHECK(!g.held(5030, true, 0, axes));
        CHECK(g.armed());
        CHECK(g.held(5040, true, chord, axes));
    }
    {
        ChordGate g;
        // Chord already down at first observation: never accepted until release.
        CHECK(!g.held(0, true, chord, axes));
        CHECK(!g.armed());
        for (int64_t t = 10; t <= 3000; t += 10) CHECK(!g.held(t, true, chord, axes));
        CHECK(!g.held(3010, true, 0, axes));
        CHECK(g.armed());
        CHECK(g.held(3020, true, chord, axes));
    }
    {
        ChordGate g;
        CHECK(!g.held(0, true, 0, axes));
        CHECK(g.held(10, true, chord, axes));
        CHECK(!g.held(20, false, chord, axes)); // disconnect -> disarm
        CHECK(!g.armed());
        // Reconnect with chord still down: no implicit rearm.
        for (int64_t t = 30; t <= 5000; t += 10) CHECK(!g.held(t, true, chord, axes));
        CHECK(!g.held(5010, true, 0, axes));
        CHECK(g.armed());
        CHECK(g.held(5020, true, chord, axes));
    }
    {
        ChordGate g;
        CHECK(!g.held(0, true, 0, axes));
        CHECK(g.held(10, true, chord, axes));
        CHECK(!g.held(62, true, chord, axes)); // 52 ms sample gap -> disarm
        CHECK(!g.armed());
        CHECK(!g.held(63, true, chord, axes));
    }
    {
        ChordGate g;
        int a[6] = {128, 127, 128, 0, 0, 127};
        CHECK(!g.held(0, true, 0, a));
        a[0] = 150; // left stick deflected, > 10.2 from 127.5
        CHECK(!g.held(10, true, chord, a));
        CHECK(!g.armed());
        a[0] = 128;
        a[3] = 10; // trigger outside neutral band
        CHECK(!g.held(20, true, 0, a));
        a[3] = 0;
        CHECK(!g.held(30, true, 0, a));
        CHECK(g.armed());
        CHECK(g.held(40, true, chord, a));
        a[4] = 10;
        CHECK(!g.held(50, true, chord, a));
        CHECK(!g.armed());
        a[4] = 0;
        CHECK(!g.held(60, true, 0, a));
        CHECK(g.held(70, true, chord, a));
        CHECK(!g.held(70, true, chord, a)); // non-increasing time -> reject
        CHECK(!g.armed());
    }
}

static void test_data_health() {
    std::printf("[data_health]\n");
    {
        DataHealth h;
        CHECK(h.observe(1000, 0, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(1001, 1, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(11000, 1, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(11001, 1, true, 0).grade == DataHealth::Grade::Degraded);
        CHECK(h.observe(50999, 1, true, 0).grade == DataHealth::Grade::Degraded);
        CHECK(h.observe(51001, 1, true, 0).grade == DataHealth::Grade::Lost);
        CHECK(h.lost());
        // A fresh advancing tick cannot clear the latch.
        CHECK(h.observe(52000, 2, true, 0).grade == DataHealth::Grade::Lost);
    }
    {
        DataHealth h;
        CHECK(h.observe(0, 0, false, 0).grade == DataHealth::Grade::Waiting);
        CHECK(h.observe(2000, 0, false, 0).grade == DataHealth::Grade::Waiting);
        CHECK(h.observe(4000, 1, true, 0).grade == DataHealth::Grade::Ok);
    }
    {
        DataHealth h;
        CHECK(h.observe(0, 0, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(2000, 1, true, 9999).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(4000, 2, true, 10000).grade == DataHealth::Grade::Degraded);
        CHECK(h.observe(6000, 3, true, 49999).grade == DataHealth::Grade::Degraded);
        CHECK(h.observe(8000, 4, true, 50000).grade == DataHealth::Grade::Lost);
        CHECK(h.observe(10000, 5, true, 0).grade == DataHealth::Grade::Lost);
    }
    {
        DataHealth h;
        CHECK(h.observe(0, 0, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(2000, 1, true, -1).grade == DataHealth::Grade::Lost);
        CHECK(h.observe(4000, 2, true, 0).grade == DataHealth::Grade::Lost);
    }
    {
        DataHealth h;
        CHECK(h.observe(0, 10, true, 0).grade == DataHealth::Grade::Ok);
        CHECK(h.observe(2000, 9, true, 0).grade == DataHealth::Grade::Lost);
    }
}

static void test_link_gate() {
    std::printf("[link_gate]\n");
    using State = LinkGate::State;
    const NicFact none{};
    const NicFact carrierOnly{true, true, false};
    const NicFact ready{true, true, true};

    {
        LinkGate g;
        std::vector<NicFact> f = {none, carrierOnly};
        CHECK(g.observe(0, f) == State::None); // carrier without robot IPv4 never chosen
        f[0] = ready;
        CHECK(g.observe(100, f) == State::Stabilizing);
        CHECK(g.observe(1099, f) == State::Stabilizing);
        CHECK(g.observe(1100, f) == State::Ready);
        CHECK(g.selected() == 0);
        CHECK(g.observe(2000, f) == State::Ready);
        f[0].carrier = false;
        CHECK(g.observe(3000, f) == State::Fault);
        CHECK(g.latched());
        f[0] = ready;
        CHECK(g.observe(10000, f) == State::Fault); // no silent recovery
    }
    {
        LinkGate g;
        std::vector<NicFact> f = {ready, none};
        CHECK(g.observe(0, f) == State::Stabilizing);
        CHECK(g.observe(500, f) == State::Stabilizing);
        f[0].carrier = false;
        CHECK(g.observe(600, f) == State::None);
        f[0] = ready;
        CHECK(g.observe(700, f) == State::Stabilizing); // qualification restarted
        CHECK(g.observe(1699, f) == State::Stabilizing);
        CHECK(g.observe(1700, f) == State::Ready);
    }
    {
        LinkGate g;
        std::vector<NicFact> f = {ready, ready};
        CHECK(g.observe(0, f) == State::Fault); // ambiguous -> fail closed
        f[1] = none;
        CHECK(g.observe(100, f) == State::Fault);
    }
    {
        LinkGate g;
        std::vector<NicFact> f = {ready, none};
        CHECK(g.observe(0, f) == State::Stabilizing);
        CHECK(g.observe(1000, f) == State::Ready);
        f[0] = none;
        f[1] = ready; // interface identity changed in one sample
        CHECK(g.observe(2000, f) == State::Fault);
    }
    {
        LinkGate g;
        std::vector<NicFact> f = {ready, none};
        CHECK(g.observe(0, f) == State::Stabilizing);
        CHECK(g.observe(1000, f) == State::Ready);
        CHECK(g.observe(1000, f) == State::Fault); // backward/equal time
    }
}

static void test_supervisor_roundtrip() {
    std::printf("[ownership_roundtrip]\n");
    OwnershipSupervisor sup;
    Status s = ai_status();
    const int axes[6] = {128, 127, 128, 0, 0, 127};
    constexpr uint32_t chord = (1u << 8) | (1u << 9);
    const auto good = grade(DataHealth::Grade::Ok);

    int64_t release_at = -1, start_at = -1, stop_at = -1, select_at = -1;
    int faults = 0;
    int requests = 0;
    bool saw_ai_again = false;

    for (int64_t t = 0; t <= 13000; t += 10) {
        uint32_t keys = 0;
        if (t >= 1000 && t < 3200) keys = chord;   // hand over to Low
        if (t >= 7000 && t < 9600) keys = chord;   // hand back to AI
        sup.observe_pad(t, true, keys, axes);
        if (t % 20 != 0) continue;
        const Request r = sup.step(t, s, true, good);
        if (r == Request::Wait) continue;
        ++requests;
        if (r == Request::Fault) {
            ++faults;
            continue;
        }
        if (r == Request::ReleaseAI) {
            release_at = t;
            s.owner = Owner::None;
            s.ai_damping = false;
            s.no_writer = true;
            s.modes_zero = true;
        } else if (r == Request::StartLow) {
            start_at = t;
            s = low_status();
        } else if (r == Request::StopLow) {
            stop_at = t;
            s.owner = Owner::None;
            s.low_passive = false;
            s.no_writer = true;
            s.modes_zero = true;
        } else if (r == Request::SelectAI) {
            select_at = t;
            s = ai_status();
            saw_ai_again = true;
        }
    }
    // Single timer: Guard counts 2 s from the first held sample. There is no
    // extra 2 s PadGate pulse stage in front of it.
    CHECK(release_at == 3000);
    CHECK(start_at == 5020);
    CHECK(stop_at == 9000);
    CHECK(select_at == 11020);
    CHECK(requests == 4);
    CHECK(faults == 0);
    CHECK(saw_ai_again);
    CHECK(sup.last_request() == Request::Wait);

    // Control: the unmodified legacy PadGate is a pulse generator with its own
    // 2000 ms timer. It emits one 10 ms pulse at 2500 (500 ms press prefix) and
    // is not a held-chord input for Guard. This is why the integration uses the
    // timer-free ChordGate and lets Guard own the only long-press timer.
    PadGate legacy;
    int64_t pulse_at = -1;
    for (int64_t t = 0; t <= 6000; t += 10) {
        const uint32_t k = (t < 500) ? 0 : chord;
        if (legacy.pulse(t, true, k, axes) && pulse_at < 0) pulse_at = t;
    }
    CHECK(pulse_at == 2500);
}

static void test_disconnect_and_health_block() {
    std::printf("[disconnect_and_health_gate]\n");
    const int axes[6] = {128, 127, 128, 0, 0, 127};
    constexpr uint32_t chord = (1u << 8) | (1u << 9);
    const auto good = grade(DataHealth::Grade::Ok);

    // Disconnect/reconnect while chord remains held: must release, then hold a
    // fresh 2000 ms. Also verifies the supervisor derives connected from pad.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        int64_t first_request = -1;
        for (int64_t t = 0; t <= 6000; t += 10) {
            const bool connected = !(t >= 500 && t < 1000);
            uint32_t keys = 0;
            if (t >= 500 && t < 2000) keys = chord;      // still held on reconnect
            else if (t >= 2500) keys = chord;             // fresh press after release
            sup.observe_pad(t, connected, keys, axes);
            if (t % 20 != 0) continue;
            const Request r = sup.step(t, s, true, good);
            if (r != Request::Wait) { first_request = t; break; }
        }
        CHECK(first_request == 4500); // 2500 + 2000, not earlier
    }

    // Pad disconnect during an in-flight Releasing transaction must fault even
    // if the adapter's facts.connected copy is stale-true.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        for (int64_t t = 0; t <= 3000; t += 10) {
            sup.observe_pad(t, true, (t >= 1000) ? chord : 0, axes);
            if (t % 20 != 0) continue;
            const Request r = sup.step(t, s, true, good);
            if (r == Request::ReleaseAI) {
                s.owner = Owner::None;
                s.ai_damping = false;
                s.no_writer = true;
                s.modes_zero = true;
            }
            if (t == 3000) CHECK(r == Request::ReleaseAI);
        }
        sup.observe_pad(3010, false, 0, axes); // disconnect; s.connected stays true
        CHECK(sup.step(3020, s, true, good) == Request::Fault);
        CHECK(sup.step(3040, s, true, good) == Request::Fault);
    }

    // Degraded data during the long press invalidates it. Because the Guard
    // disarms on invalid input, a chord still physically held after recovery is
    // not resumed: release and a fresh 2000 ms hold are required (fail-closed).
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        int64_t first_request = -1;
        for (int64_t t = 0; t <= 7000; t += 10) {
            uint32_t keys = 0;
            if (t >= 500 && t < 3900) keys = chord;
            else if (t >= 4500) keys = chord;
            sup.observe_pad(t, true, keys, axes);
            if (t % 20 != 0) continue;
            auto h = (t >= 1500 && t < 2500) ? grade(DataHealth::Grade::Degraded) : good;
            const Request r = sup.step(t, s, true, h);
            if (r != Request::Wait) { first_request = t; break; }
        }
        // Blocked at 2500, not accepted while still held; release at 3900,
        // fresh press at 4500 completes at 6500.
        CHECK(first_request == 6500);
    }

    // Link loss during the long press behaves the same way: no resumed chord.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        int64_t first_request = -1;
        for (int64_t t = 0; t <= 7000; t += 10) {
            uint32_t keys = 0;
            if (t >= 500 && t < 3900) keys = chord;
            else if (t >= 4500) keys = chord;
            sup.observe_pad(t, true, keys, axes);
            if (t % 20 != 0) continue;
            const bool link_ok = !(t >= 1500 && t < 2500);
            const Request r = sup.step(t, s, link_ok, good);
            if (r != Request::Wait) { first_request = t; break; }
        }
        CHECK(first_request == 6500);
    }

    // Caller stepping skips > 50 ms during hold: Guard's gap check invalidates
    // the hold; a chord that stays down is not resumed after the gap.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        int64_t first = -1;
        bool saw_release = false;
        for (int64_t t = 0; t <= 7500; t += 10) {
            uint32_t keys = 0;
            if (t >= 500 && t < 3900) keys = chord;
            else if (t >= 4500) keys = chord;
            sup.observe_pad(t, true, keys, axes);
            const bool step_due =
                (t <= 1000 && t % 20 == 0) ||
                (t >= 1060 && (t - 1060) % 20 == 0);
            if (!step_due) continue;
            const Request r = sup.step(t, s, true, good);
            if (r == Request::ReleaseAI && first < 0) {
                first = t;
                saw_release = true;
            }
        }
        CHECK(!saw_release || first == 6500);
        CHECK(first == 6500);
    }
}

static void test_fault_latches() {
    std::printf("[fault_latches]\n");
    const int axes[6] = {128, 127, 128, 0, 0, 127};
    constexpr uint32_t chord = (1u << 8) | (1u << 9);
    const auto good = grade(DataHealth::Grade::Ok);

    // Emergency while Idle: latched Fault, never a handover request later.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        s.emergency = true;
        for (int64_t t = 0; t <= 3000; t += 10) {
            sup.observe_pad(t, true, chord, axes);
            if (t % 20 == 0) CHECK(sup.step(t, s, true, good) == Request::Fault);
        }
        s.emergency = false;
        for (int64_t t = 3010; t <= 6000; t += 10) {
            sup.observe_pad(t, true, 0, axes);
            if (t % 20 == 0) CHECK(sup.step(t, s, true, good) == Request::Fault);
        }
    }
    // Data health lost while releasing: latched Fault.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        bool faulted = false;
        for (int64_t t = 0; t <= 4000; t += 10) {
            sup.observe_pad(t, true, (t >= 1000) ? chord : 0, axes);
            if (t % 20 != 0) continue;
            auto h = (t >= 3020) ? grade(DataHealth::Grade::Lost) : good;
            const Request r = sup.step(t, s, true, h);
            if (t == 3000) CHECK(r == Request::ReleaseAI);
            if (r == Request::ReleaseAI) {
                s.owner = Owner::None;
                s.ai_damping = false;
                s.no_writer = true;
                s.modes_zero = true;
            }
            if (r == Request::Fault) { faulted = true; break; }
        }
        CHECK(faulted);
        CHECK(sup.step(4020, s, true, good) == Request::Fault);
    }
    // Unexpected owner during Release transaction -> Fault.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        for (int64_t t = 0; t <= 3000; t += 20) {
            sup.observe_pad(t, true, (t >= 1000) ? chord : 0, axes);
            const Request r = sup.step(t, s, true, good);
            if (t == 3000) {
                CHECK(r == Request::ReleaseAI);
                s = low_status(); // old owner was supposed to release, instead Low became owner
            }
        }
        sup.observe_pad(3020, true, 0, axes);
        CHECK(sup.step(3020, s, true, good) == Request::Fault);
    }
    // Release request with no clear within 6 s -> Fault at first step past deadline.
    {
        OwnershipSupervisor sup;
        Status s = ai_status();
        int64_t fault_at = -1;
        for (int64_t t = 0; t <= 12000; t += 20) {
            sup.observe_pad(t, true, (t >= 1000) ? chord : 0, axes);
            const Request r = sup.step(t, s, true, good);
            if (t == 3000) {
                CHECK(r == Request::ReleaseAI);
                s.owner = Owner::None;
                s.ai_damping = false;
                s.modes_zero = false; // clear condition never satisfied
            } else if (r == Request::Fault && fault_at < 0) {
                fault_at = t;
                break;
            }
        }
        CHECK(fault_at == 9020); // deadline = 3000 + 6000, stale > deadline
    }
}

static void test_publisher_lease() {
    std::printf("[publisher_lease]\n");
    const std::string path = "/tmp/as2w_cpro_lease_test_" +
                             std::to_string(static_cast<long>(::getpid())) + ".lock";
    ::unlink(path.c_str());

    PublisherLease a;
    CHECK(!a.held());
    CHECK(a.acquire(path));
    CHECK(a.held());
    CHECK(a.acquire(path)); // idempotent on the same holder object

    {
        PublisherLease b;
        errno = 0;
        CHECK(!b.acquire(path));
        CHECK(!b.held());
        CHECK(errno == EWOULDBLOCK || errno == EAGAIN);
    }

    // Cross-process exclusion.
    {
        const pid_t pid = ::fork();
        CHECK(pid >= 0);
        if (pid == 0) {
            PublisherLease c;
            ::_exit(c.acquire(path) ? 2 : 0);
        }
        int status = 0;
        CHECK(::waitpid(pid, &status, 0) == pid);
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }

    a.release();
    CHECK(!a.held());

    // Second process holds; parent must be denied until the holder exits.
    // The child does not call release(), so this also exercises kernel release.
    int to_child[2], from_child[2];
    CHECK(::pipe(to_child) == 0);
    CHECK(::pipe(from_child) == 0);
    const pid_t pid = ::fork();
    CHECK(pid >= 0);
    if (pid == 0) {
        ::close(to_child[1]);
        ::close(from_child[0]);
        PublisherLease c;
        const bool got = c.acquire(path);
        const char m = got ? 'S' : 'F';
        if (::write(from_child[1], &m, 1) != 1) ::_exit(3);
        char ch = 0;
        (void)!::read(to_child[0], &ch, 1);
        ::_exit(got ? 0 : 4);
    }
    ::close(to_child[0]);
    ::close(from_child[1]);
    char m = 0;
    CHECK(::read(from_child[0], &m, 1) == 1);
    CHECK(m == 'S');
    CHECK(!a.acquire(path)); // child still alive and holding
    const char go = 'x';
    CHECK(::write(to_child[1], &go, 1) == 1);
    int status = 0;
    CHECK(::waitpid(pid, &status, 0) == pid);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    CHECK(a.acquire(path)); // lock released when holder exited
    a.release();
    ::close(to_child[1]);
    ::close(from_child[0]);
    ::unlink(path.c_str());
}

int main() {
    test_chord_gate();
    test_data_health();
    test_link_gate();
    test_supervisor_roundtrip();
    test_disconnect_and_health_block();
    test_fault_latches();
    test_publisher_lease();
    std::printf("safety_core checks=%d failures=%d %s\n", g_checks, g_failures,
                g_failures == 0 ? "PASS" : "FAIL");
    return g_failures == 0 ? 0 : 1;
}
