/*
 * csrs - print the Loom switch's counter words of the U280 on this host (2026-10-28: where both-way traffic waits).
 *
 *   csrs [WORD ...]     one "word name value" line per word; without words the transmit / receive / ingress counters
 *   csrs WORD=VALUE     writes VALUE to the word first, then prints it as read back (2026-12-18: RX_CTL A/B, word 76)
 *
 * Read before and after a measured program, never while it runs (each read is an MMIO round trip); the counters run
 * since the card's setup, so the difference of two readings is what the program did.
 */
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>
#include <unistd.h>

#include <coyote/cThread.hpp>

#include "loom_switch.hpp"

using namespace loom_switch;

int main(int argc, char **argv) {
    const std::vector<std::pair<uint32_t, const char *>> dflt = {
        {CYC, "cycles"}, {TX_CTL, "tx_window"}, {TX_ACKS, "tx_acks"}, {TX_WINFULL, "tx_winfull"},
        {TX_REQWAIT, "tx_reqwait"}, {WR_WAIT_LOCAL, "wr_wait_local"}, {WR_WAIT_RDMA, "wr_wait_rdma"},
        {ING_BURSTS, "ing_bursts"}, {ING_DROPS, "ing_drops"}, {ING_PKT_RDMA, "ing_pkt_rdma"}, {ING_STORES, "ing_stores"},
        {RX_FIFO_FULL, "rx_fifo_full"}, {RX_BP, "rx_bp"}, {RX_FWD, "rx_fwd"}, {RX_DROP, "rx_drop"},
        {RX_MOVE, "rx_move"}, {RX_STARVE, "rx_starve"}, {RX_STALL, "rx_stall"}};
    std::vector<std::pair<uint32_t, const char *>> w;
    std::vector<std::pair<uint32_t, uint64_t>> wr;
    for (int i = 1; i < argc; i++) {
        char *e = nullptr;
        const uint32_t word = uint32_t(std::strtoul(argv[i], &e, 0));
        if (e && *e == '=') wr.push_back({word, std::strtoull(e + 1, nullptr, 0)});
        w.push_back({word, ""});
    }
    if (w.empty()) w = dflt;
    coyote::cThread t(0, getpid(), 0, nullptr, getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga");      // LOOM_DEV: the card
    for (const auto &[word, val] : wr) t.setCSR(val, word);
    for (const auto &[word, name] : w)
        printf("%u %s %lu\n", word, name, (unsigned long) t.getCSR(word));
    return 0;
}
