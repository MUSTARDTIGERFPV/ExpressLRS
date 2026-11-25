#pragma once
// Model of stock ExpressLRS (master f8700cab) MAVLink transport, for apples-to-apples comparison in linkemu.
//  - packet slots at the air rate; TLM ratio forced 1:2 => every odd slot is a downlink (telemetry) slot
//  - uplink slots alternate RC / DATA when a handset is present (NextPacketIsDataUl), all DATA without one
//  - payload per packet: 10 B (Full/8ch OTA) or 5 B (std OTA)
//  - StubbornSender: one CRSF-framed message (2 B header + <=62 B raw MAVLink) at a time, split into packages,
//    stop-and-wait: a package advances only if it arrived AND the next reverse-direction packet (the ack) arrived.
//    A single-package message needs one extra blank package (WAIT_UNTIL_NEXT_CONFIRM).
//  - RX: SITL bytes enter a 1024 B FIFO; serial reads stop when it is full, so the UART drops what doesn't fit.
//  - TX: reads USB only while its 1024 B buffer has room (lossless backpressure toward the GCS).
// Linkstats/sync packets are ignored (slightly favourable to stock).
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

struct StockDir
{
    // sender
    std::vector<uint8_t> msg; // current message bytes (header + data)
    size_t off = 0;           // bytes acked so far
    size_t inflight = 0;      // bytes in the package on the air
    bool blankPending = false;
    bool sentThisSlot = false, delivered = false;
    // receiver
    std::vector<uint8_t> rxMsg;
    std::deque<uint8_t> out; // delivered raw MAVLink bytes
    uint64_t pkgSent = 0, pkgResent = 0, msgs = 0;

    bool idle() const { return msg.empty(); }
    void load(std::vector<uint8_t> &&m)
    {
        msg = std::move(m);
        off = 0;
        blankPending = msg.size() <= 0; // set below by caller with package size
    }
};

class StockLink
{
public:
    StockLink(uint32_t rateHz, uint8_t pktBytes, bool handset) : rate(rateHz), B(pktBytes), handset(handset) {}
    uint32_t slotUs() const { return 1000000u / rate; }

    // serial ingress. returns bytes accepted (TX side may refuse = backpressure)
    void airIngress(const uint8_t *d, size_t n)
    {
        for (size_t i = 0; i < n; i++)
            if (rxFifo.size() < 1024) rxFifo.push_back(d[i]);
            else uartDropped++;
    }
    size_t gndIngressRoom() const { return 1024 - txFifo.size(); }
    void gndIngress(const uint8_t *d, size_t n) { for (size_t i = 0; i < n; i++) txFifo.push_back(d[i]); }
    size_t airEgress(uint8_t *d, size_t max) { return drain(up.out, d, max); }
    size_t gndEgress(uint8_t *d, size_t max) { return drain(down.out, d, max); }

    // one packet slot. lose(dirIsUp) decides loss
    template <typename L> void slot(L lose)
    {
        nonce++;
        refill(down, rxFifo);
        refill(up, txFifo);
        if (nonce & 1)
        {
            // downlink telemetry slot: carries a DataDl package + the ack (confirm) for uplink data
            bool ok = !lose(false);
            send(down, ok);
            ackFor(up, ok);
            airUs += 0;
        }
        else
        {
            // tx_main: if (NextPacketIsDataUl && DataUlSender.IsActive()) send data, NextPacketIsDataUl = false
            //          else send RC, NextPacketIsDataUl = true.  No handset => dontSendChannelData => always data
            bool dataSlot = !up.idle() && (!handset || nextIsData);
            if (handset) nextIsData = !dataSlot;
            bool ok = !lose(true);
            if (dataSlot) send(up, ok);
            ackFor(down, ok); // every uplink packet carries the downlink confirm bit
        }
    }
    void printStats(FILE *f, double t, uint64_t upOk, uint64_t upTot, uint64_t dnOk, uint64_t dnTot)
    {
        fprintf(f, "{\"t\":%.1f,\"upOk\":%llu,\"upTot\":%llu,\"downOk\":%llu,\"downTot\":%llu,\"dropped\":%llu,\"dnSent\":%llu,\"dnResent\":%llu,\"upSent\":%llu,\"upResent\":%llu}\n",
                t, (unsigned long long)upOk, (unsigned long long)upTot, (unsigned long long)dnOk, (unsigned long long)dnTot,
                (unsigned long long)(uartDropped), (unsigned long long)down.pkgSent, (unsigned long long)down.pkgResent,
                (unsigned long long)up.pkgSent, (unsigned long long)up.pkgResent);
        fflush(f);
    }
    uint64_t uartDropped = 0;
    StockDir up, down;

private:
    static size_t drain(std::deque<uint8_t> &q, uint8_t *d, size_t max)
    {
        size_t n = 0;
        while (n < max && !q.empty()) { d[n++] = q.front(); q.pop_front(); }
        return n;
    }
    void refill(StockDir &s, std::deque<uint8_t> &src)
    {
        if (!s.idle() || src.empty()) return;
        size_t n = src.size() < 62 ? src.size() : 62;
        std::vector<uint8_t> m;
        m.push_back(0xFD); // CRSF address byte (MSP_ELRS_MAVLINK_TLM / CRSF_ADDRESS_USB)
        m.push_back((uint8_t)n);
        for (size_t i = 0; i < n; i++) { m.push_back(src.front()); src.pop_front(); }
        s.msg = std::move(m);
        s.off = 0;
        s.inflight = 0;
        s.blankPending = (s.msg.size() <= B); // single package -> extra blank confirm round
    }
    void send(StockDir &s, bool ok)
    {
        if (s.idle()) return;
        size_t n = s.msg.size() - s.off;
        if (n > B) n = B;
        if (n == 0 && !s.blankPending) return;
        s.inflight = n;
        s.sentThisSlot = true;
        s.delivered = ok;
        s.pkgSent++;
        if (ok && s.rxMsg.size() == s.off) // receiver accepts the next expected package (dups ignored)
            s.rxMsg.insert(s.rxMsg.end(), s.msg.begin() + s.off, s.msg.begin() + s.off + n);
    }
    void ackFor(StockDir &s, bool ackArrived)
    {
        if (!s.sentThisSlot) return;
        s.sentThisSlot = false;
        if (!(s.delivered && ackArrived)) { s.pkgResent++; return; } // stop-and-wait: resend next time
        if (s.inflight == 0) s.blankPending = false;
        s.off += s.inflight;
        s.inflight = 0;
        if (s.off >= s.msg.size() && !s.blankPending)
        {
            // whole message delivered: strip the 2 B header
            for (size_t i = 2; i < s.rxMsg.size(); i++) s.out.push_back(s.rxMsg[i]);
            s.rxMsg.clear();
            s.msg.clear();
            s.msgs++;
        }
    }
    uint32_t rate;
    uint8_t B;
    bool handset;
    bool nextIsData = false;
    uint32_t nonce = 0;
    uint64_t airUs = 0;
    std::deque<uint8_t> rxFifo, txFifo;
};
