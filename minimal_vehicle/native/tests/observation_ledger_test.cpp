#include "humble/observation_ledger.hpp"

#include <iostream>
#include <stdexcept>

using namespace minimal_vehicle::native;

void check_full_drain() {
    ObservationLedger ledger("owner");
    const auto append = [&] {
        auto& entry = ledger.begin(175000);
        entry.payload.resize(175000, 42);
        ledger.finish(true);
    };
    for (int i = 0; i < 8; ++i) append();
    const auto batch = ledger.drain();
    append();
    if (batch.find(R"("last_sequence":8,)") == std::string::npos ||
        batch != ledger.drain() || !ledger.acknowledge(8) ||
        ledger.drain().find(R"("first_sequence":9,)") == std::string::npos)
        throw std::runtime_error("drain must seal all ready observations and defer later arrivals");
}

int main() {
    check_full_drain();
    ObservationBytes large(legacy_limit+1,7),record;
    record.reserve(large.size()+1024);
    encode_observation(record,1,"{}",large,{1},{1},4);
    if (decode_observation(record).scan!=large) throw std::runtime_error("lost terrain bytes");
    try {
        encode_observation(record,1,"{}",large,{1},{1},3);
        throw std::runtime_error("v3 size changed");
    } catch (const std::length_error&) {}
    const ObservationBytes sweep{0,1,2,3,255}, odom{2}, mount{3};
    for (unsigned version : {1,2,3,4}) {
        ObservationLedger ledger("owner");
        auto& entry = ledger.begin(4096);
        encode_observation(entry.payload,entry.sequence,"{}",sweep,odom,mount,version);
        const auto decoded = decode_observation(entry.payload);
        if (decoded.version != version || decoded.sequence != 1 || decoded.metadata != "{}" ||
            decoded.scan != sweep || decoded.odom != odom || decoded.laser != mount)
            throw std::runtime_error("observation roundtrip");
        if (version >= 3) {
            for (std::size_t i=0; i<entry.payload.size(); ++i) {
                auto bad = entry.payload;
                bad[i] ^= 1;
                try { decode_observation(bad); }
                catch (const std::invalid_argument&) { continue; }
                throw std::runtime_error("corrupt sealed record accepted");
            }
        }
        ledger.finish(true);
        auto sealed = ledger.drain();
        if (sealed != ledger.drain() || ledger.completed()!=1 || !ledger.acknowledge(1))
            throw std::runtime_error("unstable ledger");
        try { ledger.begin(ObservationLedger::max_record_bytes+1); }
        catch (const std::length_error&) {
            if (ledger.cut_ready() && ledger.assigned()==1) continue;
        }
        throw std::runtime_error("oversize changed watermark");
    }
    std::cout << "observation v1/v2/v3/v4, seal, capacity and watermark passed\n";
}
