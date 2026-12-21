#pragma once

#include "../observation_limits.hpp"
#include <openssl/sha.h>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace minimal_vehicle::native {
using ObservationBytes = std::vector<std::uint8_t>;

inline std::string observation_hex(const unsigned char* data, std::size_t size) {
    constexpr char digits[] = "0123456789abcdef";
    std::string result;
    result.reserve(size * 2);
    for (std::size_t i = 0; i < size; ++i) {
        result.push_back(digits[data[i] >> 4]);
        result.push_back(digits[data[i] & 15]);
    }
    return result;
}
inline std::string observation_digest(const ObservationBytes& value) {
    unsigned char digest[SHA256_DIGEST_LENGTH];
    SHA256(value.data(), value.size(), digest);
    return observation_hex(digest, sizeof digest);
}
inline std::string observation_text(const std::string& text) {
    std::ostringstream out;
    out << '"';
    for (const unsigned char ch : text) {
        if (ch == '"' || ch == '\\') out << '\\' << static_cast<char>(ch);
        else if (ch < 32 || ch >= 127) {
            constexpr char digits[] = "0123456789abcdef";
            out << "\\u00" << digits[ch >> 4] << digits[ch & 15];
        } else out << static_cast<char>(ch);
    }
    out << '"';
    return out.str();
}
inline void observation_integer(ObservationBytes& out, std::uint64_t value, unsigned bytes) {
    for (unsigned i = 0; i < bytes; ++i) out.push_back(static_cast<std::uint8_t>(value >> (i * 8)));
}
inline void encode_observation(ObservationBytes& out, std::uint64_t sequence,
                               const std::string& metadata, const ObservationBytes& scan,
                               const ObservationBytes& odom, const ObservationBytes& laser, unsigned version=1) {
    //Compatible v1/v2 store LaserScan. In v3 the same slot holds the entire
    // CompensatedSweep CDR, including projection. Seal all fields together.
    if (version < 1 || version > 4 || !sequence || metadata.empty() || metadata.size() > 8192 ||
        scan.empty() || odom.empty() || laser.empty()) throw std::invalid_argument("record fields");
    const std::size_t size = (version >= 3 ? SHA256_DIGEST_LENGTH : 0) + 8 + 4 + 8 + 4 * 4 + metadata.size() + scan.size() + odom.size() + laser.size();
    if (size > out.capacity() || size > (version==4 ? observation_limit : legacy_limit)) throw std::length_error("observation reservation exceeded");
    out.clear();
    for (const auto ch : std::string("MVOBSRC\0", 8)) out.push_back(ch);
    observation_integer(out, version, 4);
    observation_integer(out, sequence, 8);
    for (auto count : {metadata.size(), scan.size(), odom.size(), laser.size()}) observation_integer(out, count, 4);
    out.insert(out.end(), metadata.begin(), metadata.end());
    for (const auto* input : {&scan, &odom, &laser}) out.insert(out.end(), input->begin(), input->end());
    if (version >= 3) {
        unsigned char digest[SHA256_DIGEST_LENGTH];
        SHA256(out.data(), out.size(), digest);
        out.insert(out.end(), digest, digest + sizeof digest);
    }
}

// One native gate owns this bounded volatile outbox. Only the upper journal
// writer may acknowledge after its file and directory synchronization succeeds.
class ObservationLedger {
public:
    static constexpr std::size_t max_records = 4096, max_bytes = observation_limit;
    static constexpr std::size_t max_record_bytes = observation_limit;
    explicit ObservationLedger(std::string owner) : owner_(std::move(owner)) {}
    struct Entry { std::uint64_t sequence; ObservationBytes payload; bool ready = false; };

    Entry& begin(std::size_t reservation) {
        if (poisoned_ || in_flight_) throw std::logic_error("journal owner is not clean");
        if (assigned_ == std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("source sequence exhausted");
        if (reservation > max_record_bytes || entries_.size() >= max_records || reservation > max_bytes - bytes_)
            throw std::length_error("native observation outbox capacity");
        Entry entry{assigned_ + 1, {}, false};
        entry.payload.reserve(reservation);  // Allocation precedes assignment and SDK mutation.
        if (entry.payload.capacity() > max_bytes - bytes_) throw std::length_error("observation allocation capacity");
        entries_.push_back(std::move(entry));
        bytes_ += entries_.back().payload.capacity();
        ++assigned_;
        in_flight_ = true;
        return entries_.back();
    }
    void finish(bool clean) {
        auto& entry = entries_.back();
        if (!in_flight_ || entry.payload.empty()) throw std::logic_error("missing observation outcome");
        entry.ready = true;
        in_flight_ = false;
        if (clean && !poisoned_ && entry.sequence == completed_ + 1) completed_ = entry.sequence;
        else poisoned_ = true;
    }
    void restore_frontier(std::uint64_t watermark, const std::string& stream_owner = {}) {
        if (assigned_ || !entries_.empty() || in_flight_ || poisoned_) throw std::logic_error("restore needs empty ledger");
        if (!stream_owner.empty()) owner_ = stream_owner;
        assigned_ = completed_ = acked_ = watermark;
    }
    void replay_completed(std::uint64_t sequence) {
        if (!cut_ready() || !entries_.empty() || assigned_ == std::numeric_limits<std::uint64_t>::max()
            || sequence != assigned_ + 1) throw std::logic_error("noncontiguous replay frontier");
        assigned_ = completed_ = acked_ = sequence;  // Already synchronized by the sole journal writer.
    }
    void poison() noexcept { poisoned_ = true; }
    bool cut_ready() const noexcept { return !poisoned_ && !in_flight_ && completed_ == assigned_; }
    std::uint64_t assigned() const noexcept { return assigned_; }
    std::uint64_t completed() const noexcept { return completed_; }
    std::uint64_t acked() const noexcept { return acked_; }
    bool poisoned() const noexcept { return poisoned_; }
    const std::string& owner() const noexcept { return owner_; }

    std::string drain() {
        if (!sealed_.empty()) return sealed_;
        std::ostringstream records;
        ObservationBytes proof;
        // Seal the complete ready prefix under the owner lock. New observations
        // remain queued until this exact snapshot has been acknowledged.
        std::size_t count = 0;
        std::uint64_t first = 0, last = 0;
        for (const auto& entry : entries_) {
            if (!entry.ready) break;
            if (count++) records << ',';
            if (!first) first = entry.sequence;
            last = entry.sequence;
            records << "{\"sequence\":" << entry.sequence << ",\"payload_hex\":\""
                    << observation_hex(entry.payload.data(), entry.payload.size()) << "\"}";
            observation_integer(proof, entry.sequence, 8);
            observation_integer(proof, entry.payload.size(), 4);
            proof.insert(proof.end(), entry.payload.begin(), entry.payload.end());
        }
        std::ostringstream out;
        out << "{\"version\":1,\"owner_id\":" << observation_text(owner_)
            << ",\"first_sequence\":" << first << ",\"last_sequence\":" << last
            << ",\"batch_sha256\":\"" << observation_digest(proof) << "\",\"records\":[" << records.str() << "]}";
        if (count) {
            sealed_ = out.str();
            sealed_last_ = last;
            return sealed_;
        }
        return out.str();
    }
    bool acknowledge(std::uint64_t sequence) {
        if (sequence <= acked_) return true;
        if (sealed_.empty() || sequence != sealed_last_) return false;
        while (!entries_.empty() && entries_.front().sequence <= sequence) {
            bytes_ -= entries_.front().payload.capacity();
            entries_.pop_front();
        }
        acked_ = sequence;
        sealed_.clear(); sealed_last_ = 0;
        return true;
    }
private:
    std::string owner_, sealed_;
    std::deque<Entry> entries_;
    std::size_t bytes_ = 0;
    std::uint64_t assigned_ = 0, completed_ = 0, acked_ = 0, sealed_last_ = 0;
    bool poisoned_ = false, in_flight_ = false;
};
inline ObservationBytes observation_unhex(const std::string& text, std::size_t maximum) {
    if (text.size() % 2 || text.size() / 2 > maximum) throw std::invalid_argument("invalid hex bounds");
    auto digit = [](char c) -> unsigned {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        throw std::invalid_argument("noncanonical hex");
    };
    ObservationBytes value; value.reserve(text.size()/2);
    for (std::size_t i=0; i<text.size(); i+=2) value.push_back((digit(text[i])<<4)|digit(text[i+1]));
    return value;
}
struct DecodedObservation { unsigned version; std::uint64_t sequence; std::string metadata; ObservationBytes scan, odom, laser; };
inline DecodedObservation decode_observation(const ObservationBytes& payload) {
    if (payload.size() < 36 || payload.size() > ObservationLedger::max_record_bytes
        || std::string(payload.begin(),payload.begin()+8) != std::string("MVOBSRC\0",8))
        throw std::invalid_argument("observation envelope");
    std::size_t offset=8;
    auto integer=[&](unsigned count) {
        if (count > payload.size()-offset) throw std::invalid_argument("truncated record");
        std::uint64_t value=0;
        for(unsigned i=0;i<count;++i) value|=static_cast<std::uint64_t>(payload[offset++])<<(i*8);
        return value;
    };
    //Compatible: original v1 observations use the identity odometry frame.
    DecodedObservation result;
    result.version = integer(4);
    if(result.version!=1 && result.version!=2 && result.version!=3 && result.version!=4) throw std::invalid_argument("record version");
    if(result.version<4 && payload.size()>legacy_limit) throw std::invalid_argument("legacy record size");
    result.sequence=integer(8);
    const auto m=integer(4), s=integer(4), o=integer(4), l=integer(4);
    const auto trailer = result.version >= 3 ? SHA256_DIGEST_LENGTH : 0;
    if(!result.sequence || !m || m>8192 || !s || !o || !l || m+s+o+l+trailer != payload.size()-offset)
        throw std::invalid_argument("record lengths");
    if (trailer) {
        unsigned char digest[SHA256_DIGEST_LENGTH];
        const auto size = payload.size() - trailer;
        SHA256(payload.data(), size, digest);
        if (std::memcmp(digest, payload.data()+size, trailer)) throw std::invalid_argument("record digest");
    }
    result.metadata.assign(payload.begin()+offset,payload.begin()+offset+m);offset+=m;
    for(auto pair : {std::make_pair(&result.scan,s),std::make_pair(&result.odom,o),std::make_pair(&result.laser,l)}) {
        pair.first->assign(payload.begin()+offset,payload.begin()+offset+pair.second);offset+=pair.second;
    }
    return result;
}
}  // namespace minimal_vehicle::native
