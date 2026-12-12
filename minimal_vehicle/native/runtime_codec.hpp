#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace minimal_vehicle::native::runtime {
using Bytes=std::vector<std::uint8_t>;
inline constexpr std::size_t header_size=28, max_elements=1'000'000;
inline std::uint64_t checksum(const Bytes& bytes) {
    std::uint64_t value=14695981039346656037ull;
    for(std::size_t i=0;i<bytes.size();++i) value=(value^((i>=20 && i<28)?0:bytes[i]))*1099511628211ull;
    return value;
}
inline void store(Bytes& bytes,std::size_t offset,std::uint64_t value,unsigned width) {
    for(unsigned i=0;i<width;++i) bytes.at(offset+i)=static_cast<std::uint8_t>(value>>(8*i));
}
inline std::uint64_t integer(const Bytes& bytes,std::size_t offset,unsigned width) {
    if(offset>bytes.size() || width>bytes.size()-offset) throw std::invalid_argument("truncated runtime integer");
    std::uint64_t value=0;for(unsigned i=0;i<width;++i) value|=std::uint64_t(bytes[offset+i])<<(8*i);return value;
}
template<class T,class=void> struct member_fields:std::false_type{};
template<class T> struct member_fields<T,std::void_t<decltype(std::declval<T&>().runtime_fields(std::declval<class Writer&>()))>>:std::true_type{};

class Writer {
public:
    explicit Writer(std::size_t budget):budget_(budget) {}
    template<class... T> void operator()(const T&... values) { (write(values),...); }
    void append(const std::uint8_t* value,std::size_t count) {
        if(count>budget_-bytes_.size()) throw std::length_error("runtime snapshot byte budget");
        if(count) bytes_.insert(bytes_.end(),value,value+count);
    }
    Bytes finish() && { return std::move(bytes_); }
private:
    struct Node { std::uint64_t id;std::type_index type; };
    Bytes bytes_;std::size_t budget_;
    std::unordered_map<const void*,Node> nodes_;
    template<class T> std::enable_if_t<std::is_integral_v<T>> write(T value) {
        if constexpr(std::is_same_v<T,bool>) { const std::uint8_t bit=value?1:0;append(&bit,1); }
        else { static_assert(sizeof(T)<=8);std::uint64_t bits=static_cast<std::uint64_t>(value);
            std::uint8_t output[8];for(unsigned i=0;i<sizeof(T);++i) output[i]=bits>>(8*i);append(output,sizeof(T)); }
    }
    template<class T> std::enable_if_t<std::is_enum_v<T>> write(T value) { write(static_cast<std::underlying_type_t<T>>(value)); }
    void write(double value) {
        if(!std::isfinite(value)) throw std::invalid_argument("nonfinite runtime field");
        std::uint64_t bits;std::memcpy(&bits,&value,8);write(bits);
    }
    void write(const std::string& value) { write(std::uint64_t(value.size()));append(reinterpret_cast<const std::uint8_t*>(value.data()),value.size()); }
    template<class T> void write(const std::optional<T>& value) { write(value.has_value());if(value) write(*value); }
    template<class T> void sequence(const T& value) {
        if(value.size()>max_elements) throw std::length_error("runtime collection count");
        write(std::uint64_t(value.size()));for(const auto& item:value) write(item);
    }
    template<class T> void write(const std::vector<T>& value) { sequence(value); }
    void write(const Bytes& value) { write(std::uint64_t(value.size()));append(value.data(),value.size()); }
    template<class T> void write(const std::deque<T>& value) { sequence(value); }
    template<class T,class C> void write(const std::set<T,C>& value) { sequence(value); }
    template<class K,class V,class C> void write(const std::map<K,V,C>& value) {
        sequence_map(value);
    }
    template<class K,class V,class H,class E> void write(const std::unordered_map<K,V,H,E>& value) { sequence_map(value); }
    template<class M> void sequence_map(const M& value) {
        if(value.size()>max_elements) throw std::length_error("runtime map count");
        write(std::uint64_t(value.size()));
        std::vector<std::pair<Bytes,const typename M::value_type*>> entries;entries.reserve(value.size());
        std::size_t minimum=0;
        for(const auto& item:value) {
            Writer key(budget_-bytes_.size());key(item.first);auto encoded=std::move(key).finish();
            if(encoded.size()>budget_-bytes_.size()-minimum) throw std::length_error("runtime map budget");
            minimum+=encoded.size();entries.emplace_back(std::move(encoded),&item);
        }
        std::sort(entries.begin(),entries.end(),[](const auto& a,const auto& b){return a.first<b.first;});
        for(const auto& entry:entries) {append(entry.first.data(),entry.first.size());write(entry.second->second);}
    }
    template<class T> void write(const std::shared_ptr<T>& value) {
        using Plain=std::remove_const_t<T>;
        if(!value) {write(std::uint64_t(0));return;}
        const auto found=nodes_.find(value.get());
        if(found!=nodes_.end()) {
            if(found->second.type!=std::type_index(typeid(Plain))) throw std::invalid_argument("runtime shared alias type");
            write(found->second.id*2);return;
        }
        if(nodes_.size()>=max_elements) throw std::length_error("runtime shared object count");
        const auto id=std::uint64_t(nodes_.size()+1);nodes_.emplace(value.get(),Node{id,typeid(Plain)});
        write(id*2+1);write(*value);
    }
    template<class T> std::enable_if_t<!std::is_integral_v<T> && !std::is_enum_v<T>> write(const T& value) {
        if constexpr(member_fields<T>::value) const_cast<T&>(value).runtime_fields(*this);
        else runtime_fields(*this,const_cast<T&>(value)); // ADL adapters for existing public value types.
    }
};

class Reader {
public:
    explicit Reader(const Bytes& bytes,std::size_t budget):bytes_(bytes),memory_(budget<=std::numeric_limits<std::size_t>::max()/4?budget*4:budget) {
        if(bytes.size()>budget) throw std::length_error("runtime input budget");
    }
    template<class... T> void operator()(T&... values) { (read(values),...); }
    void done() const {if(offset_!=bytes_.size()) throw std::invalid_argument("runtime unused tail");}
private:
    struct Node {std::shared_ptr<void> object;std::type_index type;};
    const Bytes& bytes_;std::size_t offset_=0,memory_;
    std::map<std::uint64_t,Node> nodes_;
    void charge(std::size_t count,std::size_t width) {
        if(width && count>memory_/width) throw std::length_error("runtime allocation budget");
        memory_-=count*width;
    }
    std::size_t count() {
        std::uint64_t n;read(n);
        if(n>max_elements || n>bytes_.size()-offset_) throw std::invalid_argument("runtime collection bounds");
        return static_cast<std::size_t>(n);
    }
    template<class T> std::enable_if_t<std::is_integral_v<T>> read(T& value) {
        if constexpr(std::is_same_v<T,bool>) {
            const auto n=integer(bytes_,offset_,1);++offset_;if(n>1) throw std::invalid_argument("runtime bool");value=n;
        } else {static_assert(sizeof(T)<=8);value=static_cast<T>(integer(bytes_,offset_,sizeof(T)));offset_+=sizeof(T);}
    }
    template<class T> std::enable_if_t<std::is_enum_v<T>> read(T& value) {std::underlying_type_t<T> n;read(n);value=static_cast<T>(n);}
    void read(double& value) {std::uint64_t bits;read(bits);std::memcpy(&value,&bits,8);if(!std::isfinite(value)) throw std::invalid_argument("nonfinite runtime field");}
    void read(std::string& value) {
        const auto n=count();charge(n+1,1);value.assign(reinterpret_cast<const char*>(bytes_.data()+offset_),n);offset_+=n;
    }
    template<class T> void read(std::optional<T>& value) {bool present;read(present);if(present){T next{};read(next);value=std::move(next);}else value.reset();}
    template<class T> void read(std::vector<T>& value) {
        const auto n=count();charge(n,sizeof(T));value.resize(n);for(auto& item:value) read(item);
    }
    void read(Bytes& value) {
        std::uint64_t n;read(n);if(n>bytes_.size()-offset_)throw std::invalid_argument("runtime byte array bounds");
        charge(static_cast<std::size_t>(n),1);value.assign(bytes_.begin()+offset_,bytes_.begin()+offset_+n);offset_+=n;
    }
    template<class T> void read(std::deque<T>& value) {const auto n=count();charge(n,sizeof(T));for(std::size_t i=0;i<n;++i){T item{};read(item);value.push_back(std::move(item));}}
    template<class T,class C> void read(std::set<T,C>& value) {
        const auto n=count();charge(n,sizeof(T)+4*sizeof(void*));for(std::size_t i=0;i<n;++i){T item{};read(item);if(!value.insert(std::move(item)).second)throw std::invalid_argument("duplicate runtime set member");}
    }
    template<class M> void read_map(M& value) {
        const auto n=count();charge(n,sizeof(typename M::value_type)+4*sizeof(void*));
        for(std::size_t i=0;i<n;++i){typename M::key_type key{};typename M::mapped_type item{};read(key);read(item);if(!value.emplace(std::move(key),std::move(item)).second)throw std::invalid_argument("duplicate runtime map member");}
    }
    template<class K,class V,class C> void read(std::map<K,V,C>& value) {read_map(value);}
    template<class K,class V,class H,class E> void read(std::unordered_map<K,V,H,E>& value) {read_map(value);}
    template<class T> void read(std::shared_ptr<T>& value) {
        using Plain=std::remove_const_t<T>;std::uint64_t tag;read(tag);if(!tag){value.reset();return;}
        const auto id=tag/2;
        if(!(tag&1)) {
            const auto node=nodes_.find(id);if(node==nodes_.end() || node->second.type!=std::type_index(typeid(Plain)))throw std::invalid_argument("invalid runtime shared reference");
            value=std::static_pointer_cast<Plain>(node->second.object);return;
        }
        if(id!=nodes_.size()+1 || nodes_.size()>=max_elements)throw std::invalid_argument("runtime shared object order");
        charge(1,sizeof(Plain)+4*sizeof(void*));auto object=std::make_shared<Plain>();nodes_.emplace(id,Node{object,typeid(Plain)});read(*object);value=std::move(object);
    }
    template<class T> std::enable_if_t<!std::is_integral_v<T> && !std::is_enum_v<T>> read(T& value) {
        if constexpr(member_fields<T>::value) value.runtime_fields(*this);
        else runtime_fields(*this,value);
    }
};

template<class F> Bytes encode(const std::string& magic,std::size_t budget,F fields) {
    if(magic.size()!=8 || budget<header_size) throw std::length_error("runtime header budget");
    Writer writer(budget-header_size);fields(writer);auto payload=std::move(writer).finish();
    Bytes result(magic.begin(),magic.end());result.resize(header_size);result.insert(result.end(),payload.begin(),payload.end());
    store(result,8,1,4);store(result,12,result.size(),8);store(result,20,checksum(result),8);return result;
}
template<class F> void decode(const Bytes& bytes,const std::string& magic,std::size_t budget,F fields) {
    if(bytes.size()>budget) throw std::length_error("runtime input byte budget");
    if(bytes.size()<header_size || magic.size()!=8 || !std::equal(magic.begin(),magic.end(),bytes.begin())
        || integer(bytes,8,4)!=1 || integer(bytes,12,8)!=bytes.size() || integer(bytes,20,8)!=checksum(bytes))
        throw std::invalid_argument("runtime envelope/checksum");
    Bytes payload(bytes.begin()+header_size,bytes.end());Reader reader(payload,budget);fields(reader);reader.done();
}
} // namespace minimal_vehicle::native::runtime
