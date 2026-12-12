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
// 逐字节计算校验值，计算时将头部校验字段视为零。
inline std::uint64_t checksum(const Bytes& bytes) {
    std::uint64_t value=14695981039346656037ull;
    for(std::size_t i=0;i<bytes.size();++i) value=(value^((i>=20 && i<28)?0:bytes[i]))*1099511628211ull;
    return value;
}
// 按指定宽度和小端序覆盖缓冲区中的整数字段。
inline void store(Bytes& bytes,std::size_t offset,std::uint64_t value,unsigned width) {
    for(unsigned i=0;i<width;++i) bytes.at(offset+i)=static_cast<std::uint8_t>(value>>(8*i));
}
// 检查剩余长度后按小端序读取指定宽度的整数。
inline std::uint64_t integer(const Bytes& bytes,std::size_t offset,unsigned width) {
    if(offset>bytes.size() || width>bytes.size()-offset) throw std::invalid_argument("truncated runtime integer");
    std::uint64_t value=0;for(unsigned i=0;i<width;++i) value|=std::uint64_t(bytes[offset+i])<<(8*i);return value;
}
template<class T,class=void> struct member_fields:std::false_type{};
template<class T> struct member_fields<T,std::void_t<decltype(std::declval<T&>().runtime_fields(std::declval<class Writer&>()))>>:std::true_type{};

class Writer {
public:
    // 设置本次归档允许写入的最大字节数。
    explicit Writer(std::size_t budget):budget_(budget) {}
    // 按传入顺序依次编码各字段。
    template<class... T> void operator()(const T&... values) { (write(values),...); }
    // 检查剩余预算后追加原始字节。
    void append(const std::uint8_t* value,std::size_t count) {
        if(count>budget_-bytes_.size()) throw std::length_error("runtime snapshot byte budget");
        if(count) bytes_.insert(bytes_.end(),value,value+count);
    }
    // 移交已编码缓冲区的所有权。
    Bytes finish() && { return std::move(bytes_); }
private:
    struct Node { std::uint64_t id;std::type_index type; };
    Bytes bytes_;std::size_t budget_;
    std::unordered_map<const void*,Node> nodes_;
    // 布尔值写为单字节，其余整数按自身宽度以小端序输出。
    template<class T> std::enable_if_t<std::is_integral_v<T>> write(T value) {
        if constexpr(std::is_same_v<T,bool>) { const std::uint8_t bit=value?1:0;append(&bit,1); }
        else { static_assert(sizeof(T)<=8);std::uint64_t bits=static_cast<std::uint64_t>(value);
            std::uint8_t output[8];for(unsigned i=0;i<sizeof(T);++i) output[i]=bits>>(8*i);append(output,sizeof(T)); }
    }
    // 将枚举转换为底层整数编码。
    template<class T> std::enable_if_t<std::is_enum_v<T>> write(T value) { write(static_cast<std::underlying_type_t<T>>(value)); }
    // 拒绝非有限浮点值并保留双精度位模式。
    void write(double value) {
        if(!std::isfinite(value)) throw std::invalid_argument("nonfinite runtime field");
        std::uint64_t bits;std::memcpy(&bits,&value,8);write(bits);
    }
    // 先写字节长度再写字符串原文。
    void write(const std::string& value) { write(std::uint64_t(value.size()));append(reinterpret_cast<const std::uint8_t*>(value.data()),value.size()); }
    // 先记录是否有值，仅在存在时编码内容。
    template<class T> void write(const std::optional<T>& value) { write(value.has_value());if(value) write(*value); }
    // 限制元素总数，写入长度后依次编码元素。
    template<class T> void sequence(const T& value) {
        if(value.size()>max_elements) throw std::length_error("runtime collection count");
        write(std::uint64_t(value.size()));for(const auto& item:value) write(item);
    }
    // 按向量顺序编码元素。
    template<class T> void write(const std::vector<T>& value) { sequence(value); }
    // 写入长度后整块追加字节数组。
    void write(const Bytes& value) { write(std::uint64_t(value.size()));append(value.data(),value.size()); }
    // 按队首到队尾的顺序编码双端队列。
    template<class T> void write(const std::deque<T>& value) { sequence(value); }
    // 按集合迭代顺序编码唯一元素。
    template<class T,class C> void write(const std::set<T,C>& value) { sequence(value); }
    // 用统一的键编码排序规则写入有序映射。
    template<class K,class V,class C> void write(const std::map<K,V,C>& value) {
        sequence_map(value);
    }
    // 按编码键排序以消除哈希遍历顺序差异。
    template<class K,class V,class H,class E> void write(const std::unordered_map<K,V,H,E>& value) { sequence_map(value); }
    // 在预算内单独编码各键，按键字节排序后依次写入键值对。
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
        // 按键的字节序列做字典序比较。
        std::sort(entries.begin(),entries.end(),[](const auto& a,const auto& b){return a.first<b.first;});
        for(const auto& entry:entries) {append(entry.first.data(),entry.first.size());write(entry.second->second);}
    }
    // 区分空指针、已登记引用和新对象，按类型及编号保留共享关系。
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
    // 优先调用对象自身的字段归档方法，否则查找外部适配函数。
    template<class T> std::enable_if_t<!std::is_integral_v<T> && !std::is_enum_v<T>> write(const T& value) {
        if constexpr(member_fields<T>::value) const_cast<T&>(value).runtime_fields(*this);
        else runtime_fields(*this,const_cast<T&>(value)); // ADL adapters for existing public value types.
    }
};

class Reader {
public:
    // 检查输入大小并建立解码分配预算。
    explicit Reader(const Bytes& bytes,std::size_t budget):bytes_(bytes),memory_(budget<=std::numeric_limits<std::size_t>::max()/4?budget*4:budget) {
        if(bytes.size()>budget) throw std::length_error("runtime input budget");
    }
    // 按字段声明的传入顺序逐项解码。
    template<class... T> void operator()(T&... values) { (read(values),...); }
    // 要求已读尽全部载荷，拒绝尾随数据。
    void done() const {if(offset_!=bytes_.size()) throw std::invalid_argument("runtime unused tail");}
private:
    struct Node {std::shared_ptr<void> object;std::type_index type;};
    const Bytes& bytes_;std::size_t offset_=0,memory_;
    std::map<std::uint64_t,Node> nodes_;
    // 安全核算元素分配开销并扣减剩余内存额度。
    void charge(std::size_t count,std::size_t width) {
        if(width && count>memory_/width) throw std::length_error("runtime allocation budget");
        memory_-=count*width;
    }
    // 读取集合大小并检查元素上限和剩余输入。
    std::size_t count() {
        std::uint64_t n;read(n);
        if(n>max_elements || n>bytes_.size()-offset_) throw std::invalid_argument("runtime collection bounds");
        return static_cast<std::size_t>(n);
    }
    // 按类型宽度还原整数，单独校验布尔编码。
    template<class T> std::enable_if_t<std::is_integral_v<T>> read(T& value) {
        if constexpr(std::is_same_v<T,bool>) {
            const auto n=integer(bytes_,offset_,1);++offset_;if(n>1) throw std::invalid_argument("runtime bool");value=n;
        } else {static_assert(sizeof(T)<=8);value=static_cast<T>(integer(bytes_,offset_,sizeof(T)));offset_+=sizeof(T);}
    }
    // 先读底层整数再转换为枚举。
    template<class T> std::enable_if_t<std::is_enum_v<T>> read(T& value) {std::underlying_type_t<T> n;read(n);value=static_cast<T>(n);}
    // 还原双精度位模式并拒绝非有限值。
    void read(double& value) {std::uint64_t bits;read(bits);std::memcpy(&value,&bits,8);if(!std::isfinite(value)) throw std::invalid_argument("nonfinite runtime field");}
    // 核算内存后按长度复制字符串并推进偏移。
    void read(std::string& value) {
        const auto n=count();charge(n+1,1);value.assign(reinterpret_cast<const char*>(bytes_.data()+offset_),n);offset_+=n;
    }
    // 按存在标志重建或清空可选值。
    template<class T> void read(std::optional<T>& value) {bool present;read(present);if(present){T next{};read(next);value=std::move(next);}else value.reset();}
    // 检查向量分配预算后扩容并逐项解码。
    template<class T> void read(std::vector<T>& value) {
        const auto n=count();charge(n,sizeof(T));value.resize(n);for(auto& item:value) read(item);
    }
    // 核对剩余字节后批量复制原始载荷。
    void read(Bytes& value) {
        std::uint64_t n;read(n);if(n>bytes_.size()-offset_)throw std::invalid_argument("runtime byte array bounds");
        charge(static_cast<std::size_t>(n),1);value.assign(bytes_.begin()+offset_,bytes_.begin()+offset_+n);offset_+=n;
    }
    // 核算容量并按原顺序将元素追加到双端队列。
    template<class T> void read(std::deque<T>& value) {const auto n=count();charge(n,sizeof(T));for(std::size_t i=0;i<n;++i){T item{};read(item);value.push_back(std::move(item));}}
    // 计入集合节点开销，逐项插入并拒绝重复值。
    template<class T,class C> void read(std::set<T,C>& value) {
        const auto n=count();charge(n,sizeof(T)+4*sizeof(void*));for(std::size_t i=0;i<n;++i){T item{};read(item);if(!value.insert(std::move(item)).second)throw std::invalid_argument("duplicate runtime set member");}
    }
    // 检查映射节点预算并拒绝重复键。
    template<class M> void read_map(M& value) {
        const auto n=count();charge(n,sizeof(typename M::value_type)+4*sizeof(void*));
        for(std::size_t i=0;i<n;++i){typename M::key_type key{};typename M::mapped_type item{};read(key);read(item);if(!value.emplace(std::move(key),std::move(item)).second)throw std::invalid_argument("duplicate runtime map member");}
    }
    // 用公共键值解码流程重建有序映射。
    template<class K,class V,class C> void read(std::map<K,V,C>& value) {read_map(value);}
    // 用公共键值解码流程重建哈希映射。
    template<class K,class V,class H,class E> void read(std::unordered_map<K,V,H,E>& value) {read_map(value);}
    // 按标签还原空引用或共享对象，核对类型、编号顺序和分配预算。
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
    // 通过成员方法或外部字段适配函数恢复复合对象。
    template<class T> std::enable_if_t<!std::is_integral_v<T> && !std::is_enum_v<T>> read(T& value) {
        if constexpr(member_fields<T>::value) value.runtime_fields(*this);
        else runtime_fields(*this,value);
    }
};

// 预留头部预算并编码载荷，回填版本、总长与校验值。
template<class F> Bytes encode(const std::string& magic,std::size_t budget,F fields) {
    if(magic.size()!=8 || budget<header_size) throw std::length_error("runtime header budget");
    Writer writer(budget-header_size);fields(writer);auto payload=std::move(writer).finish();
    Bytes result(magic.begin(),magic.end());result.resize(header_size);result.insert(result.end(),payload.begin(),payload.end());
    store(result,8,1,4);store(result,12,result.size(),8);store(result,20,checksum(result),8);return result;
}
// 核对标识、版本、长度和校验值后解码载荷，要求无剩余字节。
template<class F> void decode(const Bytes& bytes,const std::string& magic,std::size_t budget,F fields) {
    if(bytes.size()>budget) throw std::length_error("runtime input byte budget");
    if(bytes.size()<header_size || magic.size()!=8 || !std::equal(magic.begin(),magic.end(),bytes.begin())
        || integer(bytes,8,4)!=1 || integer(bytes,12,8)!=bytes.size() || integer(bytes,20,8)!=checksum(bytes))
        throw std::invalid_argument("runtime envelope/checksum");
    Bytes payload(bytes.begin()+header_size,bytes.end());Reader reader(payload,budget);fields(reader);reader.done();
}
} // namespace minimal_vehicle::native::runtime
