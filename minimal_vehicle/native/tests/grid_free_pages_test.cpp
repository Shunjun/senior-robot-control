#include "free_evidence.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace minimal_vehicle::native;

int main(int argc,char** argv) {
    try {
        std::ofstream transcript;
        if(argc==2) {transcript.open(argv[1],std::ios::binary);if(!transcript)throw std::runtime_error("transcript open failed");}
        FreeEvidence owner(.03,FreeEvidence::Mode::cells);
        std::uint64_t digest=14695981039346656037ull;
        for(unsigned frame=0;frame<120;++frame) {
            const auto stamp=(frame+1)*100'000'000ULL;
            FreeFrame scan{stamp,stamp,{{"boot","laser",1,1},"map","digest","a"},{}};
            const Point origin{frame<60?-.975:.975,-.015};
            for(unsigned i=0;i<64;++i) {
                const auto angle=i*2*std::acos(-1.)/64;
                const RaySegment ray{origin,{origin.x+1.8*std::cos(angle),origin.y+1.8*std::sin(angle)}};
                if(i%3)scan.clears.push_back(ray);else scan.hits.push_back(ray);
            }
            const auto frozen=owner.encode_runtime(16*1024*1024);
            auto next=owner;
            const auto result=next.update(scan,[](const AnchorScope&,Cell){return 0.;});
            if(result.status!=FrameStatus::applied)throw std::runtime_error("page scan rejected");
            if(owner.encode_runtime(16*1024*1024)!=frozen)throw std::runtime_error("copy mutated shared confidence");
            const auto bytes=next.encode_runtime(16*1024*1024);
            if(transcript.is_open()) {
                const auto length=static_cast<std::uint64_t>(bytes.size());
                for(unsigned shift=0;shift<64;shift+=8)transcript.put(static_cast<char>(length>>shift));
                transcript.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
                if(!transcript)throw std::runtime_error("transcript write failed");
            }
            if(FreeEvidence::restore_runtime(bytes,16*1024*1024).encode_runtime(16*1024*1024)!=bytes)
                throw std::runtime_error("page runtime roundtrip differs");
            for(auto byte:bytes)digest=(digest^byte)*1099511628211ull;
            owner=std::move(next);
        }
        std::cout<<"cross-block full-map runtime digest="<<digest<<'\n';
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
