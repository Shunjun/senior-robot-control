// Build against the approved baseline headers and objects, then read its output
// with the current owner. This creates genuine v1 bytes, not relabelled v2 data.
#include "cell_evidence_fixture.hpp"
#include <fstream>
using namespace minimal_vehicle::native;
using namespace cell_fixture;
int main(int argc,char** argv) {
    if(argc!=2)return 1;
    Episode e;
    for(unsigned i=0;i<18;++i)e.wall({0,0});
    const CellRuntimeBinding binding{"map",1,18,std::string(64,'b'),"boot"};
    const auto save=[&](const char* suffix,const std::vector<std::uint8_t>& bytes) {
        std::ofstream file(std::string(argv[1])+suffix,std::ios::binary);
        file.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
        if(!file)throw std::runtime_error("legacy fixture write failed");
    };
    save(".fixed",encode_checkpoint(e.core.capture_checkpoint()));
    save(".runtime",e.core.capture_runtime().encode(binding,16*1024*1024));
}
