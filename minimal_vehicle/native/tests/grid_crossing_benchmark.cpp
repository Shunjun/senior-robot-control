#include "cell_evidence_fixture.hpp"
#include <iostream>
using namespace minimal_vehicle::native;
using namespace cell_fixture;
int main() {
    try {
        Episode e;
        for(unsigned i=0;i<18;++i)e.wall({0,0});
        for(unsigned i=0;i<18;++i)e.wall({0,2});
        require(e.core.cell({133,45}).stable,"crossing benchmark needs confirmed wall");
        CellFrameTiming sums;
        for(unsigned frame=0;frame<40;++frame) {
            ++e.scan.key.sequence;e.scan.key.ros_stamp_ns+=100'000'000;
            e.scan.sample_steady_ns=e.scan.received_steady_ns=e.scan.key.ros_stamp_ns;
            e.scan.beams={{0,BeamKind::hit,{0,1.365},Point{5,1.365}}};
            CellFrameTiming timing;
            require(e.core.consume(e.core.revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,
                    e.scan.sample_steady_ns,false,&timing).status==StableFrameStatus::applied,"crossing rejected");
            sums.crossing_ms+=timing.crossing_ms;sums.commit_ms+=timing.commit_ms;
            sums.protected_cells+=timing.protected_cells;sums.protected_unique+=timing.protected_unique;
            sums.transient_cells+=timing.transient_cells;sums.transient_unique+=timing.transient_unique;
        }
#ifndef MV_GRID_BASELINE
        require(!e.core.cell({133,45}).stable,"sustained crossing retained stable wall");
#endif
        std::cout<<"stable_crossing frames=40 crossing_mean_ms="<<sums.crossing_ms/40
                 <<" commit_mean_ms="<<sums.commit_ms/40<<" wall_stable="<<e.core.cell({133,45}).stable
                 <<" local_raw="<<sums.protected_cells<<" local_unique="<<sums.protected_unique
                 <<" world_raw="<<sums.transient_cells<<" world_unique="<<sums.transient_unique<<'\n';
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
