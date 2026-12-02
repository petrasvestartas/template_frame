#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Four East Asian monumental and contemporary Swiss/Alpine CNC skeleton framing systems.
int main() {

    Frames frames(
        {
            {"chinese_tailiang_hall", [](double x) { return FrameGuide(TailiangPalaceFrame{}, x); }},
            {"kakezukuri_cliff_stage", [](double x) { return FrameGuide(KakezukuriStageFrame{}, x); }},
            {"cruciform_cluster_skeleton", [](double x) { return FrameGuide(CruciformSkeletonFrame{}, x); }},
            {"forked_column_skeleton", [](double x) { return FrameGuide(ForkedColumnFrame{}, x); }},
        },
        7000.0,
        "templates_frame_9_asian_and_skeleton_frames"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four East Asian monumental and contemporary CNC multi-storey skeleton timber framing systems after Liang Sicheng (A Pictorial History of Chinese Architecture, 1984) and Josef Kolb (Holzbau mit System, 2024, Chapter B6): (1) a classical Chinese *Tailiang* (`抬梁`) tiered-beam hall stacking progressively shorter *liang* beams on flared *tuofeng* cushions with a *zhuru-zhu* dwarf post, *chashou* struts, and a three-segment *Juzhe* (`举折`) concave roof curve; (2) a Japanese *Kakezukuri* (`懸造り`) cliff-side stage lattice (Kiyomizu-dera type) lacing tall graduated hillside *tsuka-bashira* stilts with multi-horizon X/Y *nuki* tie-rails beneath a cantilevered wooden *butai* deck and *kōran* balustrade; (3) a three-storey four-part cruciform `+` cluster column skeleton (Kolb B6.43, *Swatch Campus / Tamedia* type) threading continuous X and Y primary beams through orthogonal column channels; and (4) a three-storey forked twin-cheek column skeleton (*Gabelstütze / Zangenstütze*, Kolb B6.42 & B6.47) with end-grain *Füllholz* bearing blocks, continuous girders, secondary joists, and diagonal wind-bracing struts.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_9_asian_and_skeleton_frames --parallel 6 && ./build/templates_frame_9_asian_and_skeleton_frames && ../bash/publish-scene.sh --target templates_frame_9_asian_and_skeleton_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
