#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Four Japanese timber frame systems: wagoya roof frame, hanegi lever eaves, kumimono brackets, and igeta crossed beams.
int main() {

    Frames frames(
        {
            {"wagoya_roof_frame", [](double x) { return FrameGuide(WagoyaRoofFrame{}, x); }},
            {"hanegi_lever_frame", [](double x) { return FrameGuide(HanegiLeverFrame{}, x); }},
            {"kumimono_bracket_frame", [](double x) { return FrameGuide(KumimonoBracketFrame{}, x); }},
            {"igeta_crossed_frame", [](double x) { return FrameGuide(IgetaCrossedFrame{}, x); }},
        },
        7000.0,
        "templates_frame_5_japanese_frames"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four traditional Japanese timber frame systems (`jikugumi`, `wagoya`, `noyane`, `tokyō`, and `igeta-gumi`) on dressed stone *soseki* plinths (`ishibadate`) braced by penetrating *nuki* (`chigai-nuki`) tie-rails: (1) a *kyōro-gumi wagoya* roof frame with cambered *kyōro-bari* tie beams cogged (`watari-ago`) over *nokigeta* eave girders, *koyazuka* and *munazuka* attic struts pierced by X/Y *koya-nuki*, beveled *moya* purlins, pentagonal *munagi* ridgepole, *kayaoi* eave battens, and sloped *taruki* rafters; (2) a *noyane* double-roof *hanegi* lever-beam hall combining two-tier upward-swept *futatsu-daruki* (*ji-daruki* + *kioi* + *hien-daruki* + *kayaoi*) eaves with concealed tapered *hanegi* levers pivoting over *hanegi-makura* fulcrum girders beneath *hanegi-osae* counterweight girders; (3) a *kiwari*-proportioned *Wayō futatesaki kumimono* bracket hall crowning *hashira* pillars with *kashiranuki* (`kibana` noses), a continuous *daiwa* architrave, outward-stepping *daito* and *makito* blocks, half-lapped *hijiki* arms, and double *gawa-geta* / *marugeta* eaves rings; and (4) an *igeta-shikuchi* castle-jointed crossed-beam canopy whose four-pronged column crowns embrace flush *ai-kaki* coffered *igeta* beams.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_5_japanese_frames --parallel 6 && ./build/templates_frame_5_japanese_frames && ../bash/publish-scene.sh --target templates_frame_5_japanese_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
