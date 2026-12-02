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
Four traditional Japanese timber frame archetypes after Heinrich Engel (The Japanese House, 1964), Klaus Zwerger (Wood and Wood Joints, 1997), and the Engawa Tyrol parametric lexicon: (1) a stepped post-and-beam roof frame (`wagoya`) carrying *moya* purlins, a pentagonal *munagi* ridgepole, and sloped *taruki* rafters over *hashira* columns and *nokigeta* eave girders; (2) a balanced *hanegi* lever-beam canopy projecting deep eaves across continuous longitudinal *keta* fulcrum girders; (3) a stepped *kumimono* (*futatesaki*) corbel bracket pavilion stacking flared *daito* and *makito* bearing blocks with half-lapped *hijiki* arms; and (4) an orthogonal *igeta* (`#` well-crib) crossed-beam canopy with four-sided cantilevers and flush *ai-kaki* half-lap housings.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_5_japanese_frames --parallel 6 && ./build/templates_frame_5_japanese_frames && ../bash/publish-scene.sh --target templates_frame_5_japanese_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
