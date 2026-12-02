#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Four vernacular wall-and-roof timber framing systems: jettied Fachwerk, Alpine Strickbau log chalet, Nordic Stavkirke, and Gassho-zukuri farmhouse.
int main() {

    Frames frames(
        {
            {"jettied_fachwerk_frame", [](double x) { return FrameGuide(FachwerkFrame{}, x); }},
            {"alpine_strickbau_chalet", [](double x) { return FrameGuide(AlpineBlockbauFrame{}, x); }},
            {"nordic_stavkirke_frame", [](double x) { return FrameGuide(StavkirkeFrame{}, x); }},
            {"gassho_zukuri_minka", [](double x) { return FrameGuide(GasshoZukuriFrame{}, x); }},
        },
        7000.0,
        "templates_frame_8_vernacular_wall_frames"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four regional vernacular wall-and-roof timber framing traditions after Josef Kolb (Holzbau mit System, 2024, Chapter B4), Hermann Phleps, and Heinrich Engel: (1) a two-storey Central European half-timbered *Fachwerkbau* (Kolb p. 140 Fig. 16) with sills, posts, corner *Streben*, flush skewed half-lapped *Andreaskreuze*, cantilevered upper-storey *Vorkragung* jetty floor joists, and a steep *Kehlbalkendach* collar-beam roof; (2) an Alpine / Tyrolean *Blockbau / Strickbau* squared-log chalet (Kolb pp. 134-137) with 50% *Gwätt* corner notches, *Blockfutter* framed openings, and outward-corbeling gable log courses supporting deep overhanging purlins; (3) a medieval Norwegian raised-nave *Stavkirke* mast frame with a crossed *grunnstokker* ground-sill raft, tall continuous *staver* masts, outer *svalgang* ambulatory, clerestory *tang* clamps and *andreaskors* X-braces, and steep *saksesperrer* scissor rafters; and (4) a Japanese *Gasshō-zukuri* snow-country farmhouse crowning a *nuki*-braced *jikugumi* ground frame and projecting *chōna-bari* beams with a ~58-degree multi-loft *sasu* A-frame.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_8_vernacular_wall_frames --parallel 6 && ./build/templates_frame_8_vernacular_wall_frames && ../bash/publish-scene.sh --target templates_frame_8_vernacular_wall_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
