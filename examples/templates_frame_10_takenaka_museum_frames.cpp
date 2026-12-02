#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Four structural framing masterworks exhibited at the Takenaka Carpentry Tools Museum (Kobe, Japan).
int main() {

    Frames frames(
        {
            {"toshodaiji_kondo_section", [](double x) { return FrameGuide(ToshodaijiKondoFrame{}, x); }},
            {"daibutsuyo_sashihijiki_hall", [](double x) { return FrameGuide(DaibutsuyoFrame{}, x); }},
            {"horyuji_shinbashira_pagoda", [](double x) { return FrameGuide(FiveStoreyPagodaFrame{}, x); }},
            {"saan_sukiya_teahouse", [](double x) { return FrameGuide(SukiyaTeahouseFrame{}, x); }},
        },
        7500.0,
        "templates_frame_10_takenaka_museum_frames"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four iconic Japanese structural framing models from the permanent and special exhibitions of the Takenaka Carpentry Tools Museum (`竹中大工道具館`, Kobe): (1) the 7 m full-scale atrium cutaway section of Nara's Tempyō-period **Tōshōdai-ji Kondō** (`唐招提寺金堂`, c. 781 CE) built under master *miya-daiku* Tsunekazu Nishioka, uniting barrel-entasis (*dōbari*) pillars, three-step *Wayō mitesaki* brackets pierced by diagonal *odaruki* (`尾垂木`) tail rafters, *tsunagi-kōryō* and *daikōryō* (`大虹梁`) rainbow beams, solid *ita-kaerumata* (`板蟇股`) struts, and two-tier *fukudaruki* eaves; (2) Chōgen's Kamakura-period **Daibutsuyō** (`大仏様`, *Jōdo-ji Jōdodō* / *Tōdai-ji Nandaimon*) monumental hall from the *KIGUMI* exhibition, piercing uninterrupted full-height column trunks with five stacked tiers of *sashi-hijiki* (`挿肘木`) and longitudinal *tōri-hijiki* (`通し肘木`); (3) Master Mitsuo Ogawa's Zone 1 structural model of **Hōryū-ji Five-Storey Pagoda** (`法隆寺五重塔`, c. 680 CE), pairing a mechanically decoupled central *shinbashira* (`心柱`) seismic mast and *sōrin* spire with a ground *mokoshi* (`裳階`) pentice skirt and five 50%-diminishing (*teigen*) stacked storeys crowned by compound-mitered *sumigi* (`隅木`) hip roofs; and (4) the Zone 6 full-scale walkthrough *sukiya-zukuri* skeleton of Daitoku-ji Gyokurin-in **Sa-an** (`大徳寺玉林院 蓑庵`, 1742), exposing slender *maruta* posts, an S-curved *nakabashira* (`中柱`) with hanging *sodekabe*, a low *nijiriguchi* (`躙口`), unplastered *take-komai* (`竹小舞`) bamboo wall-lath grids, and a three-zone *shin-gyō-sō* ceiling under a cambered *matsu-maruta* log beam.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_10_takenaka_museum_frames --parallel 6 && ./build/templates_frame_10_takenaka_museum_frames && ../bash/publish-scene.sh --target templates_frame_10_takenaka_museum_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
