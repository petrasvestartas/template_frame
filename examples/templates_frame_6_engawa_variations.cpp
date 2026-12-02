#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Parametric variations of the four Japanese engawa timber frame systems, side by side.
int main() {

    WagoyaRoofFrame engawa_wagoya;
    engawa_wagoya.span = 7280.0;
    engawa_wagoya.engawa_aisle = 2100.0;
    engawa_wagoya.eaves_height = 3550.0;
    engawa_wagoya.roof_pitch = 0.45;
    engawa_wagoya.purlin_bays = 3;
    engawa_wagoya.eaves_right = 1600.0;

    HanegiLeverFrame single_hanegi;
    single_hanegi.moya_span = 3640.0;
    single_hanegi.aisle_span = 1820.0;
    single_hanegi.eave_overhang = 3500.0;
    single_hanegi.double_sided = false;
    single_hanegi.bents = 4;
    single_hanegi.bay_spacing = 3640.0;

    KumimonoBracketFrame tsumegumi_kumimono;
    tsumegumi_kumimono.bay_x = 5460.0;
    tsumegumi_kumimono.bay_y = 5460.0;
    tsumegumi_kumimono.steps = 3;
    tsumegumi_kumimono.intercolumnar_sets = 1;
    tsumegumi_kumimono.step_projection = 330.0;
    tsumegumi_kumimono.corner_tail = 480.0;

    IgetaCrossedFrame hasami_igeta;
    hasami_igeta.bays_x = 3;
    hasami_igeta.bays_y = 3;
    hasami_igeta.bay_x = 2400.0;
    hasami_igeta.bay_y = 2400.0;
    hasami_igeta.levels = 2;
    hasami_igeta.paired_beams = true;
    hasami_igeta.lap_ratio = 0.35;
    hasami_igeta.cantilever = 950.0;
    hasami_igeta.height = 3400.0;
    hasami_igeta.column_size = 180.0;
    hasami_igeta.beam_width = 110.0;
    hasami_igeta.beam_depth = 220.0;

    Frames frames(
        {
            {"engawa_veranda_wagoya", [engawa_wagoya](double x) { return FrameGuide(engawa_wagoya, x); }},
            {"single_engawa_hanegi", [single_hanegi](double x) { return FrameGuide(single_hanegi, x); }},
            {"zenshuyo_tsumegumi_kumimono", [tsumegumi_kumimono](double x) { return FrameGuide(tsumegumi_kumimono, x); }},
            {"hasami_kigumi_igeta", [hasami_igeta](double x) { return FrameGuide(hasami_igeta, x); }},
        },
        7000.0,
        "templates_frame_6_engawa_variations"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four parametric Engawa variations generated from the Japanese timber frame structs: (1) an asymmetric *hisashi* `WagoyaRoofFrame` extending its right roof slope over an outer colonnade and raised wooden *engawa* veranda deck (`en-biki` joists, `en-gamachi` border fascia, and spaced floorboards); (2) a single-sided `HanegiLeverFrame` sheltering a veranda aisle beneath a 3.5 m upward-swept *futatsu-daruki* and *noyane* lever-beam eave; (3) a three-step (*mitesaki*) *Zenshūyō tsume-gumi* `KumimonoBracketFrame` packing intercolumnar bracket complexes along the *daiwa* architrave; and (4) a two-level twin-cheek *hasami-bari* (`挟み梁`) `IgetaCrossedFrame` spatial lattice clasping continuous *hashira* columns over *ukegi* bolster keys.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_6_engawa_variations --parallel 6 && ./build/templates_frame_6_engawa_variations && ../bash/publish-scene.sh --target templates_frame_6_engawa_variations

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
