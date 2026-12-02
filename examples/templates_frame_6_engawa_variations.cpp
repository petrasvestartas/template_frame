#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Parametric variations of the four Japanese engawa timber frame systems, side by side.
int main() {

    WagoyaRoofFrame engawa_wagoya;
    engawa_wagoya.span = 7600.0;
    engawa_wagoya.engawa_aisle = 2400.0;
    engawa_wagoya.eaves_height = 3700.0;
    engawa_wagoya.roof_pitch = 0.45;
    engawa_wagoya.tiers = 3;
    engawa_wagoya.eaves_right = 1800.0;

    HanegiLeverFrame noyane_hanegi;
    noyane_hanegi.spine_span = 3200.0;
    noyane_hanegi.cantilever_left = 900.0;
    noyane_hanegi.cantilever_right = 4400.0;
    noyane_hanegi.lever_pitch = 0.22;
    noyane_hanegi.bents = 4;
    noyane_hanegi.bay_spacing = 3600.0;

    KumimonoBracketFrame mitesaki_kumimono;
    mitesaki_kumimono.bay_x = 5600.0;
    mitesaki_kumimono.bay_y = 5600.0;
    mitesaki_kumimono.steps = 3;
    mitesaki_kumimono.step_projection = 360.0;
    mitesaki_kumimono.corner_tail = 520.0;

    IgetaCrossedFrame watari_ago_igeta;
    watari_ago_igeta.bays_x = 3;
    watari_ago_igeta.bays_y = 3;
    watari_ago_igeta.bay_x = 3000.0;
    watari_ago_igeta.bay_y = 3000.0;
    watari_ago_igeta.subdivisions = 1;
    watari_ago_igeta.layers = 3;
    watari_ago_igeta.lap_ratio = 0.32;
    watari_ago_igeta.perimeter_columns_only = true;

    Frames frames(
        {
            {"engawa_asymmetric_wagoya", [engawa_wagoya](double x) { return FrameGuide(engawa_wagoya, x); }},
            {"noyane_pitched_hanegi", [noyane_hanegi](double x) { return FrameGuide(noyane_hanegi, x); }},
            {"mitesaki_cruciform_kumimono", [mitesaki_kumimono](double x) { return FrameGuide(mitesaki_kumimono, x); }},
            {"watari_ago_layered_igeta", [watari_ago_igeta](double x) { return FrameGuide(watari_ago_igeta, x); }},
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
Four parametric Engawa variations generated from the Japanese timber frame structs: (1) an asymmetric three-tier `WagoyaRoofFrame` extending its right roof slope across an outer *engawa* veranda colonnade; (2) an inclined *noyane* `HanegiLeverFrame` whose inner lever tails are anchored beneath an upper *hanegi-osae* counterweight girder to lift a 4.4 m flying eave; (3) a three-step (*mitesaki*) `KumimonoBracketFrame` forming cruciform corbel pyramids under double eaves rings; and (4) a three-layer (`X-Y-X`) `IgetaCrossedFrame` spanning an open perimeter-column hall via cogged *watari-ago* (`lap_ratio = 0.32`) housings.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_6_engawa_variations --parallel 6 && ./build/templates_frame_6_engawa_variations && ../bash/publish-scene.sh --target templates_frame_6_engawa_variations

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
