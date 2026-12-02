#include "wood_session.h"
#include "src/templates/frame/frame.h"

using namespace laika_cpp;
using namespace wood_session;
using namespace wood_frame;

/// Four European and Alpine historic roof and barn frames: Gothic hammerbeam, curved cruck, Liegender Dachstuhl, and three-aisled tithe barn.
int main() {

    Frames frames(
        {
            {"hammerbeam_hall_frame", [](double x) { return FrameGuide(HammerbeamFrame{}, x); }},
            {"cruck_blade_barn", [](double x) { return FrameGuide(CruckFrame{}, x); }},
            {"liegender_dachstuhl_frame", [](double x) { return FrameGuide(LiegenderStuhlFrame{}, x); }},
            {"aisled_tithe_barn", [](double x) { return FrameGuide(AisledBarnFrame{}, x); }},
        },
        7000.0,
        "templates_frame_7_historic_roof_frames"
    );
    std::cout << frames << std::endl;
    frames.pb_dump(pb_path("live"));
    return 0;
}

/*
|||||||| DESCRIPTION ||||||||
Four monumental European and Alpine timber roof and barn framing systems after Cecil Hewett (English Historic Carpentry, 1980) and Josef Kolb (Timber Construction with System / Holzbau mit System, 4th ed., 2024, Chapter B10): (1) a medieval Gothic open hammerbeam hall frame eliminating the main tie-beam via curved arch-braces, projecting hammerbeams, hammer-posts, and upper collar arch-braces; (2) a full curved-blade cruck barn rising from padstones to a ridge yoke saddle with paired halved collar beams and aisle spur ties; (3) an Alpine / Central European inclined-strut purlin roof frame (`Liegender Dachstuhl`, Kolb p. 299 Fig. 46) pairing raking *liegende Stuhlsäulen* and a suspended *Hängepfosten* king hanger post inside twin *Doppelzangen* clamping collars; and (4) a three-aisled medieval tithe barn (*Dreischiffige Hallenscheune*) uniting tall knee-braced interior arcade posts, lower side aisles, and a queen-post *stehender Stuhl* attic truss under one sweeping roof.

|||||||| DIRECTORY ||||||||
cd wood_research/wood

|||||||| CMAKE CONFIGURE ||||||||
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

|||||||| CMAKE BUILD && RUN && CLOUDFLARE ||||||||
cmake --build build --target templates_frame_7_historic_roof_frames --parallel 6 && ./build/templates_frame_7_historic_roof_frames && ../bash/publish-scene.sh --target templates_frame_7_historic_roof_frames

|||||||| VIEW ||||||||
https://petrasvestartas.github.io/laika/
*/
