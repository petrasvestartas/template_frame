#include "tests/template_checks.h"
#include "src/templates/frame/frame.h"

/// The assemblies of the frame template: every piece goes in without a clash, nothing locked, every solid closed.
int main() {

    // section-active frame systems: gable 3-hinged portal, articulated T-frame, tiered clerestory, concentric Vierendeel, and crosswise box frames
    const wood_frame::Frame gable_frame(wood_frame::FrameGuide(wood_frame::ThreeHingedGable{}), "three_hinged_gable");
    check_template(gable_frame, gable_frame.elements().size());
    const wood_frame::Frame t_frame(wood_frame::FrameGuide(wood_frame::ArticulatedTFrame{}), "cantilever_t_frame");
    check_template(t_frame, t_frame.elements().size());
    const wood_frame::Frame tiered_frame(wood_frame::FrameGuide(wood_frame::TieredClerestoryHall{}), "tiered_clerestory_hall");
    check_template(tiered_frame, tiered_frame.elements().size());
    const wood_frame::Frame vierendeel_frame(wood_frame::FrameGuide(wood_frame::ConcentricVierendeelGrid{}), "concentric_vierendeel_grid");
    check_template(vierendeel_frame, vierendeel_frame.elements().size());
    const wood_frame::Frame box_frame(wood_frame::FrameGuide(wood_frame::CrosswiseStackedBoxes{}), "crosswise_stacked_boxes");
    check_template(box_frame, box_frame.elements().size());

    // Japanese timber frame systems: wagoya roof frame, hanegi lever eaves, kumimono brackets, and igeta crossed beams
    const wood_frame::Frame wagoya_frame(wood_frame::FrameGuide(wood_frame::WagoyaRoofFrame{}), "wagoya_roof_frame");
    check_template(wagoya_frame, wagoya_frame.elements().size());
    const wood_frame::Frame hanegi_frame(wood_frame::FrameGuide(wood_frame::HanegiLeverFrame{}), "hanegi_lever_frame");
    check_template(hanegi_frame, hanegi_frame.elements().size());
    const wood_frame::Frame kumimono_frame(wood_frame::FrameGuide(wood_frame::KumimonoBracketFrame{}), "kumimono_bracket_frame");
    check_template(kumimono_frame, kumimono_frame.elements().size());
    const wood_frame::Frame igeta_frame(wood_frame::FrameGuide(wood_frame::IgetaCrossedFrame{}), "igeta_crossed_frame");
    check_template(igeta_frame, igeta_frame.elements().size());

    // Parametric Engawa variations: veranda wagoya, single-sided hanegi, Zenshuyo kumimono, and hasami-bari igeta
    wood_frame::WagoyaRoofFrame engawa_wagoya;
    engawa_wagoya.engawa_aisle = 2100.0;
    engawa_wagoya.eaves_height = 3550.0;
    const wood_frame::Frame engawa_wagoya_frame(wood_frame::FrameGuide(engawa_wagoya), "engawa_veranda_wagoya");
    check_template(engawa_wagoya_frame, engawa_wagoya_frame.elements().size());

    wood_frame::HanegiLeverFrame single_hanegi;
    single_hanegi.double_sided = false;
    single_hanegi.eave_overhang = 3500.0;
    const wood_frame::Frame single_hanegi_frame(wood_frame::FrameGuide(single_hanegi), "single_engawa_hanegi");
    check_template(single_hanegi_frame, single_hanegi_frame.elements().size());

    wood_frame::KumimonoBracketFrame tsumegumi_kumimono;
    tsumegumi_kumimono.bay_x = 5460.0;
    tsumegumi_kumimono.bay_y = 5460.0;
    tsumegumi_kumimono.steps = 3;
    tsumegumi_kumimono.intercolumnar_sets = 1;
    const wood_frame::Frame tsumegumi_frame(wood_frame::FrameGuide(tsumegumi_kumimono), "zenshuyo_tsumegumi_kumimono");
    check_template(tsumegumi_frame, tsumegumi_frame.elements().size());

    wood_frame::IgetaCrossedFrame hasami_igeta;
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
    const wood_frame::Frame hasami_frame(wood_frame::FrameGuide(hasami_igeta), "hasami_kigumi_igeta");
    check_template(hasami_frame, hasami_frame.elements().size());

    std::cout << "frame_assembly: passed" << std::endl;
    return 0;
}
