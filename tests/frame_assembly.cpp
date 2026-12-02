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

    std::cout << "frame_assembly: passed" << std::endl;
    return 0;
}
