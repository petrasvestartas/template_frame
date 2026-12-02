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

    // European & Alpine historic roof and barn frames
    const wood_frame::Frame hammerbeam_frame(wood_frame::FrameGuide(wood_frame::HammerbeamFrame{}), "hammerbeam_hall_frame");
    check_template(hammerbeam_frame, hammerbeam_frame.elements().size());
    const wood_frame::Frame cruck_frame(wood_frame::FrameGuide(wood_frame::CruckFrame{}), "cruck_blade_barn");
    check_template(cruck_frame, cruck_frame.elements().size());
    const wood_frame::Frame liegender_frame(wood_frame::FrameGuide(wood_frame::LiegenderStuhlFrame{}), "liegender_dachstuhl_frame");
    check_template(liegender_frame, liegender_frame.elements().size());
    const wood_frame::Frame aisled_frame(wood_frame::FrameGuide(wood_frame::AisledBarnFrame{}), "aisled_tithe_barn");
    check_template(aisled_frame, aisled_frame.elements().size());

    // Vernacular wall-and-roof timber framing systems
    const wood_frame::Frame fachwerk_frame(wood_frame::FrameGuide(wood_frame::FachwerkFrame{}), "jettied_fachwerk_frame");
    check_template(fachwerk_frame, fachwerk_frame.elements().size());
    const wood_frame::Frame blockbau_frame(wood_frame::FrameGuide(wood_frame::AlpineBlockbauFrame{}), "alpine_strickbau_chalet");
    check_template(blockbau_frame, blockbau_frame.elements().size());
    const wood_frame::Frame stavkirke_frame(wood_frame::FrameGuide(wood_frame::StavkirkeFrame{}), "nordic_stavkirke_frame");
    check_template(stavkirke_frame, stavkirke_frame.elements().size());
    const wood_frame::Frame gassho_frame(wood_frame::FrameGuide(wood_frame::GasshoZukuriFrame{}), "gassho_zukuri_minka");
    check_template(gassho_frame, gassho_frame.elements().size());

    // East Asian monumental & contemporary CNC skeleton systems
    const wood_frame::Frame tailiang_frame(wood_frame::FrameGuide(wood_frame::TailiangPalaceFrame{}), "chinese_tailiang_hall");
    check_template(tailiang_frame, tailiang_frame.elements().size());
    const wood_frame::Frame kakezukuri_frame(wood_frame::FrameGuide(wood_frame::KakezukuriStageFrame{}), "kakezukuri_cliff_stage");
    check_template(kakezukuri_frame, kakezukuri_frame.elements().size());
    const wood_frame::Frame cruciform_frame(wood_frame::FrameGuide(wood_frame::CruciformSkeletonFrame{}), "cruciform_cluster_skeleton");
    check_template(cruciform_frame, cruciform_frame.elements().size());
    const wood_frame::Frame forked_frame(wood_frame::FrameGuide(wood_frame::ForkedColumnFrame{}), "forked_column_skeleton");
    check_template(forked_frame, forked_frame.elements().size());

    // Takenaka Carpentry Tools Museum structural masterworks
    const wood_frame::Frame toshodaiji_frame(wood_frame::FrameGuide(wood_frame::ToshodaijiKondoFrame{}), "toshodaiji_kondo_section");
    check_template(toshodaiji_frame, toshodaiji_frame.elements().size());
    const wood_frame::Frame daibutsuyo_frame(wood_frame::FrameGuide(wood_frame::DaibutsuyoFrame{}), "daibutsuyo_sashihijiki_hall");
    check_template(daibutsuyo_frame, daibutsuyo_frame.elements().size());
    const wood_frame::Frame pagoda_frame(wood_frame::FrameGuide(wood_frame::FiveStoreyPagodaFrame{}), "horyuji_shinbashira_pagoda");
    check_template(pagoda_frame, pagoda_frame.elements().size());
    const wood_frame::Frame sukiya_frame(wood_frame::FrameGuide(wood_frame::SukiyaTeahouseFrame{}), "saan_sukiya_teahouse");
    check_template(sukiya_frame, sukiya_frame.elements().size());

    std::cout << "frame_assembly: passed" << std::endl;
    return 0;
}
