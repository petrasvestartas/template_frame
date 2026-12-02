#pragma once

#include "wood_session.h"
#include "wood_profile.h"

namespace wood_frame {

using laika_cpp::Line;
using laika_cpp::Mesh;
using laika_cpp::Plane;
using laika_cpp::Point;
using laika_cpp::Polyline;
using laika_cpp::Vector;
using laika_cpp::Xform;

// ═══════════════════════════════════════════════════════════════════════════
// Guide Primitives
// ═══════════════════════════════════════════════════════════════════════════

/// Pinned steel-and-rod base shoe under a frame leg.
struct SupportSpec {
    Plane plane = Plane::xy_plane(); // Base plane on the foundation.
    double base_size = 180.0; // Base plate width.
    double head_diameter = 130.0; // Head plate diameter.
    double height = 110.0; // Total shoe height from foundation to timber foot.
};

/// Straight or variable-section timber bar of a frame (leg, rafter, chord, post, purlin, nuki).
struct MemberSpec {
    Line axis; // Reference axis from start section centroid to end section centroid.
    std::vector<Polyline> sections; // Cross-section loops along axis (1 for prismatic, >=2 for variable).
    Vector up = Vector(0.0, 0.0, 1.0); // Section up vector when prismatic.
    std::vector<Plane> cuts; // End miter and cheek trim planes.
    std::vector<Mesh> subtractions; // Complementary mortise and cross-lap cutters.
    std::vector<Vector> ways; // Optional preferred assembly insertion axes (e.g. horizontal nuki threading).
    std::string family = "beam"; // Element name and group family.
    int stage = 0; // Assembly erection stage from bottom up.
};

/// Planar CLT floor, ceiling, or shear-wall plate of a cellular box frame (`Plattenrahmen`).
struct PlateSpec {
    Polyline bottom; // Outer bottom loop.
    Polyline top; // Outer top loop.
    std::vector<Polyline> holes_bottom; // Optional interior cutout loops on bottom face.
    std::vector<Polyline> holes_top; // Optional interior cutout loops on top face.
    std::string family = "slab"; // Element name: slab or wall.
    int stage = 0; // Assembly erection stage from bottom up.
};

/// Flared or prismatic bearing block (`masu`: `daito` or `makito`) of a stepped bracket frame (`kumimono`).
struct BlockSpec {
    Polyline bottom; // Closed bottom bearing loop.
    Polyline top; // Closed top bearing loop.
    std::string family = "masu"; // Element name and group family.
    int stage = 0; // Assembly erection stage from bottom up.
};

// ═══════════════════════════════════════════════════════════════════════════
// Portal, Gable, Articulated & Tiered Frame Designs (Engel §3.2, pp. 186-193)
// ═══════════════════════════════════════════════════════════════════════════

/// Multi-bay two-hinged portal hall (`Zweigelenkrahmen`) with base shoes, tapered legs, 45-degree knee miters, and haunched rafters.
struct TwoHingedPortal {
    double span = 14400.0;
    double height = 5200.0;
    int bents = 4;
    double bay_spacing = 4800.0;
    double width = 280.0;
    double foot_depth = 260.0;
    double knee_depth = 640.0;
    double mid_depth = 380.0;
    double purlin_spacing = 2400.0;
};

/// Multi-bay pitched three-hinged gable hall (`Dreigelenk-Giebelrahmen`) tapering to base pins and ridge crown hinge.
struct ThreeHingedGable {
    double span = 15600.0;
    double eaves_height = 4400.0;
    double ridge_height = 7200.0;
    int bents = 4;
    double bay_spacing = 4800.0;
    double width = 280.0;
    double foot_depth = 260.0;
    double knee_depth = 660.0;
    double crown_depth = 260.0;
    double purlin_spacing = 2200.0;
};

/// Two-bay articulated portal hall coupling outer L-frames to a central T-frame (`T-Rahmen`) via sloped Gerber hinges (Engel p174-15).
struct ArticulatedTFrame {
    double bay_span = 9000.0;
    double height = 5000.0;
    double hinge_offset = 3000.0;
    int bents = 4;
    double bay_spacing = 4600.0;
    double width = 280.0;
    double foot_depth = 260.0;
    double knee_depth = 620.0;
    double hinge_depth = 320.0;
    double lap_length = 260.0;
};

/// Portal hall on doubled interior columns carrying wide symmetric tapered cantilevers (Engel p191-04/05).
struct DoubledColumnCantilever {
    double spine_span = 2800.0;
    double cantilever = 7600.0;
    double height = 5000.0;
    int bents = 4;
    double bay_spacing = 4600.0;
    double width = 280.0;
    double foot_depth = 280.0;
    double knee_depth = 680.0;
    double tip_depth = 260.0;
    double purlin_spacing = 2400.0;
};

/// Multi-storey coupled cantilevered two-hinged portal frames meeting at central corridor hinges (Engel p188-01 top).
struct CoupledTwoHinged {
    double hall_span = 8000.0;
    double corridor_cantilever = 1800.0;
    double storey_height = 4000.0;
    int storeys = 3;
    int bents = 3;
    double bay_spacing = 5200.0;
    double width = 280.0;
    double foot_depth = 260.0;
    double knee_depth = 560.0;
    double tip_depth = 260.0;
};

/// Multi-storey stacked symmetrical three-hinged T-frames (`Dreigelenk-Stockwerkrahmen`, Engel p188-01 bottom).
struct CoupledThreeHinged {
    double bay_span = 6800.0;
    int columns_per_bent = 3;
    double storey_height = 4000.0;
    int storeys = 3;
    int bents = 3;
    double bay_spacing = 5200.0;
    double width = 280.0;
    double foot_depth = 260.0;
    double head_depth = 580.0;
    double tip_depth = 240.0;
};

/// Tiered clerestory basilica hall where an upper two-hinged frame stands on inward cantilevers of two lower portals (Engel p193-03).
struct TieredClerestoryHall {
    double side_span = 6400.0;
    double inward_cantilever = 2400.0;
    double upper_span = 9600.0;
    double lower_height = 4400.0;
    double upper_height = 3800.0;
    int bents = 4;
    double bay_spacing = 4800.0;
    double width = 280.0;
};

/// Tiered hall where an upper wide portal stands on the outward cantilevers of a lower three-hinged portal (Engel p193-05/06).
struct TieredOutwardHall {
    double lower_span = 11200.0;
    double outward_cantilever = 3400.0;
    double upper_span = 15200.0;
    double lower_height = 4400.0;
    double upper_height = 3800.0;
    int bents = 4;
    double bay_spacing = 4800.0;
    double width = 280.0;
};

// ═══════════════════════════════════════════════════════════════════════════
// Multi-Panel Vierendeel Frame Designs (Engel §3.2, pp. 194-199)
// ═══════════════════════════════════════════════════════════════════════════

/// Multi-bay Vierendeel hall whose vertical post widths widen from midspan toward the end supports to resist shear (Engel p195-07/08).
struct ColumnGradatedVierendeel {
    double span = 21000.0;
    int panels = 7;
    double pier_height = 3800.0;
    double frame_depth = 3200.0;
    int bents = 3;
    double bay_spacing = 5400.0;
    double thickness = 280.0;
    double chord_depth = 380.0;
    double min_post_width = 220.0;
    double max_post_width = 560.0;
};

/// Double-cantilevered Vierendeel bridge on central tapered piers with shear-gradated panel widths (Engel p195-09/10).
struct BayGradatedVierendeel {
    double span = 24000.0;
    int panels = 8;
    double end_bay_ratio = 2.3;
    double pier_height = 4000.0;
    double frame_depth = 3200.0;
    double hall_depth = 5200.0;
    double thickness = 280.0;
    double chord_depth = 380.0;
    double post_width = 280.0;
};

/// Open biaxial concentric `#`-grid of story-deep multi-panel Vierendeel frames on eight perimeter columns (Engel p197-01 top).
struct ConcentricVierendeelGrid {
    double size = 24000.0;
    double pier_height = 4600.0;
    double frame_depth = 3200.0;
    double thickness = 300.0;
    double chord_depth = 380.0;
    double post_width = 300.0;
};

/// Multi-storey open multi-panel Vierendeel frames stacked crosswise with two-way cantilevers (Engel p197-01 bottom).
struct CrosswiseStackedVierendeel {
    double length = 21600.0;
    int panels = 6;
    double pier_height = 4000.0;
    double frame_depth = 2800.0;
    int storeys = 3;
    double thickness = 280.0;
    double chord_depth = 340.0;
    double post_width = 280.0;
};

// ═══════════════════════════════════════════════════════════════════════════
// Cellular Slab Box Frame Designs (`Plattenrahmen`, Engel §3.4, p. 209)
// ═══════════════════════════════════════════════════════════════════════════

/// Open cellular CLT box-frame portals with a raised central cross-box (Engel p209-01 #1, `Offene Plattenrahmen`).
struct OpenBoxFrames {
    double bay_width = 5400.0;
    double depth = 7200.0;
    double height = 3400.0;
    double thickness = 200.0;
};

/// Closed cellular CLT box-frame grid elevated on pilotis columns with courtyard skylights and side openings (Engel p209-01 #2).
struct ClosedPilotisBox {
    double grid_size = 18000.0;
    double tube_width = 4800.0;
    double pier_height = 3600.0;
    double box_height = 3200.0;
    double thickness = 200.0;
};

/// Multi-storey staggered and cantilevered CLT box frames over ground portal piers (Engel p209-01 #3, `Mehrgeschoss-Plattenrahmen`).
struct CantileveredMultiBox {
    double tube_width = 5200.0;
    double box_height = 3200.0;
    double pier_height = 3400.0;
    double thickness = 200.0;
};

/// Four-level crosswise-stacked tubular CLT box frames with alternating X/Y cantilevers (Engel p209-01 #4, `Kreuzweise gestapelte Plattenrahmen`).
struct CrosswiseStackedBoxes {
    double length = 20000.0;
    double tube_width = 4600.0;
    double pier_height = 3400.0;
    double box_height = 3000.0;
    int levels = 3;
    double thickness = 200.0;
};

// ═══════════════════════════════════════════════════════════════════════════
// Japanese Timber Frame Designs (Wagoya, Hanegi, Kumimono, Igeta)
// ═══════════════════════════════════════════════════════════════════════════

/// Traditional Japanese *kyōro-gumi wagoya* (`京呂組和小屋`) roof frame on stone *soseki* plinths with penetrating *nuki* ties and optional *engawa* veranda.
struct WagoyaRoofFrame {
    double span = 7280.0; // Main hall (*moya*) transverse span along X (4 *ken*).
    double engawa_aisle = 0.0; // Optional right-side *engawa* / *hisashi* veranda width along +X (e.g. 1820 mm = 1 *ken*).
    double eaves_height = 3300.0; // Main *nokigeta* top / rafter soffit datum above ground.
    double roof_pitch = 0.45; // Roof rise-over-run (`4.5 sun` pitch).
    int purlin_bays = 3; // Slope subdivisions per half-span (`purlin_bays - 1` rows of *moya* purlins per side + *munagi* ridge).
    int bents = 4; // Number of transverse bents along Y.
    double bay_spacing = 3640.0; // Longitudinal spacing between bents (2 *ken*).
    double eaves_left = 1350.0; // Left *taruki* eave projection past `x = 0`.
    double eaves_right = 1500.0; // Right *taruki* eave projection past outermost right column row.
    double gable_overhang = 910.0; // Longitudinal purlin and roof projection past end bents (0.5 *ken*).
    double column_size = 210.0; // Square *hashira* post width.
    double hari_depth = 300.0; // Midspan depth of cambered *kyōro-bari* main tie beams.
    double keta_depth = 230.0; // Depth of longitudinal *nokigeta* eave girders.
    double purlin_size = 165.0; // Width/depth of *moya* purlins, *munagi* ridgepole, and *koyazuka* struts.
    double rafter_width = 80.0; // Width of *taruki* common rafters.
    double rafter_depth = 115.0; // Depth of *taruki* common rafters.
    double rafter_spacing = 455.0; // Spacing of *taruki* rafters along Y (0.25 *ken*).
};

/// Traditional Japanese *noyane* (`野屋根`) double-roof *hanegi* (`桔木`) lever-beam eaves with two-tier *ji-daruki* and *hien-daruki* rafters.
struct HanegiLeverFrame {
    double moya_span = 3640.0; // Inner core (*moya*) column span along X (2 *ken*).
    double aisle_span = 1820.0; // Side aisle (*hisashi*) span from *moya* column to outer *gawa-bashira* wall column (1 *ken*).
    double eave_overhang = 2900.0; // Deep *futatsu-daruki* eave projection past outer wall columns.
    bool double_sided = true; // True for symmetric two-sided hall; false for single-sided deep *engawa* shelter on +X.
    double eaves_height = 3200.0; // Rafter soffit datum above outer *marugeta* wall girder.
    double ji_pitch = 0.24; // Slope of lower exposed base rafters (*ji-daruki*).
    double hien_pitch = 0.13; // Gentler upward-tilted slope of outer flying rafters (*hien-daruki*).
    double hanegi_pitch = 0.27; // Steeper lever angle of concealed *hanegi* beams pivoting over *hanegi-makura*.
    double noyane_pitch = 0.39; // Outer weather-roof slope (*no-daruki*) enclosing the *noyane* attic.
    int bents = 3; // Number of column bents along Y.
    double bay_spacing = 3640.0; // Longitudinal spacing between column bents (2 *ken*).
    int levers_per_bay = 2; // *Hanegi* lever subdivisions per bay along Y (`>= 1`).
    double gable_overhang = 910.0; // Longitudinal purlin projection past end bents.
    double column_size = 240.0; // Square *hashira* column width.
    double lever_width = 150.0; // Width of tapered *hanegi* lever beams.
    double lever_root_depth = 260.0; // Depth of *hanegi* lever beams over fulcrum and inner tail.
    double lever_tip_depth = 130.0; // Tapered depth of *hanegi* lever beams above outer *kayaoi*.
    double rafter_spacing = 455.0; // Spacing of *ji-daruki*, *hien-daruki*, and *no-daruki* rafters.
};

/// Traditional *kiwari*-proportioned Japanese *kumimono* (`組物 / 斗組`) stepped bracket hall (*Wayō degumi/mitesaki* and *Zenshūyō tsume-gumi*).
struct KumimonoBracketFrame {
    double bay_x = 4550.0; // Column bay span along X (2.5 *ken*).
    double bay_y = 4550.0; // Column bay span along Y (2.5 *ken*).
    int bays_x = 1; // Number of column bays along X (`>= 1`).
    int bays_y = 1; // Number of column bays along Y (`>= 1`).
    int steps = 2; // Outward *tesaki* corbel steps (`1`: *degumi*, `2`: *futatesaki*, `3`: *mitesaki*).
    int intercolumnar_sets = 0; // Packed *tsume-gumi* bracket complexes per bay along the *daiwa* (`0`: *Wayō*, `>= 1`: *Zenshūyō*).
    double column_height = 3100.0; // *Hashira* height from *soseki* plinth to top of *kashiranuki*.
    double column_size = 280.0; // Square *hashira* pillar width (`D`, the *kiwari* master module).
    double step_projection = 330.0; // Outward projection (*de*) per *tesaki* step (`~1.18 D`).
    double corner_tail = 420.0; // Projecting cruciform tail of *daiwa* and *marugeta* eaves rings.
};

/// Japanese *igeta-gumi* (`井桁組`) crossed-beam structure: either castle-jointed (*igeta-shikuchi*) coffered grillage or twin-cheek *hasami-bari* spatial lattice.
struct IgetaCrossedFrame {
    double bay_x = 3640.0; // Column grid spacing along X (2 *ken*).
    double bay_y = 3640.0; // Column grid spacing along Y (2 *ken*).
    int bays_x = 2; // Number of column bays along X (`>= 1`).
    int bays_y = 2; // Number of column bays along Y (`>= 1`).
    int subdivisions = 2; // Coffered beam subdivisions per bay when `paired_beams` is false (`>= 1`).
    int levels = 1; // Vertical *igeta* beam levels clasping continuous columns (`1..3`).
    bool paired_beams = false; // True for twin *hasami-bari* (`井`) cheek-clamping beams around every column; false for castle-jointed single beams.
    double lap_ratio = 1.0; // Cross-lap housing share (`1.0`: flush *ai-kaki*; `0.35`: cogged *watari-ago*).
    double cantilever = 1200.0; // Four-sided `#` *igeta* beam overhang past outer column lines.
    double height = 3000.0; // Clear height to lowest *igeta* beam soffit (or total shaft height for multi-level lattices).
    bool perimeter_columns_only = false; // When true, omits interior columns for an open hall.
    double column_size = 250.0; // Square *hashira* column width.
    double beam_width = 140.0; // Width of *igeta* beams.
    double beam_depth = 260.0; // Depth of *igeta* beams.
};

// ═══════════════════════════════════════════════════════════════════════════
// European & Alpine Historic Roof & Barn Frames (Hewett 1980; Kolb 2024 B10)
// ═══════════════════════════════════════════════════════════════════════════

/// Medieval English Gothic open *hammerbeam* hall frame eliminating the main tie-beam via arch-braced projecting hammerbeams and hammer-posts.
struct HammerbeamFrame {
    double span = 9600.0; // Clear hall span between outer wall post centerlines along X.
    double wall_height = 4200.0; // Wall post height to underside of hammerbeams.
    double roof_pitch = 0.85; // Steep Gothic roof rise-over-run (`~40 deg`).
    double hammer_projection = 1850.0; // Inward cantilever of hammerbeams from wall centerline.
    int bents = 4; // Number of principal hammerbeam bents along Y.
    double bay_spacing = 4000.0; // Longitudinal bay spacing between bents.
    double gable_overhang = 750.0; // Longitudinal purlin projection past end bents.
    double eaves_overhang = 600.0; // Rafter eave overhang past outer wall line.
    double post_size = 280.0; // Width/depth of wall posts and principal timber bents.
    double beam_depth = 320.0; // Depth of hammerbeams and upper collar beams.
    double rafter_width = 90.0; // Width of common rafters.
    double rafter_depth = 150.0; // Depth of common rafters.
    double rafter_spacing = 500.0; // Spacing of common rafters along Y.
};

/// Medieval curved *cruck* barn with full-height inward-arching blades, collar beam, spur ties, low aisle walls, and trench purlins.
struct CruckFrame {
    double span = 8400.0; // Total building width between outer aisle wall centerlines along X.
    double cruck_foot_span = 6600.0; // Span between curved cruck blade feet on padstones.
    double wall_height = 2600.0; // Outer wall-plate / spur-tie height.
    double collar_height = 4400.0; // Elevation of halved collar beam tying the cruck blades.
    double ridge_height = 6800.0; // Roof ridge soffit apex height.
    int bents = 4; // Number of cruck bents along Y.
    double bay_spacing = 4200.0; // Longitudinal bay spacing between cruck bents.
    double gable_overhang = 700.0; // Longitudinal purlin projection past end bents.
    double eaves_overhang = 550.0; // Rafter eave overhang past outer aisle walls.
    double blade_width = 240.0; // Thickness of curved cruck blades along Y.
    double blade_knee_depth = 460.0; // Horizontal depth of cruck blades at the elbow/knee.
    double blade_tip_depth = 240.0; // Depth of cruck blades at foot and ridge saddle.
    double rafter_spacing = 525.0; // Spacing of common rafters along Y.
};

/// Alpine / Central European *Liegender Dachstuhl* (inclined-strut purlin roof frame with twin *Zangen* collars and *Hängepfosten*, Kolb 2024 B10.40).
struct LiegenderStuhlFrame {
    double span = 9600.0; // Exterior wall post span along X.
    double wall_height = 3000.0; // Ground storey height to underside of *Bundbalken* tie beams.
    double roof_pitch = 0.72; // Roof slope rise-over-run (`~36 deg`).
    int bents = 4; // Number of principal *Bundgespärre* bents along Y.
    double bay_spacing = 4000.0; // Longitudinal bay spacing between bents.
    double gable_overhang = 800.0; // Longitudinal purlin projection past end bents.
    double eaves_overhang = 850.0; // Eaves projection past exterior walls.
    double post_size = 220.0; // Square exterior wall post width.
    double tie_depth = 280.0; // Depth of transverse *Bundbalken* tie beams.
    double strut_size = 200.0; // Cross-section size of raking *liegende Stuhlsäulen* and *Hängepfosten*.
    double zange_width = 95.0; // Thickness of each twin *Zange* clamping collar cheek.
    double zange_depth = 220.0; // Depth of twin *Zangen* clamping collars.
    double rafter_spacing = 500.0; // Spacing of *Sparren* common rafters along Y.
};

/// Medieval three-aisled tithe barn (*Dreischiffige Hallenscheune*) with tall nave arcade posts, knee-braced arcade plates, queen-post attic, and sweeping aisles.
struct AisledBarnFrame {
    double nave_span = 6400.0; // Central nave span between interior arcade post rows.
    double aisle_span = 2600.0; // Side aisle width on each side of the nave.
    double arcade_height = 5000.0; // Height to top of longitudinal arcade plates.
    double roof_pitch = 0.78; // Continuous roof slope across nave and side aisles.
    int bents = 4; // Number of transverse bents along Y.
    double bay_spacing = 4400.0; // Longitudinal bay spacing between bents.
    double gable_overhang = 750.0; // Longitudinal purlin projection past end bents.
    double eaves_overhang = 650.0; // Rafter eave overhang past outer aisle walls.
    double arcade_post_size = 290.0; // Square interior arcade post width.
    double aisle_post_size = 210.0; // Square outer aisle wall post width.
    double tie_depth = 300.0; // Depth of main nave tie beams.
    double rafter_spacing = 550.0; // Spacing of common rafters along Y.
};

// ═══════════════════════════════════════════════════════════════════════════
// Vernacular Wall-and-Roof Systems (Fachwerk, Blockbau, Stavkirke, Gasshō)
// ═══════════════════════════════════════════════════════════════════════════

/// Jettied two-storey Central European half-timbered *Fachwerkbau* with sills, posts, *Streben*, *Andreaskreuze*, cantilevered jetty joists, and *Kehlbalkendach* (Kolb 2024 B4.20).
struct FachwerkFrame {
    double width_x = 6400.0; // Ground-floor frame width along X.
    double length_y = 8000.0; // Ground-floor frame length along Y.
    double ground_height = 2850.0; // Ground-storey height from sill bottom to floor joist soffit.
    double upper_height = 2700.0; // Upper-storey height from jetty sill bottom to roof tie soffit.
    double jetty_overhang = 520.0; // Outward *Vorkragung* overhang of upper storey on both eaves sides.
    double roof_pitch = 0.88; // Steep *Kehlbalkendach* collar-rafter roof pitch.
    double post_size = 180.0; // Square *Pfosten* / *Riegel* / *Streben* timber thickness.
    double joist_depth = 210.0; // Depth of cantilevered floor and roof tie joists (*Balkenlage*).
    double rafter_spacing = 615.0; // Spacing of floor joists and coupled collar rafters along Y.
};

/// Alpine / Tyrolean *Blockbau / Strickbau* interlocked squared-log chalet with *Gwätt* corner laps, framed openings, corbeled gable purlin brackets, and wide eaves (Kolb 2024 B4.10).
struct AlpineBlockbauFrame {
    double span_x = 6200.0; // Width between longitudinal log wall centerlines along X.
    double length_y = 7400.0; // Length between transverse gable log wall centerlines along Y.
    int wall_courses = 11; // Number of full perimeter horizontal log courses up to eaves.
    double course_height = 220.0; // Vertical height of each squared log course.
    double log_thickness = 170.0; // Wall thickness of squared logs.
    double vorholz = 280.0; // Projecting *Gwätt* log end length past corner intersections.
    double roof_pitch = 0.48; // Shallow Alpine chalet roof pitch (`~26 deg`).
    double corbel_step = 210.0; // Outward step per upper gable course forming purlin brackets.
    double gable_overhang = 1250.0; // Purlin projection past gable log walls along Y.
    double eaves_overhang = 1150.0; // Rafter overhang past longitudinal log walls along X.
    double rafter_spacing = 560.0; // Spacing of heavy Alpine *Sparren* rafters along Y.
};

/// Medieval Norwegian raised-nave *Stavkirke* mast frame with crossed *grunnstokker* ground-sill raft, tall continuous *staver* masts, ambulatory *svalgang*, and *saksesperrer* scissor roof.
struct StavkirkeFrame {
    double nave_span = 4600.0; // Central square/rectangular raised-nave mast span.
    double aisle_width = 1550.0; // Surrounding ambulatory (*omgang / svalgang*) width on all four sides.
    double aisle_height = 3100.0; // Outer ambulatory wall-plate height above ground.
    double mast_height = 6800.0; // Total height of continuous inner *staver* mast columns.
    double nave_roof_pitch = 1.15; // Steep Nordic upper nave roof slope (`~49 deg`).
    int bays = 2; // Subdivisions per side of the central mast ring (`>= 2`).
    double stave_size = 270.0; // Width/diameter of main *staver* mast columns.
    double sill_depth = 260.0; // Depth of crossed *grunnstokker* ground sills.
    double rafter_spacing = 540.0; // Spacing of nave scissor rafters along Y.
};

/// Japanese *Gasshō-zukuri* (`合掌造り`) snow-country farmhouse with *jikugumi* ground frame, projecting *chōna-bari* tie beams, and steep `~60 deg` multi-loft *sasu* A-frame.
struct GasshoZukuriFrame {
    double span = 8400.0; // Main hall span along X.
    double ground_height = 2900.0; // Ground *hashira* height to *nokigeta* / *chōna-bari* seat.
    double sasu_pitch = 1.58; // Steep snow-shedding *gasshō* A-frame pitch (`~58 deg`).
    int loft_levels = 2; // Usable attic floor tiers (*yanaka-bari*) inside the *gasshō* triangle (`1..3`).
    int bents = 4; // Number of structural bents along Y.
    double bay_spacing = 3640.0; // Longitudinal spacing between bents (2 *ken*).
    double gable_overhang = 910.0; // Purlin projection past end bents.
    double eaves_overhang = 950.0; // Lower eave overhang past outer columns.
    double column_size = 240.0; // Square *hashira* post width.
    double hari_depth = 330.0; // Depth of heavy *chōna-bari* tie beams.
    double sasu_size = 200.0; // Cross-section of primary *sasu* A-frame blades.
    double rafter_spacing = 455.0; // Spacing of light roof rafters (*taruki* / *yanaka*) along Y.
};

// ═══════════════════════════════════════════════════════════════════════════
// East Asian Monumental & Contemporary CNC Skeleton Frames (Liang; Kolb B6)
// ═══════════════════════════════════════════════════════════════════════════

/// Classical Chinese *Tailiang* (`抬梁`) tiered-beam hall with hypostyle columns, stacked transverse *liang* beams on *tuofeng* blocks, and *Juzhe* (`举折`) concave roof curve.
struct TailiangPalaceFrame {
    double moya_span = 5200.0; // Central core (*mingjian / neizhu*) span between tall inner *jin-zhu* columns.
    double aisle_span = 2200.0; // Side aisle (*lang*) span from *jin-zhu* to outer *yan-zhu* eaves columns.
    double eaves_height = 3400.0; // Outer *yan-zhu* eaves purlin soffit height.
    double base_pitch = 0.34; // Gentle lower eave slope (`juzhe` outer segment).
    double mid_pitch = 0.50; // Intermediate roof slope (`juzhe` middle segment).
    double ridge_pitch = 0.68; // Steep upper roof slope approaching the ridge (`juzhe` crown segment).
    int bents = 4; // Number of transverse *tailiang* bents along Y.
    double bay_spacing = 3800.0; // Longitudinal bay spacing between bents.
    double gable_overhang = 950.0; // Longitudinal purlin projection past end bents.
    double eaves_overhang = 1350.0; // Deep飞檐 (*feiyan*) eaves projection past outer columns.
    double column_size = 260.0; // Column width of *jin-zhu* and *yan-zhu* pillars.
    double beam_depth = 280.0; // Depth of tiered *liang* beams.
    double rafter_spacing = 475.0; // Spacing of segmented *chuan* rafters along Y.
};

/// Japanese *Kakezukuri* (`懸造り`) stepped cliff-side lattice stage (Kiyomizu-dera type) with tall graduated *tsuka-bashira* stilts laced by multi-tier X/Y *nuki* under an overhanging *butai* deck.
struct KakezukuriStageFrame {
    int bays_x = 3; // Number of bays stepping down the cliff slope along +X (`>= 2`).
    int bays_y = 3; // Number of bays along the hillside contour Y (`>= 2`).
    double bay_x = 2730.0; // Transverse bay spacing along X (1.5 *ken*).
    double bay_y = 3185.0; // Longitudinal bay spacing along Y (1.75 *ken*).
    double upslope_height = 2600.0; // Shortest stilt height at upslope row `ix = 0` below stage beams.
    double slope_drop_per_bay = 1650.0; // Hillside elevation drop per bay along +X (`z_ground <= 0` shifted to `>= 0`).
    double stage_cantilever = 1450.0; // Downslope overhanging *butai* stage cantilever past outermost stilt row.
    int nuki_levels = 3; // Number of horizontal X/Y *nuki* bracing horizons through the stilt forest.
    double column_size = 250.0; // Width of tall *tsuka-bashira* stilt pillars.
    double beam_depth = 270.0; // Depth of primary *butai* stage girders.
    double balustrade_height = 960.0; // Height of perimeter wooden stage railing (*kōran*).
};

/// Contemporary CNC multi-storey four-part cruciform column & continuous two-way beam skeleton (Kolb 2024 B6.43, *Swatch Campus / Tamedia* type).
struct CruciformSkeletonFrame {
    int bays_x = 2; // Number of structural bays along X (`>= 1`).
    int bays_y = 2; // Number of structural bays along Y (`>= 1`).
    double bay_x = 4800.0; // Grid spacing along X.
    double bay_y = 4800.0; // Grid spacing along Y.
    int storeys = 3; // Number of suspended floor/roof storeys (`>= 1`).
    double storey_height = 3300.0; // Floor-to-floor storey height.
    double cantilever = 900.0; // Perimeter overhang of continuous X and Y beams past outer column clusters.
    double stem_size = 130.0; // Square cross-section of each of the 4 stems per cruciform column cluster.
    double channel_width = 140.0; // Clear central X/Y channel width (= width of continuous beams threading through).
    double beam_depth = 280.0; // Depth of continuous X and Y primary beams.
    double joist_spacing = 1200.0; // Spacing of flush secondary floor joists between beams.
};

/// Contemporary multi-storey forked / twin-cheek column skeleton (*Gabelstütze / Zangenstütze*, Kolb 2024 B6.42 & B6.47) with infill bearing blocks and diagonal wind bracing.
struct ForkedColumnFrame {
    int bays_x = 2; // Number of primary girder spans along X (`>= 1`).
    int bays_y = 3; // Number of secondary joist bays along Y (`>= 1`).
    double bay_x = 5600.0; // Span of continuous primary girders along X.
    double bay_y = 4200.0; // Spacing of forked column bents along Y.
    int storeys = 3; // Number of storeys (`>= 1`).
    double storey_height = 3300.0; // Floor-to-floor storey height.
    double cantilever = 850.0; // Overhang of continuous primary girders past outer forked columns.
    double cheek_width = 110.0; // Thickness along Y of each twin column cheek.
    double cheek_depth = 280.0; // Depth along X of each twin column cheek.
    double beam_width = 150.0; // Width of continuous primary girders passing between the twin cheeks.
    double beam_depth = 340.0; // Depth of continuous primary girders.
    double joist_spacing = 1050.0; // Spacing of secondary longitudinal floor joists along X.
};

// ═══════════════════════════════════════════════════════════════════════════
// Takenaka Carpentry Tools Museum Masterworks (Kobe — Nishioka, Ogawa, Nakamura)
// ═══════════════════════════════════════════════════════════════════════════

/// Full-scale Nara Tempyō Buddhist hall cutaway section after the 7 m atrium model of **Tōshōdai-ji Kondō** (`唐招提寺金堂`, c. 781 CE) at Takenaka Carpentry Tools Museum: entasis columns, three-step *Wayō mitesaki* pierced by diagonal *odaruki* (`尾垂木`) tail rafters, *tsunagi-kōryō* & *daikōryō* (`大虹梁`) rainbow beams, solid *ita-kaerumata* (`板蟇股`) struts, and two-tier *fukudaruki* eaves.
struct ToshodaijiKondoFrame {
    double moya_span = 4800.0; // High central sanctuary (*moya*) span between inner *moya-bashira* columns.
    double hisashi_span = 2600.0; // Flanking aisle / open *fukihanachi* colonnade span on both `-X` and `+X`.
    double eaves_height = 3900.0; // Outer colonnade *daiwa* crown elevation.
    double eave_overhang = 2650.0; // Deep two-tier *fukudaruki* eaves projection beyond outer colonnade.
    int bents = 3; // Number of transverse structural bents (`>= 2`; `3` = 2-bay museum cutaway section).
    double bay_spacing = 3600.0; // Longitudinal column bay spacing along Y.
    double gable_overhang = 850.0; // Longitudinal purlin projection past end bents.
    double column_size = 360.0; // Base/neck diameter `D` of barrel-entasis (*dōbari*) pillars.
    double roof_pitch = 0.44; // Upper *moya* roof pitch.
    double rafter_spacing = 400.0; // Spacing of *ji-daruki* and *hien-daruki* rafters along Y.
};

/// Kamakura *Daibutsuyō* (`大仏様`) penetrating-arm monumental frame after Chōgen's **Jōdo-ji Jōdodō** (1192) & **Tōdai-ji Nandaimon** (1199), featured in Takenaka Museum's *KIGUMI* exhibition: tall uninterrupted columns pierced directly through their trunks by multi-tier *sashi-hijiki* (`挿肘木`), *tōri-hijiki* (`通し肘木`), orthogonal *nuki* cages, and stacked *kōryō* rainbow beams.
struct DaibutsuyoFrame {
    double moya_span = 5000.0; // Central *moya* span between tall inner columns.
    double aisle_span = 2400.0; // Flanking aisle span to outer perimeter columns.
    double column_height = 5800.0; // Unbroken height of outer columns (inner columns rise with roof slope).
    int sashi_tiers = 5; // Number of stacked *sashi-hijiki* bracket tiers piercing the column trunks (`3..6`).
    double step_proj = 330.0; // Progressive outward cantilever step added per *sashi-hijiki* tier.
    int bents = 3; // Number of transverse bents along Y (`>= 2`).
    double bay_spacing = 3800.0; // Longitudinal bay spacing along Y.
    double gable_overhang = 900.0; // Longitudinal purlin projection past end bents.
    double column_size = 380.0; // Massive column trunk diameter `D`.
    double roof_pitch = 0.42; // Exposed *keshō-yaneura* roof pitch.
    double rafter_spacing = 420.0; // Spacing of exposed rafters along Y.
};

/// Multi-storey Japanese pagoda frame after Master Mitsuo Ogawa's **Hōryū-ji Gojūnotō** (`法隆寺五重塔`, c. 680 CE) structural model in Zone 1 of Takenaka Carpentry Tools Museum: mechanically decoupled central *shinbashira* (`心柱`) seismic mast on a *shinso* stone, optional ground *mokoshi* (`裳階`) pentice skirt, diminishing (*teigen*) stacked storeys, *kumohijiki* cloud brackets, and four-sided compound-mitered hip (*sumigi* `隅木`) roofs.
struct FiveStoreyPagodaFrame {
    int tiers = 5; // Number of stacked pagoda roof tiers (`3..5`; `5` = *Gojūnotō*).
    double base_core_span = 3600.0; // Ground-storey 3-bay column ring width (`b_1`).
    double top_diminution = 0.52; // Asuka ~50% top-to-bottom core diminution ratio (`b_top / b_1`).
    double tier_height = 1720.0; // Structural storey-to-storey rise per tier.
    double base_eave_overhang = 1750.0; // Ground-tier cantilevered eave projection beyond column ring.
    bool mokoshi = true; // Adds Asuka-period ground-storey *mokoshi* (`裳階`) pentice skirt roof.
    double shinbashira_size = 360.0; // Base width of the decoupled central *shinbashira* (`心柱`) mast.
    double column_size = 230.0; // Ground-tier perimeter column width.
    double roof_pitch = 0.45; // Slope of four-sided pagoda hipped eaves.
    double rafter_spacing = 360.0; // Rafter spacing along each eave face.
};

/// Full-scale *sukiya-zukuri* teahouse skeleton model after **Daitoku-ji Gyokurin-in 'Sa-an'** (`大徳寺玉林院 蓑庵`, 1742) in Zone 6 of Takenaka Carpentry Tools Museum: slender *maruta* posts, S-curved central *nakabashira* (`中柱`) with hanging *sodekabe*, low *nijiriguchi* (`躙口`) entrance, exposed *take-komai* (`竹小舞`) bamboo wall-lath grid before clay plastering, and three-zone *shin-gyō-sō* (*kakekomi*, *hira*, *ochi*) ceiling under a cambered *matsu-maruta* log beam.
struct SukiyaTeahouseFrame {
    double width_x = 3180.0; // Transverse width across tea room and *tokonoma* alcove.
    double length_y = 3640.0; // Longitudinal depth of the teahouse pavilion.
    double eaves_height = 2280.0; // Intimate human-scale *sukiya* wall-plate height.
    double post_size = 105.0; // Slender `3.5-sun` cedar post diameter.
    double roof_pitch = 0.38; // Gentle *sukiya* gable roof pitch.
    double eaves_overhang = 780.0; // Sheltering *dobisashi* eaves overhang over the *nijiriguchi*.
    double gable_overhang = 520.0; // Gable verge overhang along Y.
    bool komai_grid = true; // Exposes orthogonal *take-komai* bamboo wall-lath grids inside wall bays.
    double rafter_spacing = 310.0; // Delicate *keshō-daruki* rafter spacing.
};

// ═══════════════════════════════════════════════════════════════════════════
// FrameGuide
// ═══════════════════════════════════════════════════════════════════════════

/// Geometric guide of a section-active timber frame or cellular box-frame structure.
class FrameGuide : public wood_session::WoodSession {
public:
    /// A guide from explicit support, member, and plate tables, translated along x by offset_x.
    FrameGuide(
        const std::vector<SupportSpec>& supports,
        const std::vector<MemberSpec>& members,
        const std::vector<PlateSpec>& plates,
        double offset_x = 0.0,
        const std::string& name = "frame_guide",
        const std::vector<BlockSpec>& blocks = {}
    );

    /// Portal, gable, articulated, and tiered hinged frames (Engel §3.2).
    explicit FrameGuide(const TwoHingedPortal& design, double offset_x = 0.0);
    explicit FrameGuide(const ThreeHingedGable& design, double offset_x = 0.0);
    explicit FrameGuide(const ArticulatedTFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const DoubledColumnCantilever& design, double offset_x = 0.0);
    explicit FrameGuide(const CoupledTwoHinged& design, double offset_x = 0.0);
    explicit FrameGuide(const CoupledThreeHinged& design, double offset_x = 0.0);
    explicit FrameGuide(const TieredClerestoryHall& design, double offset_x = 0.0);
    explicit FrameGuide(const TieredOutwardHall& design, double offset_x = 0.0);

    /// Shear-gradated, concentric, and crosswise-stacked Vierendeel frames (Engel §3.2).
    explicit FrameGuide(const ColumnGradatedVierendeel& design, double offset_x = 0.0);
    explicit FrameGuide(const BayGradatedVierendeel& design, double offset_x = 0.0);
    explicit FrameGuide(const ConcentricVierendeelGrid& design, double offset_x = 0.0);
    explicit FrameGuide(const CrosswiseStackedVierendeel& design, double offset_x = 0.0);

    /// Open, pilotis, multi-storey, and crosswise-stacked CLT box frames (`Plattenrahmen`, Engel §3.4).
    explicit FrameGuide(const OpenBoxFrames& design, double offset_x = 0.0);
    explicit FrameGuide(const ClosedPilotisBox& design, double offset_x = 0.0);
    explicit FrameGuide(const CantileveredMultiBox& design, double offset_x = 0.0);
    explicit FrameGuide(const CrosswiseStackedBoxes& design, double offset_x = 0.0);

    /// Japanese timber frame systems: *wagoya* roof frame, *hanegi* lever eaves, *kumimono* brackets, and *igeta* crossed beams.
    explicit FrameGuide(const WagoyaRoofFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const HanegiLeverFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const KumimonoBracketFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const IgetaCrossedFrame& design, double offset_x = 0.0);

    /// European & Alpine historic roof and barn frames: Gothic hammerbeam, curved cruck, *Liegender Dachstuhl*, and three-aisled barn.
    explicit FrameGuide(const HammerbeamFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const CruckFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const LiegenderStuhlFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const AisledBarnFrame& design, double offset_x = 0.0);

    /// Vernacular wall-and-roof systems: jettied *Fachwerk*, Alpine *Blockbau*, Norwegian *Stavkirke*, and Japanese *Gasshō-zukuri*.
    explicit FrameGuide(const FachwerkFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const AlpineBlockbauFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const StavkirkeFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const GasshoZukuriFrame& design, double offset_x = 0.0);

    /// East Asian monumental & contemporary CNC skeleton systems: Chinese *Tailiang*, *Kakezukuri* cliff stage, cruciform cluster, and forked column.
    explicit FrameGuide(const TailiangPalaceFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const KakezukuriStageFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const CruciformSkeletonFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const ForkedColumnFrame& design, double offset_x = 0.0);

    /// Takenaka Carpentry Tools Museum masterworks: Tōshōdai-ji Kondō section, *Daibutsuyō* penetrating-arm hall, Hōryū-ji 5-storey pagoda, and *Sa-an* *sukiya* teahouse skeleton.
    explicit FrameGuide(const ToshodaijiKondoFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const DaibutsuyoFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const FiveStoreyPagodaFrame& design, double offset_x = 0.0);
    explicit FrameGuide(const SukiyaTeahouseFrame& design, double offset_x = 0.0);

    /// Pinned base shoes of the frame.
    const std::vector<SupportSpec>& supports() const {
        return _supports;
    }

    /// Straight and variable-depth bar members of the frame.
    const std::vector<MemberSpec>& members() const {
        return _members;
    }

    /// Planar CLT floor, wall, and ceiling plates of the frame.
    const std::vector<PlateSpec>& plates() const {
        return _plates;
    }

    /// Bearing blocks (`daito` and `makito`) of stepped bracket assemblies.
    const std::vector<BlockSpec>& blocks() const {
        return _blocks;
    }

    /// Bounding width along world X for laying out a row of frames.
    double span_x() const;

private:
    std::vector<SupportSpec> _supports;
    std::vector<MemberSpec> _members;
    std::vector<PlateSpec> _plates;
    std::vector<BlockSpec> _blocks;

    void shift_x(double dx);
    void draw();
};

// ═══════════════════════════════════════════════════════════════════════════
// FrameDesign
// ═══════════════════════════════════════════════════════════════════════════

/// Named factory building a `FrameGuide` at a given x-offset along a row.
struct FrameDesign {
    std::string name; // Group and frame name.
    std::function<FrameGuide(double)> make; // Guide builder at x.

    FrameDesign(const std::string& name, const std::function<FrameGuide(double)>& make);
};

} // namespace wood_frame
