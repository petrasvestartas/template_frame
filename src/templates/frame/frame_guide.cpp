#include "pch.h"
#include "src/templates/frame/frame_guide.h"

using namespace laika_cpp;
using namespace wood_session;

namespace wood_frame {

namespace {

const Vector X(1.0, 0.0, 0.0);
const Vector Y(0.0, 1.0, 0.0);
const Vector Z(0.0, 0.0, 1.0);

Polyline close_pts(std::vector<Point> pts) {
    if (!pts.empty() && pts.front().distance(pts.back()) >= 1e-6)
        pts.push_back(pts.front());
    return Polyline(pts);
}

/// Cross-section rectangle in a vertical XZ bent at `y_c` (`width` along Y): `x` from `x_lo` to `x_hi` at elevation `z`.
Polyline leg_section_xz(double x_lo, double x_hi, double y_c, double width, double z) {
    const double hw = 0.5 * width;
    return close_pts({
        Point(x_lo, y_c - hw, z),
        Point(x_hi, y_c - hw, z),
        Point(x_hi, y_c + hw, z),
        Point(x_lo, y_c + hw, z),
    });
}

/// Cross-section rectangle of a rafter/girder running along +X in a vertical XZ bent at `y_c`: `[z_bot, z_top]` at station `x`.
Polyline rafter_section_xz(double x, double y_c, double width, double z_bot, double z_top) {
    const double hw = 0.5 * width;
    return close_pts({
        Point(x, y_c + hw, z_bot),
        Point(x, y_c - hw, z_bot),
        Point(x, y_c - hw, z_top),
        Point(x, y_c + hw, z_top),
    });
}

MemberSpec make_variable_member(
    const std::vector<Polyline>& sections,
    const std::vector<Plane>& cuts,
    const std::string& family,
    int stage,
    const std::vector<Mesh>& subtractions = {}
) {
    MemberSpec spec;
    spec.sections = sections;
    spec.axis = Line::from_points(
        Point::centroid(sections.front().open_points()),
        Point::centroid(sections.back().open_points())
    );
    spec.cuts = cuts;
    spec.subtractions = subtractions;
    spec.family = family;
    spec.stage = stage;
    return spec;
}

MemberSpec make_straight_member(
    const Point& a,
    const Point& b,
    double width,
    double depth,
    const Vector& up,
    const std::vector<Plane>& cuts,
    const std::string& family,
    int stage
) {
    MemberSpec spec;
    spec.axis = Line::from_points(a, b);
    spec.sections = profile_rectangle(width, depth);
    spec.up = up;
    spec.cuts = cuts;
    spec.family = family;
    spec.stage = stage;
    return spec;
}

SupportSpec make_shoe(double x, double y, double z, double col_min) {
    SupportSpec s;
    s.plane = Plane(Point(x, y, z), X, Y);
    s.base_size = std::clamp(col_min * 0.85, 140.0, 220.0);
    s.head_diameter = std::clamp(col_min * 0.70, 100.0, 160.0);
    s.height = 110.0;
    return s;
}

struct KneeMiter {
    Plane keep_leg;
    Plane keep_rafter;
};

/// Exact coplanar knee miter between a tapered outer portal leg (`side = -1` left, `+1` right) and a flat or pitched haunched rafter.
KneeMiter compute_portal_knee_miter(
    double x_out,
    double y_c,
    double side,
    double z_foot,
    double z_eaves,
    double d_foot,
    double d_knee,
    double d_raf_0,
    double d_raf_h,
    double s_haunch,
    double slope
) {
    const double inward = -side; // +1 for left leg, -1 for right leg
    const double h_leg = std::max(100.0, z_eaves - z_foot);
    const double alpha = (d_knee - d_foot) / h_leg;
    const double k_raf = slope - (d_raf_h - d_raf_0) / std::max(100.0, s_haunch);
    const double denom = std::max(0.15, 1.0 - alpha * k_raf);
    const double s_in = (d_knee - alpha * d_raf_0) / denom;
    const double z_in = z_eaves - d_raf_0 + k_raf * s_in;

    const Point k_out(x_out, y_c, z_eaves);
    const Vector keep_rafter = Vector(inward * (z_eaves - z_in), 0.0, s_in).normalized();
    return KneeMiter{
        Plane::from_point_normal(k_out, -keep_rafter),
        Plane::from_point_normal(k_out, keep_rafter),
    };
}

/// Builds a tapered outer portal leg (`side = -1` left at `x_out`, `+1` right at `x_out`) sliced at the top by `keep_leg`.
MemberSpec build_outer_leg(
    double x_out,
    double y_c,
    double width,
    double side,
    double z_foot,
    double z_eaves,
    double d_foot,
    double d_knee,
    const Plane& keep_leg,
    int stage
) {
    const double inward = -side;
    const double h_leg = std::max(100.0, z_eaves - z_foot);
    const double z_top_ext = z_eaves + 80.0;
    const double d_ext = d_foot + (d_knee - d_foot) * (z_top_ext - z_foot) / h_leg;

    auto sec_at = [&](double z, double d) {
        const double x0 = side < 0.0 ? x_out : (x_out - d);
        const double x1 = side < 0.0 ? (x_out + d) : x_out;
        return leg_section_xz(x0, x1, y_c, width, z);
    };
    const Plane bot_cut = Plane::from_point_normal(Point(x_out + inward * 0.5 * d_foot, y_c, z_foot), Z);
    return make_variable_member(
        {sec_at(z_foot - 20.0, d_foot), sec_at(z_top_ext, d_ext)},
        {bot_cut, keep_leg},
        "column",
        stage
    );
}

/// Builds a symmetric centered tapered column at `x_c` stopping squarely at `z_top`.
MemberSpec build_centered_taper_column(
    double x_c,
    double y_c,
    double width,
    double z_foot,
    double z_top,
    double d_foot,
    double d_top,
    int stage
) {
    return make_variable_member(
        {
            leg_section_xz(x_c - 0.5 * d_foot, x_c + 0.5 * d_foot, y_c, width, z_foot),
            leg_section_xz(x_c - 0.5 * d_top, x_c + 0.5 * d_top, y_c, width, z_top),
        },
        {},
        "column",
        stage
    );
}

/// Sloped half-lap cutter & end plane pair in XZ at `(x_hinge, y_c)` (`into_drop_x = +1` or `-1`).
std::pair<Plane, Mesh> make_xz_gerber_half_lap(
    double x_hinge,
    double y_c,
    double width,
    double z_top,
    double d_hinge,
    double lap_length,
    double into_drop_x,
    bool is_anchor
) {
    const double hl = 0.5 * lap_length;
    const double h_half = 0.5 * d_hinge;
    const double splay = std::min(22.0, 0.25 * hl);
    const double pad = 25.0;
    const double hw = 0.5 * width + pad;
    const double z_mid = z_top - h_half;
    const double z_bot = z_top - d_hinge;

    auto quad_z = [&](double xa, double xb, double z) {
        const double x_lo = std::min(xa, xb);
        const double x_hi = std::max(xa, xb);
        return close_pts({
            Point(x_lo, y_c - hw, z),
            Point(x_hi, y_c - hw, z),
            Point(x_hi, y_c + hw, z),
            Point(x_lo, y_c + hw, z),
        });
    };

    if (is_anchor) {
        const Point p_mid(x_hinge + into_drop_x * (hl - splay), y_c, z_mid);
        const Vector keep_n = Vector(-into_drop_x * h_half, 0.0, -splay).normalized();
        const double b0 = x_hinge + into_drop_x * (-hl + splay);
        const double b1 = x_hinge + into_drop_x * (hl + pad);
        const double t0 = x_hinge + into_drop_x * (-hl - splay * pad / h_half);
        const double t1 = x_hinge + into_drop_x * (hl + pad);
        return {
            Plane::from_point_normal(p_mid, keep_n),
            Mesh::loft({quad_z(b0, b1, z_mid)}, {quad_z(t0, t1, z_top + pad)}),
        };
    }

    const Point p_mid(x_hinge + into_drop_x * (-hl + splay), y_c, z_mid);
    const Vector keep_n = Vector(into_drop_x * h_half, 0.0, splay).normalized();
    const double b0 = x_hinge - into_drop_x * (hl + pad);
    const double b1 = x_hinge + into_drop_x * (hl + splay * pad / h_half);
    const double t0 = x_hinge - into_drop_x * (hl + pad);
    const double t1 = x_hinge + into_drop_x * (hl - splay);
    return {
        Plane::from_point_normal(p_mid, keep_n),
        Mesh::loft({quad_z(b0, b1, z_bot - pad)}, {quad_z(t0, t1, z_mid)}),
    };
}

std::vector<double> symmetric_gradated_bays(double total, int count, double end_ratio) {
    const int n = std::max(1, count);
    if (n == 1)
        return {total};
    std::vector<double> w(static_cast<size_t>(n), 1.0);
    double sum = 0.0;
    const double mid = 0.5 * (n - 1);
    for (int i = 0; i < n; ++i) {
        const double dist = mid > 0.0 ? std::abs(i - mid) / mid : 0.0;
        w[static_cast<size_t>(i)] = 1.0 + (end_ratio - 1.0) * dist;
        sum += w[static_cast<size_t>(i)];
    }
    for (double& val : w)
        val *= total / sum;
    return w;
}

/// Appends a multi-panel Vierendeel truss running from `origin` along horizontal unit `along` (`length`), `z0 .. z1`.
void append_vierendeel_elevation(
    std::vector<MemberSpec>& members,
    const Point& origin,
    const Vector& along,
    double length,
    double thickness,
    double z0,
    double z1,
    double chord_depth,
    const std::vector<double>& post_centers,
    const std::vector<double>& post_widths,
    int stage_base
) {
    const Point b_start(origin[0], origin[1], z0 + 0.5 * chord_depth);
    const Point b_end = b_start + along * length;
    members.push_back(
        make_straight_member(b_start, b_end, thickness, chord_depth, Z, {}, "chord_bottom", stage_base)
    );

    const double z_post_0 = z0 + chord_depth;
    const double z_post_1 = z1 - chord_depth;
    const Vector across(-along[1], along[0], 0.0);
    for (size_t i = 0; i < post_centers.size(); ++i) {
        const double pw = i < post_widths.size() ? post_widths[i] : post_widths.back();
        const Point p_xy = origin + along * post_centers[i];
        members.push_back(make_straight_member(
            Point(p_xy[0], p_xy[1], z_post_0),
            Point(p_xy[0], p_xy[1], z_post_1),
            thickness,
            pw,
            along,
            {},
            "post",
            stage_base + 1
        ));
    }

    const Point t_start(origin[0], origin[1], z1 - 0.5 * chord_depth);
    const Point t_end = t_start + along * length;
    members.push_back(
        make_straight_member(t_start, t_end, thickness, chord_depth, Z, {}, "chord_top", stage_base + 2)
    );
    (void)across;
}

/// Appends a tubular cellular CLT box-frame unit (`Plattenrahmen`): bottom slab `[z0, z0+t]`, two side walls `[z0+t, z1-t]`, top slab `[z1-t, z1]`.
void append_box_tube(
    std::vector<PlateSpec>& plates,
    const Point& origin_xy,
    const Vector& along,
    const Vector& across,
    double length,
    double tube_width,
    double z0,
    double z1,
    double t,
    int wall_segments,
    bool skylight,
    int stage_base
) {
    auto rect_plate = [&](const Point& p0, double len_a, double len_c, double za, double zb, const std::string& fam, int st) {
        const Polyline bot = Polyline::rectangle(Point(p0[0], p0[1], za), along, across, len_a, len_c);
        const Polyline top = Polyline::rectangle(Point(p0[0], p0[1], zb), along, across, len_a, len_c);
        PlateSpec ps;
        ps.bottom = bot;
        ps.top = top;
        ps.family = fam;
        ps.stage = st;
        return ps;
    };

    // 1. Bottom slab `[z0, z0 + t]`.
    plates.push_back(rect_plate(origin_xy, length, tube_width, z0, z0 + t, "slab_bottom", stage_base));

    // 2. Left and right side walls `[z0 + t, z1 - t]`, optionally perforated into piers with window openings.
    const int n_seg = std::max(1, wall_segments);
    if (n_seg == 1) {
        plates.push_back(rect_plate(origin_xy, length, t, z0 + t, z1 - t, "wall", stage_base + 1));
        plates.push_back(
            rect_plate(origin_xy + across * (tube_width - t), length, t, z0 + t, z1 - t, "wall", stage_base + 1)
        );
    } else {
        // Alternate solid shear wall piers with clear window openings along the tube sides.
        const double open_w = 0.24 * length / std::max(1, n_seg - 1);
        const double pier_w = (length - (n_seg - 1) * open_w) / n_seg;
        for (int k = 0; k < n_seg; ++k) {
            const double s0 = k * (pier_w + open_w);
            plates.push_back(
                rect_plate(origin_xy + along * s0, pier_w, t, z0 + t, z1 - t, "wall", stage_base + 1)
            );
            plates.push_back(rect_plate(
                origin_xy + along * s0 + across * (tube_width - t),
                pier_w,
                t,
                z0 + t,
                z1 - t,
                "wall",
                stage_base + 1
            ));
        }
    }

    // 3. Top ceiling/floor slab `[z1 - t, z1]`, with optional central skylight cutout.
    PlateSpec top_ps = rect_plate(origin_xy, length, tube_width, z1 - t, z1, "slab_top", stage_base + 2);
    if (skylight && length > 3200.0 && tube_width > 2400.0) {
        const double hole_l = 0.28 * length;
        const double hole_w = 0.44 * tube_width;
        const Point h0 = origin_xy + along * (0.5 * (length - hole_l)) + across * (0.5 * (tube_width - hole_w));
        const Polyline hb = Polyline::rectangle(Point(h0[0], h0[1], z1 - t), across, along, hole_w, hole_l);
        const Polyline ht = Polyline::rectangle(Point(h0[0], h0[1], z1), across, along, hole_w, hole_l);
        top_ps.holes_bottom.push_back(hb);
        top_ps.holes_top.push_back(ht);
    }
    plates.push_back(std::move(top_ps));
}

/// Appends flat longitudinal roof purlins on top of rafters at `z_roof` across `bents` bents.
void append_flat_roof_purlins(
    std::vector<MemberSpec>& members,
    double x0,
    double x1,
    int bents,
    double bay_spacing,
    double bent_width,
    double z_roof,
    double spacing,
    int stage
) {
    if (bents < 2 || spacing <= 10.0)
        return;
    const double pw = 140.0;
    const double pd = 240.0;
    const double y0 = -0.5 * bent_width;
    const double y1 = (bents - 1) * bay_spacing + 0.5 * bent_width;
    const int n_div = std::max(2, static_cast<int>(std::round((x1 - x0 - pw) / spacing)));
    for (int i = 0; i <= n_div; ++i) {
        const double x = (x0 + 0.5 * pw) + (x1 - x0 - pw) * static_cast<double>(i) / static_cast<double>(n_div);
        members.push_back(make_straight_member(
            Point(x, y0, z_roof + 0.5 * pd),
            Point(x, y1, z_roof + 0.5 * pd),
            pw,
            pd,
            Z,
            {},
            "purlin",
            stage
        ));
    }
}

/// Appends between-bent flush floor ties at `[z_floor - pd, z_floor]` so upper columns can stand directly on the rafters.
void append_between_bent_ties(
    std::vector<MemberSpec>& members,
    const std::vector<double>& x_positions,
    int bents,
    double bay_spacing,
    double bent_width,
    double z_floor,
    int stage
) {
    const double pw = 150.0;
    const double pd = 240.0;
    for (int b = 0; b + 1 < bents; ++b) {
        const double ya = b * bay_spacing + 0.5 * bent_width;
        const double yb = (b + 1) * bay_spacing - 0.5 * bent_width;
        if (yb - ya <= 200.0)
            continue;
        for (double x : x_positions) {
            members.push_back(make_straight_member(
                Point(x, ya, z_floor - 0.5 * pd),
                Point(x, yb, z_floor - 0.5 * pd),
                pw,
                pd,
                Z,
                {},
                "purlin",
                stage
            ));
        }
    }
}

} // namespace

// ═══════════════════════════════════════════════════════════════════════════
// FrameDesign & FrameGuide Core
// ═══════════════════════════════════════════════════════════════════════════

FrameDesign::FrameDesign(const std::string& name_in, const std::function<FrameGuide(double)>& make_in)
    : name(name_in),
      make(make_in) {}

FrameGuide::FrameGuide(
    const std::vector<SupportSpec>& supports_in,
    const std::vector<MemberSpec>& members_in,
    const std::vector<PlateSpec>& plates_in,
    double offset_x,
    const std::string& name_in,
    const std::vector<BlockSpec>& blocks_in
)
    : WoodSession(name_in),
      _supports(supports_in),
      _members(members_in),
      _plates(plates_in),
      _blocks(blocks_in) {
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

void FrameGuide::shift_x(double dx) {
    const Xform xf = Xform::translation(dx, 0.0, 0.0);
    for (SupportSpec& s : _supports)
        s.plane = Plane(s.plane.origin().transformed(xf), s.plane.x_axis(), s.plane.y_axis());
    for (MemberSpec& m : _members) {
        m.axis = m.axis.transformed(xf);
        if (m.sections.size() >= 2) {
            for (Polyline& sec : m.sections)
                sec = sec.transformed(xf);
        }
        for (Plane& c : m.cuts)
            c = Plane::from_point_normal(c.origin().transformed(xf), c.z_axis());
        for (Mesh& sub : m.subtractions)
            sub = sub.transformed(xf);
    }
    for (PlateSpec& p : _plates) {
        p.bottom = p.bottom.transformed(xf);
        p.top = p.top.transformed(xf);
        for (Polyline& hb : p.holes_bottom)
            hb = hb.transformed(xf);
        for (Polyline& ht : p.holes_top)
            ht = ht.transformed(xf);
    }
    for (BlockSpec& b : _blocks) {
        b.bottom = b.bottom.transformed(xf);
        b.top = b.top.transformed(xf);
    }
}

void FrameGuide::draw() {
    std::shared_ptr<TreeNode> axis_grp = add_group("axes");
    for (const MemberSpec& m : _members)
        add_polyline(Polyline({m.axis.start(), m.axis.end()}), axis_grp);
    if (!_plates.empty() || !_blocks.empty()) {
        std::shared_ptr<TreeNode> plate_grp = add_group("outlines");
        for (const PlateSpec& p : _plates)
            add_polyline(p.top, plate_grp);
        for (const BlockSpec& b : _blocks)
            add_polyline(b.top, plate_grp);
    }
}

double FrameGuide::span_x() const {
    double lo = std::numeric_limits<double>::max();
    double hi = -lo;
    for (const MemberSpec& m : _members) {
        lo = std::min({lo, m.axis.start()[0], m.axis.end()[0]});
        hi = std::max({hi, m.axis.start()[0], m.axis.end()[0]});
        if (m.sections.size() >= 2) {
            for (const Polyline& s : m.sections)
                for (const Point& pt : s.get_points()) {
                    lo = std::min(lo, pt[0]);
                    hi = std::max(hi, pt[0]);
                }
        }
    }
    for (const PlateSpec& p : _plates) {
        for (const Point& pt : p.top.get_points()) {
            lo = std::min(lo, pt[0]);
            hi = std::max(hi, pt[0]);
        }
    }
    for (const BlockSpec& b : _blocks) {
        for (const Point& pt : b.top.get_points()) {
            lo = std::min(lo, pt[0]);
            hi = std::max(hi, pt[0]);
        }
    }
    return hi > lo ? (hi - lo) : 0.0;
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 1 & 2: Portal, Gable, Articulated & Tiered Frames (Engel §3.2)
// ═══════════════════════════════════════════════════════════════════════════

FrameGuide::FrameGuide(const TwoHingedPortal& d, double offset_x)
    : WoodSession("two_hinged_portal") {
    const double s_haunch = 0.28 * d.span;
    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s_l = make_shoe(0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        const SupportSpec s_r = make_shoe(d.span - 0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        _supports.push_back(s_l);
        _supports.push_back(s_r);

        const KneeMiter km_l = compute_portal_knee_miter(
            0.0, yc, -1.0, s_l.height, d.height, d.foot_depth, d.knee_depth, d.knee_depth, d.mid_depth, s_haunch, 0.0
        );
        const KneeMiter km_r = compute_portal_knee_miter(
            d.span, yc, 1.0, s_r.height, d.height, d.foot_depth, d.knee_depth, d.knee_depth, d.mid_depth, s_haunch, 0.0
        );

        _members.push_back(build_outer_leg(
            0.0, yc, d.width, -1.0, s_l.height, d.height, d.foot_depth, d.knee_depth, km_l.keep_leg, 0
        ));
        _members.push_back(build_outer_leg(
            d.span, yc, d.width, 1.0, s_r.height, d.height, d.foot_depth, d.knee_depth, km_r.keep_leg, 0
        ));

        const double k_h = (d.mid_depth - d.knee_depth) / s_haunch;
        const double d_ext = d.knee_depth - k_h * 60.0;
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(-60.0, yc, d.width, d.height - d_ext, d.height),
                rafter_section_xz(s_haunch, yc, d.width, d.height - d.mid_depth, d.height),
                rafter_section_xz(d.span - s_haunch, yc, d.width, d.height - d.mid_depth, d.height),
                rafter_section_xz(d.span + 60.0, yc, d.width, d.height - d_ext, d.height),
            },
            {km_l.keep_rafter, km_r.keep_rafter},
            "rafter",
            1
        ));
    }
    append_flat_roof_purlins(_members, 0.0, d.span, d.bents, d.bay_spacing, d.width, d.height, d.purlin_spacing, 2);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const ThreeHingedGable& d, double offset_x)
    : WoodSession("three_hinged_gable") {
    const double half = 0.5 * d.span;
    const double rise = d.ridge_height - d.eaves_height;
    const double slope = rise / half;

    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s_l = make_shoe(0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        const SupportSpec s_r = make_shoe(d.span - 0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        _supports.push_back(s_l);
        _supports.push_back(s_r);

        const KneeMiter km_l = compute_portal_knee_miter(
            0.0, yc, -1.0, s_l.height, d.eaves_height, d.foot_depth, d.knee_depth, d.knee_depth, d.crown_depth, half, slope
        );
        const KneeMiter km_r = compute_portal_knee_miter(
            d.span, yc, 1.0, s_r.height, d.eaves_height, d.foot_depth, d.knee_depth, d.knee_depth, d.crown_depth, half, slope
        );

        _members.push_back(build_outer_leg(
            0.0, yc, d.width, -1.0, s_l.height, d.eaves_height, d.foot_depth, d.knee_depth, km_l.keep_leg, 0
        ));
        _members.push_back(build_outer_leg(
            d.span, yc, d.width, 1.0, s_r.height, d.eaves_height, d.foot_depth, d.knee_depth, km_r.keep_leg, 0
        ));

        // Left & right pitched rafters tapering to the ridge crown hinge (`Dreigelenk`).
        auto z_top_l = [&](double x) { return d.eaves_height + slope * x; };
        auto d_l = [&](double x) { return d.knee_depth + (d.crown_depth - d.knee_depth) * (x / half); };
        const Plane crown_keep_l = Plane::from_point_normal(Point(half, yc, d.ridge_height), -X);
        const Plane crown_keep_r = Plane::from_point_normal(Point(half, yc, d.ridge_height), X);

        _members.push_back(make_variable_member(
            {
                rafter_section_xz(-60.0, yc, d.width, z_top_l(-60.0) - d_l(-60.0), z_top_l(-60.0)),
                rafter_section_xz(half + 20.0, yc, d.width, z_top_l(half + 20.0) - d_l(half + 20.0), z_top_l(half + 20.0)),
            },
            {km_l.keep_rafter, crown_keep_l},
            "rafter",
            1
        ));

        auto z_top_r = [&](double x) { return d.eaves_height + slope * (d.span - x); };
        auto d_r = [&](double x) { return d.knee_depth + (d.crown_depth - d.knee_depth) * ((d.span - x) / half); };
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(half - 20.0, yc, d.width, z_top_r(half - 20.0) - d_r(half - 20.0), z_top_r(half - 20.0)),
                rafter_section_xz(d.span + 60.0, yc, d.width, z_top_r(d.span + 60.0) - d_r(d.span + 60.0), z_top_r(d.span + 60.0)),
            },
            {crown_keep_r, km_r.keep_rafter},
            "rafter",
            1
        ));
    }

    // Sloped roof purlins on both gable pitches.
    if (d.bents >= 2 && d.purlin_spacing > 10.0) {
        const double pw = 140.0;
        const double pd = 220.0;
        const double y0 = -0.5 * d.width;
        const double y1 = (d.bents - 1) * d.bay_spacing + 0.5 * d.width;
        const Vector up_l = Vector(-rise, 0.0, half).normalized();
        const Vector up_r = Vector(rise, 0.0, half).normalized();
        const int n_p = std::max(2, static_cast<int>(std::round((half - 300.0) / d.purlin_spacing)));
        for (int i = 0; i <= n_p; ++i) {
            const double s = 180.0 + (half - 440.0) * static_cast<double>(i) / static_cast<double>(n_p);
            const Point pl = Point(s, 0.0, d.eaves_height + slope * s) + up_l * (0.5 * pd);
            const Point pr = Point(d.span - s, 0.0, d.eaves_height + slope * s) + up_r * (0.5 * pd);
            _members.push_back(
                make_straight_member(Point(pl[0], y0, pl[2]), Point(pl[0], y1, pl[2]), pw, pd, up_l, {}, "purlin", 2)
            );
            _members.push_back(
                make_straight_member(Point(pr[0], y0, pr[2]), Point(pr[0], y1, pr[2]), pw, pd, up_r, {}, "purlin", 2)
            );
        }
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const ArticulatedTFrame& d, double offset_x)
    : WoodSession("cantilever_t_frame") {
    const double total_w = 2.0 * d.bay_span;
    const double x_mid = d.bay_span;
    const double x_hl = d.hinge_offset;
    const double x_hr = total_w - d.hinge_offset;
    const double hl = 0.5 * d.lap_length;
    const double flat_tip = hl + 35.0;

    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s_l = make_shoe(0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        const SupportSpec s_m = make_shoe(x_mid, yc, 0.0, d.foot_depth);
        const SupportSpec s_r = make_shoe(total_w - 0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
        _supports.push_back(s_l);
        _supports.push_back(s_m);
        _supports.push_back(s_r);

        // Outer legs with 45-deg knee miters + central symmetric T-column.
        const KneeMiter km_l = compute_portal_knee_miter(
            0.0, yc, -1.0, s_l.height, d.height, d.foot_depth, d.knee_depth, d.knee_depth, d.hinge_depth, x_hl - flat_tip, 0.0
        );
        const KneeMiter km_r = compute_portal_knee_miter(
            total_w, yc, 1.0, s_r.height, d.height, d.foot_depth, d.knee_depth, d.knee_depth, d.hinge_depth, x_hl - flat_tip, 0.0
        );
        _members.push_back(build_outer_leg(
            0.0, yc, d.width, -1.0, s_l.height, d.height, d.foot_depth, d.knee_depth, km_l.keep_leg, 0
        ));
        _members.push_back(build_centered_taper_column(
            x_mid, yc, d.width, s_m.height, d.height - d.knee_depth, d.foot_depth, d.knee_depth, 0
        ));
        _members.push_back(build_outer_leg(
            total_w, yc, d.width, 1.0, s_r.height, d.height, d.foot_depth, d.knee_depth, km_r.keep_leg, 0
        ));

        // Central T-frame double-cantilever girder (`stage = 1`, carries lower corbel seats at both ends!).
        const std::pair<Plane, Mesh> t_lap_l =
            make_xz_gerber_half_lap(x_hl, yc, d.width, d.height, d.hinge_depth, d.lap_length, -1.0, true);
        const std::pair<Plane, Mesh> t_lap_r =
            make_xz_gerber_half_lap(x_hr, yc, d.width, d.height, d.hinge_depth, d.lap_length, 1.0, true);
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_hl - hl - 10.0, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(x_hl + flat_tip, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(x_mid - 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(x_mid + 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(x_hr - flat_tip, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(x_hr + hl + 10.0, yc, d.width, d.height - d.hinge_depth, d.height),
            },
            {t_lap_l.first, t_lap_r.first},
            "rafter",
            1,
            {t_lap_l.second, t_lap_r.second}
        ));

        // Left and right L-frame rafters (`stage = 2`, upper dapped nibs lower straight onto knee miter + T-frame seat!).
        const std::pair<Plane, Mesh> l_lap =
            make_xz_gerber_half_lap(x_hl, yc, d.width, d.height, d.hinge_depth, d.lap_length, -1.0, false);
        const double k_l = (d.hinge_depth - d.knee_depth) / (x_hl - flat_tip);
        const double d_ext = d.knee_depth - k_l * 60.0;
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(-60.0, yc, d.width, d.height - d_ext, d.height),
                rafter_section_xz(x_hl - flat_tip, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(x_hl + hl + 10.0, yc, d.width, d.height - d.hinge_depth, d.height),
            },
            {km_l.keep_rafter, l_lap.first},
            "rafter",
            2,
            {l_lap.second}
        ));

        const std::pair<Plane, Mesh> r_lap =
            make_xz_gerber_half_lap(x_hr, yc, d.width, d.height, d.hinge_depth, d.lap_length, 1.0, false);
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_hr - hl - 10.0, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(x_hr + flat_tip, yc, d.width, d.height - d.hinge_depth, d.height),
                rafter_section_xz(total_w + 60.0, yc, d.width, d.height - d_ext, d.height),
            },
            {r_lap.first, km_r.keep_rafter},
            "rafter",
            2,
            {r_lap.second}
        ));
    }
    append_flat_roof_purlins(_members, 0.0, total_w, d.bents, d.bay_spacing, d.width, d.height, 2250.0, 3);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const DoubledColumnCantilever& d, double offset_x)
    : WoodSession("doubled_column_cantilever") {
    const double x_c0 = d.cantilever;
    const double x_c1 = d.cantilever + d.spine_span;
    const double total_w = 2.0 * d.cantilever + d.spine_span;

    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s0 = make_shoe(x_c0, yc, 0.0, d.foot_depth);
        const SupportSpec s1 = make_shoe(x_c1, yc, 0.0, d.foot_depth);
        _supports.push_back(s0);
        _supports.push_back(s1);

        _members.push_back(build_centered_taper_column(
            x_c0, yc, d.width, s0.height, d.height - d.knee_depth, d.foot_depth, d.knee_depth, 0
        ));
        _members.push_back(build_centered_taper_column(
            x_c1, yc, d.width, s1.height, d.height - d.knee_depth, d.foot_depth, d.knee_depth, 0
        ));

        _members.push_back(make_variable_member(
            {
                rafter_section_xz(0.0, yc, d.width, d.height - d.tip_depth, d.height),
                rafter_section_xz(x_c0 - 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(x_c0 + 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(0.5 * total_w, yc, d.width, d.height - 0.72 * d.knee_depth, d.height),
                rafter_section_xz(x_c1 - 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(x_c1 + 0.5 * d.knee_depth, yc, d.width, d.height - d.knee_depth, d.height),
                rafter_section_xz(total_w, yc, d.width, d.height - d.tip_depth, d.height),
            },
            {},
            "rafter",
            1
        ));
    }
    append_flat_roof_purlins(_members, 0.0, total_w, d.bents, d.bay_spacing, d.width, d.height, d.purlin_spacing, 2);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const CoupledTwoHinged& d, double offset_x)
    : WoodSession("coupled_two_hinged") {
    const double x_in_l = d.hall_span;
    const double x_mid = d.hall_span + d.corridor_cantilever;
    const double x_in_r = x_mid + d.corridor_cantilever;
    const double total_w = 2.0 * x_mid;
    const double s_haunch = 0.30 * d.hall_span;
    const double d_mid = 0.65 * d.knee_depth;

    for (int s = 0; s < d.storeys; ++s) {
        const double z0 = s * d.storey_height;
        const double z1 = (s + 1) * d.storey_height;
        const int st = s * 10;

        for (int b = 0; b < d.bents; ++b) {
            const double yc = b * d.bay_spacing;
            double z_foot = z0;
            if (s == 0) {
                const SupportSpec sh0 = make_shoe(0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
                const SupportSpec sh1 = make_shoe(x_in_l, yc, 0.0, d.foot_depth);
                const SupportSpec sh2 = make_shoe(x_in_r, yc, 0.0, d.foot_depth);
                const SupportSpec sh3 = make_shoe(total_w - 0.5 * d.foot_depth, yc, 0.0, d.foot_depth);
                _supports.push_back(sh0);
                _supports.push_back(sh1);
                _supports.push_back(sh2);
                _supports.push_back(sh3);
                z_foot = sh0.height;
            }

            const KneeMiter km_l = compute_portal_knee_miter(
                0.0, yc, -1.0, z_foot, z1, d.foot_depth, d.knee_depth, d.knee_depth, d_mid, s_haunch, 0.0
            );
            const KneeMiter km_r = compute_portal_knee_miter(
                total_w, yc, 1.0, z_foot, z1, d.foot_depth, d.knee_depth, d.knee_depth, d_mid, s_haunch, 0.0
            );

            _members.push_back(build_outer_leg(
                0.0, yc, d.width, -1.0, z_foot, z1, d.foot_depth, d.knee_depth, km_l.keep_leg, st
            ));
            _members.push_back(build_centered_taper_column(
                x_in_l, yc, d.width, z_foot, z1 - d.knee_depth, d.foot_depth, d.knee_depth, st
            ));
            _members.push_back(build_centered_taper_column(
                x_in_r, yc, d.width, z_foot, z1 - d.knee_depth, d.foot_depth, d.knee_depth, st
            ));
            _members.push_back(build_outer_leg(
                total_w, yc, d.width, 1.0, z_foot, z1, d.foot_depth, d.knee_depth, km_r.keep_leg, st
            ));

            const double k_h = (d_mid - d.knee_depth) / s_haunch;
            const double d_ext = d.knee_depth - k_h * 60.0;
            const Plane mid_l = Plane::from_point_normal(Point(x_mid, yc, z1), -X);
            const Plane mid_r = Plane::from_point_normal(Point(x_mid, yc, z1), X);

            _members.push_back(make_variable_member(
                {
                    rafter_section_xz(-60.0, yc, d.width, z1 - d_ext, z1),
                    rafter_section_xz(s_haunch, yc, d.width, z1 - d_mid, z1),
                    rafter_section_xz(x_in_l - s_haunch, yc, d.width, z1 - d_mid, z1),
                    rafter_section_xz(x_in_l - 0.5 * d.knee_depth, yc, d.width, z1 - d.knee_depth, z1),
                    rafter_section_xz(x_in_l + 0.5 * d.knee_depth, yc, d.width, z1 - d.knee_depth, z1),
                    rafter_section_xz(x_mid, yc, d.width, z1 - d.tip_depth, z1),
                },
                {km_l.keep_rafter, mid_l},
                "rafter",
                st + 1
            ));
            _members.push_back(make_variable_member(
                {
                    rafter_section_xz(x_mid, yc, d.width, z1 - d.tip_depth, z1),
                    rafter_section_xz(x_in_r - 0.5 * d.knee_depth, yc, d.width, z1 - d.knee_depth, z1),
                    rafter_section_xz(x_in_r + 0.5 * d.knee_depth, yc, d.width, z1 - d.knee_depth, z1),
                    rafter_section_xz(x_in_r + s_haunch, yc, d.width, z1 - d_mid, z1),
                    rafter_section_xz(total_w - s_haunch, yc, d.width, z1 - d_mid, z1),
                    rafter_section_xz(total_w + 60.0, yc, d.width, z1 - d_ext, z1),
                },
                {mid_r, km_r.keep_rafter},
                "rafter",
                st + 1
            ));
        }

        if (s + 1 < d.storeys) {
            append_between_bent_ties(
                _members,
                {2400.0, 5600.0, x_mid, total_w - 5600.0, total_w - 2400.0},
                d.bents,
                d.bay_spacing,
                d.width,
                z1,
                st + 2
            );
        } else {
            append_flat_roof_purlins(_members, 0.0, total_w, d.bents, d.bay_spacing, d.width, z1, 2400.0, st + 2);
        }
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const CoupledThreeHinged& d, double offset_x)
    : WoodSession("coupled_three_hinged") {
    const double half = 0.5 * d.bay_span;
    const double total_w = d.columns_per_bent * d.bay_span;

    for (int s = 0; s < d.storeys; ++s) {
        const double z0 = s * d.storey_height;
        const double z1 = (s + 1) * d.storey_height;
        const int st = s * 10;
        std::vector<double> tie_xs;
        for (int c = 0; c < d.columns_per_bent; ++c) {
            const double xc = (c + 0.5) * d.bay_span;
            tie_xs.push_back(xc - 0.55 * half);
            tie_xs.push_back(xc + 0.55 * half);
        }

        for (int b = 0; b < d.bents; ++b) {
            const double yc = b * d.bay_spacing;
            for (int c = 0; c < d.columns_per_bent; ++c) {
                const double xc = (c + 0.5) * d.bay_span;
                double z_foot = z0;
                if (s == 0) {
                    const SupportSpec sh = make_shoe(xc, yc, 0.0, d.foot_depth);
                    _supports.push_back(sh);
                    z_foot = sh.height;
                }
                _members.push_back(build_centered_taper_column(
                    xc, yc, d.width, z_foot, z1 - d.head_depth, d.foot_depth, d.head_depth, st
                ));
                _members.push_back(make_variable_member(
                    {
                        rafter_section_xz(xc - half, yc, d.width, z1 - d.tip_depth, z1),
                        rafter_section_xz(xc - 0.5 * d.head_depth, yc, d.width, z1 - d.head_depth, z1),
                        rafter_section_xz(xc + 0.5 * d.head_depth, yc, d.width, z1 - d.head_depth, z1),
                        rafter_section_xz(xc + half, yc, d.width, z1 - d.tip_depth, z1),
                    },
                    {},
                    "rafter",
                    st + 1
                ));
            }
        }
        if (s + 1 < d.storeys)
            append_between_bent_ties(_members, tie_xs, d.bents, d.bay_spacing, d.width, z1, st + 2);
        else
            append_flat_roof_purlins(_members, 0.0, total_w, d.bents, d.bay_spacing, d.width, z1, 2200.0, st + 2);
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const TieredClerestoryHall& d, double offset_x)
    : WoodSession("tiered_clerestory_hall") {
    // Lower portals `[0, side_span]` + inward cantilever, and `[total_w - side_span, total_w]` + inward cantilever.
    const double gap_mid = d.upper_span - 2.0 * (0.5 * d.inward_cantilever);
    const double x_tip_l = d.side_span + d.inward_cantilever;
    const double x_tip_r = x_tip_l + gap_mid;
    const double x_col_r = x_tip_r + d.inward_cantilever;
    const double total_w = x_col_r + d.side_span;
    const double x_up_l = 0.5 * (total_w - d.upper_span);
    const double x_up_r = 0.5 * (total_w + d.upper_span);
    const double d_foot = 260.0;
    const double d_knee = 600.0;
    const double d_mid = 360.0;
    const double d_tip = 280.0;
    const double s_h = 0.28 * d.side_span;

    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s0 = make_shoe(0.5 * d_foot, yc, 0.0, d_foot);
        const SupportSpec s1 = make_shoe(d.side_span, yc, 0.0, d_foot);
        const SupportSpec s2 = make_shoe(x_col_r, yc, 0.0, d_foot);
        const SupportSpec s3 = make_shoe(total_w - 0.5 * d_foot, yc, 0.0, d_foot);
        _supports.insert(_supports.end(), {s0, s1, s2, s3});

        const KneeMiter km_l = compute_portal_knee_miter(
            0.0, yc, -1.0, s0.height, d.lower_height, d_foot, d_knee, d_knee, d_mid, s_h, 0.0
        );
        const KneeMiter km_r = compute_portal_knee_miter(
            total_w, yc, 1.0, s3.height, d.lower_height, d_foot, d_knee, d_knee, d_mid, s_h, 0.0
        );

        _members.push_back(build_outer_leg(0.0, yc, d.width, -1.0, s0.height, d.lower_height, d_foot, d_knee, km_l.keep_leg, 0));
        _members.push_back(build_centered_taper_column(d.side_span, yc, d.width, s1.height, d.lower_height - d_knee, d_foot, d_knee, 0));
        _members.push_back(build_centered_taper_column(x_col_r, yc, d.width, s2.height, d.lower_height - d_knee, d_foot, d_knee, 0));
        _members.push_back(build_outer_leg(total_w, yc, d.width, 1.0, s3.height, d.lower_height, d_foot, d_knee, km_r.keep_leg, 0));

        const double d_ext = d_knee - ((d_mid - d_knee) / s_h) * 60.0;
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(-60.0, yc, d.width, d.lower_height - d_ext, d.lower_height),
                rafter_section_xz(s_h, yc, d.width, d.lower_height - d_mid, d.lower_height),
                rafter_section_xz(d.side_span - s_h, yc, d.width, d.lower_height - d_mid, d.lower_height),
                rafter_section_xz(d.side_span - 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(d.side_span + 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_tip_l, yc, d.width, d.lower_height - d_tip, d.lower_height),
            },
            {km_l.keep_rafter},
            "rafter",
            1
        ));
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_tip_r, yc, d.width, d.lower_height - d_tip, d.lower_height),
                rafter_section_xz(x_col_r - 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_col_r + 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_col_r + s_h, yc, d.width, d.lower_height - d_mid, d.lower_height),
                rafter_section_xz(total_w - s_h, yc, d.width, d.lower_height - d_mid, d.lower_height),
                rafter_section_xz(total_w + 60.0, yc, d.width, d.lower_height - d_ext, d.lower_height),
            },
            {km_r.keep_rafter},
            "rafter",
            1
        ));

        // Upper clerestory two-hinged portal standing directly on the inward cantilevers (`stage = 10..11`).
        const double z_up = d.lower_height + d.upper_height;
        const double s_hu = 0.28 * d.upper_span;
        const KneeMiter ukm_l = compute_portal_knee_miter(
            x_up_l, yc, -1.0, d.lower_height, z_up, 240.0, 540.0, 540.0, 340.0, s_hu, 0.0
        );
        const KneeMiter ukm_r = compute_portal_knee_miter(
            x_up_r, yc, 1.0, d.lower_height, z_up, 240.0, 540.0, 540.0, 340.0, s_hu, 0.0
        );
        _members.push_back(build_outer_leg(x_up_l, yc, d.width, -1.0, d.lower_height, z_up, 240.0, 540.0, ukm_l.keep_leg, 10));
        _members.push_back(build_outer_leg(x_up_r, yc, d.width, 1.0, d.lower_height, z_up, 240.0, 540.0, ukm_r.keep_leg, 10));

        const double du_ext = 540.0 - ((340.0 - 540.0) / s_hu) * 60.0;
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_up_l - 60.0, yc, d.width, z_up - du_ext, z_up),
                rafter_section_xz(x_up_l + s_hu, yc, d.width, z_up - 340.0, z_up),
                rafter_section_xz(x_up_r - s_hu, yc, d.width, z_up - 340.0, z_up),
                rafter_section_xz(x_up_r + 60.0, yc, d.width, z_up - du_ext, z_up),
            },
            {ukm_l.keep_rafter, ukm_r.keep_rafter},
            "rafter",
            11
        ));
    }
    append_flat_roof_purlins(_members, 0.0, x_up_l - 300.0, d.bents, d.bay_spacing, d.width, d.lower_height, 2100.0, 2);
    append_flat_roof_purlins(_members, x_up_r + 300.0, total_w, d.bents, d.bay_spacing, d.width, d.lower_height, 2100.0, 2);
    append_flat_roof_purlins(_members, x_up_l, x_up_r, d.bents, d.bay_spacing, d.width, d.lower_height + d.upper_height, 2200.0, 12);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const TieredOutwardHall& d, double offset_x)
    : WoodSession("tiered_outward_hall") {
    const double total_w = d.lower_span + 2.0 * d.outward_cantilever;
    const double x_c0 = d.outward_cantilever;
    const double x_c1 = d.outward_cantilever + d.lower_span;
    const double x_mid = 0.5 * total_w;
    const double x_up_l = 0.5 * (total_w - d.upper_span);
    const double x_up_r = 0.5 * (total_w + d.upper_span);
    const double d_foot = 280.0;
    const double d_knee = 640.0;
    const double d_crown = 260.0;

    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s0 = make_shoe(x_c0, yc, 0.0, d_foot);
        const SupportSpec s1 = make_shoe(x_c1, yc, 0.0, d_foot);
        _supports.push_back(s0);
        _supports.push_back(s1);

        _members.push_back(build_centered_taper_column(x_c0, yc, d.width, s0.height, d.lower_height - d_knee, d_foot, d_knee, 0));
        _members.push_back(build_centered_taper_column(x_c1, yc, d.width, s1.height, d.lower_height - d_knee, d_foot, d_knee, 0));

        // Lower three-hinged double-cantilever portal (`crown` hinge at `x_mid`, outward cantilevers to `0` and `total_w`).
        const Plane crown_l = Plane::from_point_normal(Point(x_mid, yc, d.lower_height), -X);
        const Plane crown_r = Plane::from_point_normal(Point(x_mid, yc, d.lower_height), X);
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(0.0, yc, d.width, d.lower_height - 280.0, d.lower_height),
                rafter_section_xz(x_c0 - 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_c0 + 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_mid, yc, d.width, d.lower_height - d_crown, d.lower_height),
            },
            {crown_l},
            "rafter",
            1
        ));
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_mid, yc, d.width, d.lower_height - d_crown, d.lower_height),
                rafter_section_xz(x_c1 - 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(x_c1 + 0.5 * d_knee, yc, d.width, d.lower_height - d_knee, d.lower_height),
                rafter_section_xz(total_w, yc, d.width, d.lower_height - 280.0, d.lower_height),
            },
            {crown_r},
            "rafter",
            1
        ));

        // Upper wide two-hinged portal standing on the lower outward cantilevers (`Engel p193-05/06`).
        const double z_up = d.lower_height + d.upper_height;
        const double s_hu = 0.26 * d.upper_span;
        const KneeMiter ukm_l = compute_portal_knee_miter(
            x_up_l, yc, -1.0, d.lower_height, z_up, 240.0, 580.0, 580.0, 360.0, s_hu, 0.0
        );
        const KneeMiter ukm_r = compute_portal_knee_miter(
            x_up_r, yc, 1.0, d.lower_height, z_up, 240.0, 580.0, 580.0, 360.0, s_hu, 0.0
        );
        _members.push_back(build_outer_leg(x_up_l, yc, d.width, -1.0, d.lower_height, z_up, 240.0, 580.0, ukm_l.keep_leg, 10));
        _members.push_back(build_outer_leg(x_up_r, yc, d.width, 1.0, d.lower_height, z_up, 240.0, 580.0, ukm_r.keep_leg, 10));

        const double du_ext = 580.0 - ((360.0 - 580.0) / s_hu) * 60.0;
        _members.push_back(make_variable_member(
            {
                rafter_section_xz(x_up_l - 60.0, yc, d.width, z_up - du_ext, z_up),
                rafter_section_xz(x_up_l + s_hu, yc, d.width, z_up - 360.0, z_up),
                rafter_section_xz(x_up_r - s_hu, yc, d.width, z_up - 360.0, z_up),
                rafter_section_xz(x_up_r + 60.0, yc, d.width, z_up - du_ext, z_up),
            },
            {ukm_l.keep_rafter, ukm_r.keep_rafter},
            "rafter",
            11
        ));
    }
    append_between_bent_ties(_members, {x_c0, x_mid, x_c1}, d.bents, d.bay_spacing, d.width, d.lower_height, 2);
    append_flat_roof_purlins(_members, x_up_l, x_up_r, d.bents, d.bay_spacing, d.width, d.lower_height + d.upper_height, 2400.0, 12);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 3: Multi-Panel Vierendeel Frames (Engel §3.2, pp. 194-199)
// ═══════════════════════════════════════════════════════════════════════════

FrameGuide::FrameGuide(const ColumnGradatedVierendeel& d, double offset_x)
    : WoodSession("column_gradated_vierendeel") {
    const int n_p = std::max(3, d.panels);
    std::vector<double> centers(static_cast<size_t>(n_p + 1), 0.0);
    std::vector<double> widths(static_cast<size_t>(n_p + 1), d.min_post_width);
    const double mid = 0.5 * n_p;
    for (int i = 0; i <= n_p; ++i) {
        const double t = mid > 0.0 ? std::abs(i - mid) / mid : 1.0;
        const double pw = d.min_post_width + (d.max_post_width - d.min_post_width) * t;
        widths[static_cast<size_t>(i)] = pw;
        const double raw_x = d.span * static_cast<double>(i) / static_cast<double>(n_p);
        centers[static_cast<size_t>(i)] =
            (i == 0) ? (0.5 * pw) : (i == n_p ? (d.span - 0.5 * pw) : raw_x);
    }

    const double z0 = d.pier_height;
    const double z1 = z0 + d.frame_depth;
    for (int b = 0; b < d.bents; ++b) {
        const double yc = b * d.bay_spacing;
        const SupportSpec s_l = make_shoe(0.5 * d.max_post_width, yc, 0.0, 280.0);
        const SupportSpec s_r = make_shoe(d.span - 0.5 * d.max_post_width, yc, 0.0, 280.0);
        _supports.push_back(s_l);
        _supports.push_back(s_r);
        _members.push_back(build_centered_taper_column(
            0.5 * d.max_post_width, yc, d.thickness, s_l.height, z0, 280.0, d.max_post_width, 0
        ));
        _members.push_back(build_centered_taper_column(
            d.span - 0.5 * d.max_post_width, yc, d.thickness, s_r.height, z0, 280.0, d.max_post_width, 0
        ));
        append_vierendeel_elevation(
            _members, Point(0.0, yc, 0.0), X, d.span, d.thickness, z0, z1, d.chord_depth, centers, widths, 1
        );
    }
    append_between_bent_ties(_members, centers, d.bents, d.bay_spacing, d.thickness, z0 + d.chord_depth, 2);
    append_between_bent_ties(_members, centers, d.bents, d.bay_spacing, d.thickness, z1, 4);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const BayGradatedVierendeel& d, double offset_x)
    : WoodSession("bay_gradated_vierendeel") {
    const std::vector<double> bays = symmetric_gradated_bays(d.span - d.post_width, d.panels, d.end_bay_ratio);
    std::vector<double> centers = {0.5 * d.post_width};
    for (double bw : bays)
        centers.push_back(centers.back() + bw);
    const std::vector<double> widths(centers.size(), d.post_width);

    const double z0 = d.pier_height;
    const double z1 = z0 + d.frame_depth;
    for (int b = 0; b < 2; ++b) {
        const double yc = b * d.hall_depth;
        const SupportSpec sh = make_shoe(0.5 * d.span, yc, 0.0, 280.0);
        _supports.push_back(sh);
        _members.push_back(build_centered_taper_column(0.5 * d.span, yc, d.thickness, sh.height, z0, 280.0, 560.0, 0));
        append_vierendeel_elevation(
            _members, Point(0.0, yc, 0.0), X, d.span, d.thickness, z0, z1, d.chord_depth, centers, widths, 1
        );
    }
    append_between_bent_ties(_members, centers, 2, d.hall_depth, d.thickness, z0 + d.chord_depth, 2);
    append_between_bent_ties(_members, centers, 2, d.hall_depth, d.thickness, z1, 4);
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const ConcentricVierendeelGrid& d, double offset_x)
    : WoodSession("concentric_vierendeel_grid") {
    // 6 x 6 bays (`cell = size / 6`): four primary Vierendeel lines at `0, 2*cell, 4*cell, 6*cell` in BOTH X and Y on 8 perimeter columns!
    const double cell = d.size / 6.0;
    const double ht = 0.5 * d.thickness;
    const double z0 = d.pier_height;
    const double z1 = z0 + d.frame_depth;
    const std::array<double, 4> main_lines = {ht, 2.0 * cell, 4.0 * cell, d.size - ht};

    // 8 perimeter fin columns at `(2*cell, ht), (4*cell, ht), ...` (Engel p197-01 top).
    const std::array<std::pair<double, double>, 8> col_pts = {{
        {2.0 * cell, ht},
        {4.0 * cell, ht},
        {d.size - ht, 2.0 * cell},
        {d.size - ht, 4.0 * cell},
        {4.0 * cell, d.size - ht},
        {2.0 * cell, d.size - ht},
        {ht, 4.0 * cell},
        {ht, 2.0 * cell},
    }};
    for (const std::pair<double, double>& cp : col_pts) {
        _members.push_back(make_straight_member(
            Point(cp.first, cp.second, 0.0),
            Point(cp.first, cp.second, z0),
            d.thickness,
            480.0,
            std::abs(cp.second - ht) < 10.0 || std::abs(cp.second - (d.size - ht)) < 10.0 ? Y : X,
            {},
            "column",
            0
        ));
    }

    // Continuous X-direction Vierendeel trusses at `y = main_lines[0..3]`.
    std::vector<double> x_posts = {ht, cell, 2.0 * cell, 3.0 * cell, 4.0 * cell, 5.0 * cell, d.size - ht};
    std::vector<double> x_widths(x_posts.size(), d.post_width);
    for (double y : main_lines) {
        append_vierendeel_elevation(
            _members, Point(0.0, y, 0.0), X, d.size, d.thickness, z0, z1, d.chord_depth, x_posts, x_widths, 1
        );
    }

    // Intersecting Y-direction Vierendeel segments trimmed cleanly between the X-trusses!
    for (double x : main_lines) {
        for (size_t seg = 0; seg < 3; ++seg) {
            const double ya = main_lines[seg] + ht;
            const double yb = main_lines[seg + 1] - ht;
            const double seg_len = yb - ya;
            const double y_mid_post = 0.5 * seg_len;
            append_vierendeel_elevation(
                _members,
                Point(x, ya, 0.0),
                Y,
                seg_len,
                d.thickness,
                z0,
                z1,
                d.chord_depth,
                {y_mid_post},
                {d.post_width},
                1
            );
        }
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const CrosswiseStackedVierendeel& d, double offset_x)
    : WoodSession("crosswise_stacked_vierendeel") {
    const double cell = d.length / static_cast<double>(d.panels);
    const double ht = 0.5 * d.thickness;
    std::vector<double> posts;
    for (int i = 0; i <= d.panels; ++i) {
        const double raw = i * cell;
        posts.push_back(i == 0 ? ht : (i == d.panels ? d.length - ht : raw));
    }
    const std::vector<double> widths(posts.size(), d.post_width);

    // 4 ground columns at `(2*cell, 2*cell)` and `(4*cell, 4*cell)` carrying the crosswise stack (Engel p197-01 bottom).
    const std::array<double, 2> spine_pos = {2.0 * cell, (d.panels - 2) * cell};
    for (double cx : spine_pos) {
        for (double cy : spine_pos) {
            _members.push_back(make_straight_member(
                Point(cx, cy, 0.0), Point(cx, cy, d.pier_height), 360.0, 360.0, Y, {}, "column", 0
            ));
        }
    }

    for (int s = 0; s < d.storeys; ++s) {
        const double z0 = d.pier_height + s * d.frame_depth;
        const double z1 = z0 + d.frame_depth;
        const int st = 1 + s * 10;
        const bool along_x = (s % 2) == 0;
        const std::vector<double> offsets =
            (s == 0) ? std::vector<double>{spine_pos[0], spine_pos[1]}
                     : std::vector<double>{cell, spine_pos[0], spine_pos[1], (d.panels - 1) * cell};

        for (double pos : offsets) {
            if (along_x) {
                append_vierendeel_elevation(
                    _members, Point(0.0, pos, 0.0), X, d.length, d.thickness, z0, z1, d.chord_depth, posts, widths, st
                );
            } else {
                append_vierendeel_elevation(
                    _members, Point(pos, 0.0, 0.0), Y, d.length, d.thickness, z0, z1, d.chord_depth, posts, widths, st
                );
            }
        }
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 4: Cellular Slab Box Frames (`Plattenrahmen`, Engel §3.4, p. 209)
// ═══════════════════════════════════════════════════════════════════════════

FrameGuide::FrameGuide(const OpenBoxFrames& d, double offset_x)
    : WoodSession("open_box_frames") {
    const double t = d.thickness;
    // Three adjacent ground open box portals along X (`2` rows deep along Y), plus a raised central cross-box (Engel p209-01 #1).
    for (int row = 0; row < 2; ++row) {
        const double y0 = row * (d.depth + 800.0);
        for (int col = 0; col < 3; ++col) {
            const double x0 = col * (d.bay_width + 400.0);
            append_box_tube(_plates, Point(x0, y0, 0.0), Y, X, d.depth, d.bay_width, 0.0, d.height, t, 1, false, 0);
        }
    }
    // Second-level central bridge box straddling the middle row.
    const double x_mid = d.bay_width + 400.0;
    append_box_tube(
        _plates,
        Point(x_mid - 1200.0, 0.35 * d.depth, 0.0),
        X,
        Y,
        d.bay_width + 2400.0,
        1.30 * d.depth + 800.0,
        d.height,
        1.92 * d.height,
        t,
        2,
        true,
        10
    );
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const ClosedPilotisBox& d, double offset_x)
    : WoodSession("closed_pilotis_box") {
    // Ground pilotis columns supporting two parallel long perforated CLT box tubes linked by two cross-boxes (Engel p209-01 #2).
    const double t = d.thickness;
    const double y_a = 0.0;
    const double y_b = d.grid_size - d.tube_width;
    const double clear_y = y_b - (y_a + d.tube_width);

    const std::array<double, 3> col_xs = {2600.0, 0.5 * d.grid_size, d.grid_size - 2600.0};
    const std::array<double, 2> col_ys = {0.5 * d.tube_width, y_b + 0.5 * d.tube_width};
    for (double cx : col_xs) {
        for (double cy : col_ys) {
            _members.push_back(make_straight_member(
                Point(cx, cy, 0.0), Point(cx, cy, d.pier_height), 320.0, 320.0, Y, {}, "column", 0
            ));
        }
    }

    const double z0 = d.pier_height;
    const double z1 = z0 + d.box_height;
    append_box_tube(_plates, Point(0.0, y_a, 0.0), X, Y, d.grid_size, d.tube_width, z0, z1, t, 3, true, 1);
    append_box_tube(_plates, Point(0.0, y_b, 0.0), X, Y, d.grid_size, d.tube_width, z0, z1, t, 3, true, 1);
    if (clear_y > 1200.0) {
        append_box_tube(
            _plates, Point(2200.0, d.tube_width, 0.0), Y, X, clear_y, 0.82 * d.tube_width, z0, z1, t, 1, true, 1
        );
        append_box_tube(
            _plates,
            Point(d.grid_size - 2200.0 - 0.82 * d.tube_width, d.tube_width, 0.0),
            Y,
            X,
            clear_y,
            0.82 * d.tube_width,
            z0,
            z1,
            t,
            1,
            true,
            1
        );
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const CantileveredMultiBox& d, double offset_x)
    : WoodSession("cantilevered_multi_box") {
    const double t = d.thickness;
    const double w = d.tube_width;
    const double h = d.box_height;

    // Ground U-portal piers (`[0, d.pier_height]`).
    append_box_tube(_plates, Point(2600.0, 2200.0, 0.0), Y, X, 10800.0, w, 0.0, d.pier_height, t, 2, false, 0);
    append_box_tube(_plates, Point(2600.0 + w + 2800.0, 2200.0, 0.0), Y, X, 10800.0, w, 0.0, d.pier_height, t, 2, false, 0);

    // Level 1 cantilevered boxes along X (`[pier_height, pier_height + h]`).
    const double z1 = d.pier_height;
    append_box_tube(_plates, Point(0.0, 1400.0, 0.0), X, Y, 18400.0, w, z1, z1 + h, t, 3, false, 10);
    append_box_tube(_plates, Point(1600.0, 1400.0 + w + 2400.0, 0.0), X, Y, 18400.0, w, z1, z1 + h, t, 3, false, 10);

    // Level 2 shifted cantilevered boxes along Y (`[z1 + h, z1 + 2*h]`).
    const double z2 = z1 + h;
    append_box_tube(_plates, Point(1800.0, 0.0, 0.0), Y, X, 15200.0, w, z2, z2 + h, t, 3, true, 20);
    append_box_tube(_plates, Point(1800.0 + w + 3600.0, 1800.0, 0.0), Y, X, 14400.0, w, z2, z2 + h, t, 3, true, 20);

    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const CrosswiseStackedBoxes& d, double offset_x)
    : WoodSession("crosswise_stacked_boxes") {
    const double t = d.thickness;
    const double w = d.tube_width;
    const double L = d.length;
    const double p0 = 0.24 * L;
    const double p1 = L - p0 - w;

    // Ground portal box piers along Y (`[0, pier_height]`).
    append_box_tube(_plates, Point(p0, p0, 0.0), Y, X, L - 2.0 * p0, w, 0.0, d.pier_height, t, 2, false, 0);
    append_box_tube(_plates, Point(p1, p0, 0.0), Y, X, L - 2.0 * p0, w, 0.0, d.pier_height, t, 2, false, 0);

    // Crosswise-stacked perforated box tubes alternating X and Y (`Engel p209-01 #4, Kreuzweise gestapelte Plattenrahmen`).
    for (int lv = 0; lv < d.levels; ++lv) {
        const double za = d.pier_height + lv * d.box_height;
        const double zb = za + d.box_height;
        const int st = 10 + lv * 10;
        const bool along_x = (lv % 2) == 0;
        if (along_x) {
            append_box_tube(_plates, Point(0.0, p0, 0.0), X, Y, L, w, za, zb, t, 3, false, st);
            append_box_tube(_plates, Point(0.0, p1, 0.0), X, Y, L, w, za, zb, t, 3, false, st);
        } else {
            append_box_tube(_plates, Point(p0, 0.0, 0.0), Y, X, L, w, za, zb, t, 3, false, st);
            append_box_tube(_plates, Point(p1, 0.0, 0.0), Y, X, L, w, za, zb, t, 3, false, st);
        }
    }
    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 5: Japanese Timber Frame Systems (Wagoya, Hanegi, Kumimono, Igeta)
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// Closed axis-aligned box cutter `[x0, x1] x [y0, y1] x [z0, z1]` for mortises and cross-lap housings.
Mesh make_axis_box_cutter(double x0, double x1, double y0, double y1, double z0, double z1) {
    const double lx = std::max(1.0, x1 - x0);
    const double ly = std::max(1.0, y1 - y0);
    const Polyline bot = Polyline::rectangle(Point(x0, y0, z0), X, Y, lx, ly);
    const Polyline top = Polyline::rectangle(Point(x0, y0, z1), X, Y, lx, ly);
    return Mesh::loft({bot}, {top});
}

/// Plane keeping points `z >= z0 + dz_dx * (x - x0)` in XZ.
Plane plane_keep_above_xz(double x0, double z0, double dz_dx) {
    const Vector n = Vector(-dz_dx, 0.0, 1.0).normalized();
    return Plane::from_point_normal(Point(x0, 0.0, z0), n);
}

/// Plane keeping points `z <= z0 + dz_dx * (x - x0)` in XZ.
Plane plane_keep_below_xz(double x0, double z0, double dz_dx) {
    const Vector n = Vector(dz_dx, 0.0, -1.0).normalized();
    return Plane::from_point_normal(Point(x0, 0.0, z0), n);
}

/// Cuts complementary orthogonal cross-lap pockets (`ai-kaki` / `watari-ago` / `sashi-hijiki`) on an X-beam and Y-beam crossing at `(xc, yc)`.
void add_xy_cross_lap(
    MemberSpec& x_beam,
    double yc,
    double wx,
    double zx0,
    double zx1,
    MemberSpec& y_beam,
    double xc,
    double wy,
    double zy0,
    double zy1,
    double z_lap,
    bool x_is_lower
) {
    const double pad = 20.0;
    if (x_is_lower) {
        if (zx1 - z_lap <= 0.5 || z_lap - zy0 <= 0.5)
            return;
        x_beam.subtractions.push_back(make_axis_box_cutter(
            xc - 0.5 * wy, xc + 0.5 * wy, yc - 0.5 * wx - pad, yc + 0.5 * wx + pad, z_lap, zx1 + pad
        ));
        y_beam.subtractions.push_back(make_axis_box_cutter(
            xc - 0.5 * wy - pad, xc + 0.5 * wy + pad, yc - 0.5 * wx, yc + 0.5 * wx, zy0 - pad, z_lap
        ));
    } else {
        if (zy1 - z_lap <= 0.5 || z_lap - zx0 <= 0.5)
            return;
        y_beam.subtractions.push_back(make_axis_box_cutter(
            xc - 0.5 * wy - pad, xc + 0.5 * wy + pad, yc - 0.5 * wx, yc + 0.5 * wx, z_lap, zy1 + pad
        ));
        x_beam.subtractions.push_back(make_axis_box_cutter(
            xc - 0.5 * wy, xc + 0.5 * wy, yc - 0.5 * wx - pad, yc + 0.5 * wx + pad, zx0 - pad, z_lap
        ));
    }
}

/// Dressed stone foundation plinth (`soseki` 礎石) supporting a traditional Japanese *hashira* post (`ishibadate`).
BlockSpec make_soseki_plinth(double cx, double cy, double z_top, double col_size, int stage) {
    const double bot_size = 1.82 * col_size;
    const double top_size = 1.38 * col_size;
    BlockSpec b;
    b.bottom = Polyline::rectangle(
        Point(cx - 0.5 * bot_size, cy - 0.5 * bot_size, 0.0), X, Y, bot_size, bot_size
    );
    b.top = Polyline::rectangle(
        Point(cx - 0.5 * top_size, cy - 0.5 * top_size, z_top), X, Y, top_size, top_size
    );
    b.family = "soseki";
    b.stage = stage;
    return b;
}

/// Flared square bearing block (`masu`: `daito` or `makito`) centered at `(cx, cy)` from `z_bot` to `z_top`.
BlockSpec make_masu_block(
    double cx,
    double cy,
    double z_bot,
    double z_top,
    double bot_size,
    double top_size,
    int stage
) {
    BlockSpec b;
    b.bottom = Polyline::rectangle(
        Point(cx - 0.5 * bot_size, cy - 0.5 * bot_size, z_bot), X, Y, bot_size, bot_size
    );
    b.top = Polyline::rectangle(
        Point(cx - 0.5 * top_size, cy - 0.5 * top_size, z_top), X, Y, top_size, top_size
    );
    b.family = "masu";
    b.stage = stage;
    return b;
}

/// Longitudinal purlin or girder along Y at `x_c` sliced by `cuts` between `z_raw_bot` and `z_raw_top`.
MemberSpec make_wedged_purlin(
    double x_c,
    double y0,
    double y1,
    double width,
    double z_raw_bot,
    double z_raw_top,
    const std::vector<Plane>& cuts,
    const std::string& family,
    int stage
) {
    const double raw_depth = std::max(40.0, z_raw_top - z_raw_bot);
    const double z_mid = z_raw_bot + 0.5 * raw_depth;
    return make_straight_member(
        Point(x_c, y0, z_mid),
        Point(x_c, y1, z_mid),
        width,
        raw_depth,
        Z,
        cuts,
        family,
        stage
    );
}

/// Longitudinal purlin or girder along Y at `x_c` with horizontal bottom `z_bot` and roof-beveled top `top_cuts`.
MemberSpec make_beveled_purlin(
    double x_c,
    double y0,
    double y1,
    double width,
    double z_bot,
    double z_soffit_at_xc,
    double slope_abs,
    const std::vector<Plane>& top_cuts,
    const std::string& family,
    int stage
) {
    const double z_raw_top = z_soffit_at_xc + 0.5 * width * slope_abs + 30.0;
    return make_wedged_purlin(x_c, y0, y1, width, z_bot, z_raw_top, top_cuts, family, stage);
}

/// Sloped rafter in XZ at `y = yr` from `x_a` to `x_b` (`x_a < x_b`) whose soffit lies on `z = z0 + dz_dx * (x - x0)`, plumb-cut at both ends.
MemberSpec make_sloped_rafter_xz(
    double x_a,
    double x_b,
    double yr,
    double width,
    double depth,
    double x0,
    double z0,
    double dz_dx,
    const std::string& family,
    int stage
) {
    const Vector u_tan = Vector(1.0, 0.0, dz_dx).normalized();
    const Vector n_up = Vector(-dz_dx, 0.0, 1.0).normalized();
    const Point pa_bot(x_a, yr, z0 + dz_dx * (x_a - x0));
    const Point pb_bot(x_b, yr, z0 + dz_dx * (x_b - x0));
    const double ext = depth * std::abs(dz_dx) + 45.0;
    const Point p_start = pa_bot - u_tan * ext + n_up * (0.5 * depth);
    const Point p_end = pb_bot + u_tan * ext + n_up * (0.5 * depth);
    const Plane keep_a = Plane::from_point_normal(Point(x_a, yr, 0.0), X);
    const Plane keep_b = Plane::from_point_normal(Point(x_b, yr, 0.0), -X);
    return make_straight_member(p_start, p_end, width, depth, n_up, {keep_a, keep_b}, family, stage);
}

/// Boat-prow underside bevel planes (`sasa-guri` / `kibana`) at both cantilevered tips of a horizontal arm or tie beam.
std::vector<Plane> make_hijiki_tip_cuts(
    const Point& a,
    const Point& b,
    const Vector& along,
    double z_bot,
    double depth,
    double chamfer_len
) {
    if (chamfer_len <= 5.0)
        return {};
    const double rise = 0.42 * depth;
    const Point p_start = Point(a[0], a[1], z_bot) + along * chamfer_len;
    const Point p_end = Point(b[0], b[1], z_bot) - along * chamfer_len;
    const Vector n_start = (along * rise + Z * chamfer_len).normalized();
    const Vector n_end = (along * (-rise) + Z * chamfer_len).normalized();
    return {
        Plane::from_point_normal(p_start, n_start),
        Plane::from_point_normal(p_end, n_end),
    };
}

struct PostRef {
    size_t member_idx = 0;
    double cx = 0.0;
    double cy = 0.0;
    double wx = 0.0;
    double wy = 0.0;
    double z_bot = 0.0;
    double z_top = 0.0;
};

/// Appends an X-running penetrating *nuki* tie-rail at `y = yc`, `[z0, z0 + nh]`, cutting exact through-mortises in all pierced posts.
void append_x_nuki(
    std::vector<MemberSpec>& members,
    const std::vector<PostRef>& posts,
    double x0,
    double x1,
    double yc,
    double nw,
    double nh,
    double z0,
    int stage
) {
    if (x1 - x0 <= 80.0)
        return;
    bool any_pierced = false;
    for (const PostRef& pr : posts) {
        if (std::abs(pr.cy - yc) > 1.0)
            continue;
        if (pr.cx < x0 || pr.cx > x1)
            continue;
        if (z0 < pr.z_bot + 25.0 || z0 + nh > pr.z_top - 25.0)
            continue;
        members[pr.member_idx].subtractions.push_back(make_axis_box_cutter(
            pr.cx - 0.5 * pr.wx - 20.0,
            pr.cx + 0.5 * pr.wx + 20.0,
            yc - 0.5 * nw,
            yc + 0.5 * nw,
            z0,
            z0 + nh
        ));
        any_pierced = true;
    }
    if (!any_pierced)
        return;
    MemberSpec nuki = make_straight_member(
        Point(x0, yc, z0 + 0.5 * nh),
        Point(x1, yc, z0 + 0.5 * nh),
        nw,
        nh,
        Z,
        {},
        "nuki",
        stage
    );
    nuki.ways = {X, -X};
    members.push_back(nuki);
}

/// Appends a Y-running penetrating *nuki* tie-rail at `x = xc`, `[z0, z0 + nh]`, cutting exact through-mortises in all pierced posts.
void append_y_nuki(
    std::vector<MemberSpec>& members,
    const std::vector<PostRef>& posts,
    double xc,
    double y0,
    double y1,
    double nw,
    double nh,
    double z0,
    int stage
) {
    if (y1 - y0 <= 80.0)
        return;
    bool any_pierced = false;
    for (const PostRef& pr : posts) {
        if (std::abs(pr.cx - xc) > 1.0)
            continue;
        if (pr.cy < y0 || pr.cy > y1)
            continue;
        if (z0 < pr.z_bot + 25.0 || z0 + nh > pr.z_top - 25.0)
            continue;
        members[pr.member_idx].subtractions.push_back(make_axis_box_cutter(
            xc - 0.5 * nw,
            xc + 0.5 * nw,
            pr.cy - 0.5 * pr.wy - 20.0,
            pr.cy + 0.5 * pr.wy + 20.0,
            z0,
            z0 + nh
        ));
        any_pierced = true;
    }
    if (!any_pierced)
        return;
    MemberSpec nuki = make_straight_member(
        Point(xc, y0, z0 + 0.5 * nh),
        Point(xc, y1, z0 + 0.5 * nh),
        nw,
        nh,
        Z,
        {},
        "nuki",
        stage
    );
    nuki.ways = {Y, -Y};
    members.push_back(nuki);
}

/// Appends a raised wooden *engawa* veranda deck (`en-biki` joists, `en-gamachi` border beam, and longitudinal floorboards) across `[x_in, x_out]`.
void append_engawa_deck(
    std::vector<MemberSpec>& members,
    double x_in_col,
    double col_in_w,
    double x_out_col,
    double col_out_w,
    int n_bents,
    double bay_spacing,
    double z_deck_top,
    int stage_joist,
    int stage_plank
) {
    const double x_j0 = x_in_col + 0.5 * col_in_w;
    const double x_j1 = x_out_col - 0.5 * col_out_w;
    if (x_j1 - x_j0 <= 350.0)
        return;

    const double plank_t = 38.0;
    const double joist_w = 105.0;
    const double joist_d = 145.0;
    const double z_joist_top = z_deck_top - plank_t;
    const double z_joist_bot = z_joist_top - joist_d;

    // Transverse *en-biki* floor joists at each bent and mid-bay.
    const int n_sub = 2 * (n_bents - 1);
    for (int j = 0; j <= n_sub; ++j) {
        const double yj = bay_spacing * 0.5 * static_cast<double>(j);
        const bool on_bent = (j % 2) == 0;
        const double xb = on_bent ? x_j1 : (x_out_col - 0.5 * col_out_w);
        members.push_back(make_straight_member(
            Point(x_j0, yj, z_joist_bot + 0.5 * joist_d),
            Point(xb, yj, z_joist_bot + 0.5 * joist_d),
            joist_w,
            joist_d,
            Z,
            {},
            "keta",
            stage_joist
        ));
    }

    // Outer *en-gamachi* fascia beam trimmed cleanly between outer veranda posts.
    for (int b = 0; b + 1 < n_bents; ++b) {
        const double ya = b * bay_spacing + 0.5 * col_out_w;
        const double yb = (b + 1) * bay_spacing - 0.5 * col_out_w;
        if (yb - ya <= 120.0)
            continue;
        const double gamachi_d = joist_d + plank_t;
        members.push_back(make_straight_member(
            Point(x_out_col, ya, z_joist_bot + 0.5 * gamachi_d),
            Point(x_out_col, yb, z_joist_bot + 0.5 * gamachi_d),
            col_out_w,
            gamachi_d,
            Z,
            {},
            "keta",
            stage_plank
        ));
    }

    // Longitudinal *engawa* floorboards (`165 mm` wide with `14 mm` drainage gaps) resting on the joists.
    const double total_y = (n_bents - 1) * bay_spacing;
    const double clear_x = (x_j1 - 12.0) - (x_j0 + 12.0);
    const int n_planks = std::max(2, static_cast<int>(std::floor(clear_x / 180.0)));
    const double gap = 14.0;
    const double plank_w = (clear_x - (n_planks - 1) * gap) / static_cast<double>(n_planks);
    for (int p = 0; p < n_planks; ++p) {
        const double xp = (x_j0 + 12.0) + 0.5 * plank_w + p * (plank_w + gap);
        members.push_back(make_straight_member(
            Point(xp, -0.5 * joist_w, z_joist_top + 0.5 * plank_t),
            Point(xp, total_y + 0.5 * joist_w, z_joist_top + 0.5 * plank_t),
            plank_w,
            plank_t,
            Z,
            {},
            "engawa_deck",
            stage_plank
        ));
    }
}

struct Arm1D {
    double fixed = 0.0;
    double a0 = 0.0;
    double a1 = 0.0;
    size_t member_idx = 0;
};

bool covered_by_arms(
    double bx,
    double by,
    const std::vector<Arm1D>& x_arms,
    const std::vector<Arm1D>& y_arms,
    double margin
) {
    for (const Arm1D& xa : x_arms) {
        if (std::abs(by - xa.fixed) <= 1.0 && bx >= xa.a0 + margin && bx <= xa.a1 - margin)
            return true;
    }
    for (const Arm1D& ya : y_arms) {
        if (std::abs(bx - ya.fixed) <= 1.0 && by >= ya.a0 + margin && by <= ya.a1 - margin)
            return true;
    }
    return false;
}

void push_unique_coord(std::vector<double>& coords, double v, double tol) {
    for (double existing : coords) {
        if (std::abs(existing - v) <= tol)
            return;
    }
    coords.push_back(v);
}

} // namespace

FrameGuide::FrameGuide(const WagoyaRoofFrame& d, double offset_x)
    : WoodSession("wagoya_roof_frame") {

    const int n_bents = std::max(2, d.bents);
    const int n_pb = std::max(2, d.purlin_bays);
    const double p = std::max(0.15, d.roof_pitch);
    const double x_ridge = 0.5 * d.span;
    const double z_apex = d.eaves_height + p * x_ridge;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;
    const bool has_engawa = d.engawa_aisle > 250.0;
    const double x_outer_r = has_engawa ? (d.span + d.engawa_aisle) : d.span;

    const Plane keep_below_left = plane_keep_below_xz(x_ridge, z_apex, p);
    const Plane keep_below_right = plane_keep_below_xz(x_ridge, z_apex, -p);

    const double z_soseki_top = 140.0;
    const double z_col_top = d.eaves_height - d.keta_depth;
    const double w_hari = 0.92 * d.column_size;
    const double ago_notch = std::min(55.0, 0.25 * d.keta_depth);
    const double z_hari_seat = d.eaves_height - 0.5 * d.column_size * p - ago_notch;
    const double z_hari_top = z_hari_seat + d.hari_depth;

    const double col_en = 0.86 * d.column_size;
    const double keta_en_d = 0.86 * d.keta_depth;
    const double z_en_soffit = d.eaves_height - p * d.engawa_aisle;
    const double z_en_col_top = z_en_soffit - keta_en_d;
    const double z_en_seat = z_en_soffit - 0.5 * col_en * p - 0.8 * ago_notch;

    // 1. Stone *soseki* plinths (`stage = 0`) and *hashira* columns (`stage = 1`).
    std::vector<PostRef> wall_posts;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_soseki_top, d.column_size, 0));
        _blocks.push_back(make_soseki_plinth(d.span, yc, z_soseki_top, d.column_size, 0));

        const size_t idx_l = _members.size();
        _members.push_back(make_straight_member(
            Point(0.0, yc, z_soseki_top),
            Point(0.0, yc, z_col_top),
            d.column_size,
            d.column_size,
            X,
            {},
            "hashira",
            1
        ));
        wall_posts.push_back(PostRef{idx_l, 0.0, yc, d.column_size, d.column_size, z_soseki_top, z_col_top});

        const size_t idx_r = _members.size();
        _members.push_back(make_straight_member(
            Point(d.span, yc, z_soseki_top),
            Point(d.span, yc, z_col_top),
            d.column_size,
            d.column_size,
            X,
            {},
            "hashira",
            1
        ));
        wall_posts.push_back(PostRef{idx_r, d.span, yc, d.column_size, d.column_size, z_soseki_top, z_col_top});

        if (has_engawa) {
            _blocks.push_back(make_soseki_plinth(x_outer_r, yc, z_soseki_top, col_en, 0));
            const size_t idx_e = _members.size();
            _members.push_back(make_straight_member(
                Point(x_outer_r, yc, z_soseki_top),
                Point(x_outer_r, yc, z_en_col_top),
                col_en,
                col_en,
                X,
                {},
                "hashira",
                1
            ));
            wall_posts.push_back(PostRef{idx_e, x_outer_r, yc, col_en, col_en, z_soseki_top, z_en_col_top});
        }
    }

    // 2. Penetrating *ashigatame-nuki* (foot ties) and *uchinori-nuki* (lintel ties) with *chigai-nuki* vertical stagger (`stages = 2, 3`).
    const double nw = 0.26 * d.column_size;
    const double nh = 0.68 * d.column_size;
    const double nuki_tail = 0.80 * d.column_size;
    const double z_ashi_y = z_soseki_top + 340.0;
    const double z_ashi_x = z_ashi_y + nh + 24.0;
    const double z_uchi_y = std::min(z_col_top - 2.0 * nh - 140.0, 2120.0);
    const double z_uchi_x = z_uchi_y + nh + 24.0;

    append_y_nuki(_members, wall_posts, 0.0, -nuki_tail, total_y + nuki_tail, nw, nh, z_ashi_y, 2);
    append_y_nuki(_members, wall_posts, d.span, -nuki_tail, total_y + nuki_tail, nw, nh, z_ashi_y, 2);
    append_y_nuki(_members, wall_posts, 0.0, -nuki_tail, total_y + nuki_tail, nw, nh, z_uchi_y, 2);
    append_y_nuki(_members, wall_posts, d.span, -nuki_tail, total_y + nuki_tail, nw, nh, z_uchi_y, 2);

    // Gable wall transverse *nuki* (`b = 0` and `b = n_bents - 1`) keeping interior hall open.
    append_x_nuki(_members, wall_posts, -nuki_tail, d.span + nuki_tail, 0.0, nw, nh, z_ashi_x, 3);
    append_x_nuki(_members, wall_posts, -nuki_tail, d.span + nuki_tail, total_y, nw, nh, z_ashi_x, 3);
    append_x_nuki(_members, wall_posts, -nuki_tail, d.span + nuki_tail, 0.0, nw, nh, z_uchi_x, 3);
    append_x_nuki(_members, wall_posts, -nuki_tail, d.span + nuki_tail, total_y, nw, nh, z_uchi_x, 3);

    if (has_engawa) {
        append_engawa_deck(
            _members, d.span, d.column_size, x_outer_r, col_en, n_bents, d.bay_spacing, 540.0, 2, 3
        );
    }

    // 3. *Kyōro-gumi* longitudinal *nokigeta* eave girders directly atop *hashira* (`stage = 4`), notched via *watari-ago* for *kyōro-bari*.
    const size_t keta_l_idx = _members.size();
    _members.push_back(make_beveled_purlin(
        0.0, y0, y1, d.column_size, z_col_top, d.eaves_height, p, {keep_below_left}, "keta", 4
    ));
    const size_t keta_r_idx = _members.size();
    _members.push_back(make_beveled_purlin(
        d.span, y0, y1, d.column_size, z_col_top, d.eaves_height, p, {keep_below_right}, "keta", 4
    ));

    size_t keta_en_idx = 0;
    if (has_engawa) {
        keta_en_idx = _members.size();
        _members.push_back(make_beveled_purlin(
            x_outer_r, y0, y1, col_en, z_en_col_top, z_en_soffit, p, {keep_below_right}, "keta", 4
        ));
    }

    // 4. Transverse *kyōro-bari* tie beams (`stage = 5`) with gracefully arched *chōna-bari* underside and level top seat for *koyazuka*.
    const double arch_rise = std::min(75.0, 0.24 * d.hari_depth);
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _members[keta_l_idx].subtractions.push_back(make_axis_box_cutter(
            -0.5 * d.column_size - 20.0,
            0.5 * d.column_size + 20.0,
            yc - 0.5 * w_hari,
            yc + 0.5 * w_hari,
            z_hari_seat,
            z_apex + 100.0
        ));
        _members[keta_r_idx].subtractions.push_back(make_axis_box_cutter(
            d.span - 0.5 * d.column_size - 20.0,
            d.span + 0.5 * d.column_size + 20.0,
            yc - 0.5 * w_hari,
            yc + 0.5 * w_hari,
            z_hari_seat,
            z_apex + 100.0
        ));

        const double x_in_0 = 0.5 * d.column_size;
        const double x_in_1 = d.span - 0.5 * d.column_size;
        const std::array<double, 7> x_sec = {
            -0.5 * d.column_size,
            x_in_0,
            x_in_0 + 0.22 * (x_in_1 - x_in_0),
            0.5 * d.span,
            x_in_0 + 0.78 * (x_in_1 - x_in_0),
            x_in_1,
            d.span + 0.5 * d.column_size,
        };
        const std::array<double, 7> arch_f = {0.0, 0.0, 0.68, 1.0, 0.68, 0.0, 0.0};
        std::vector<Polyline> hari_secs;
        hari_secs.reserve(x_sec.size());
        for (size_t s = 0; s < x_sec.size(); ++s) {
            hari_secs.push_back(rafter_section_xz(
                x_sec[s], yc, w_hari, z_hari_seat + arch_rise * arch_f[s], z_hari_top
            ));
        }
        _members.push_back(make_variable_member(
            hari_secs,
            {keep_below_left, keep_below_right},
            "wagoya_beam",
            5
        ));

        if (has_engawa) {
            const double w_en_hari = 0.85 * w_hari;
            const double h_en_hari = std::min(220.0, z_col_top - z_en_seat - 60.0);
            const double z_tsunagi_top = z_en_seat + std::max(150.0, h_en_hari);
            _members[keta_en_idx].subtractions.push_back(make_axis_box_cutter(
                x_outer_r - 0.5 * col_en - 20.0,
                x_outer_r + 0.5 * col_en + 20.0,
                yc - 0.5 * w_en_hari,
                yc + 0.5 * w_en_hari,
                z_en_seat,
                z_apex + 100.0
            ));
            _members.push_back(make_straight_member(
                Point(d.span + 0.5 * d.column_size, yc, 0.5 * (z_en_seat + z_tsunagi_top)),
                Point(x_outer_r + 0.5 * col_en, yc, 0.5 * (z_en_seat + z_tsunagi_top)),
                w_en_hari,
                z_tsunagi_top - z_en_seat,
                Z,
                {keep_below_right},
                "wagoya_beam",
                5
            ));
        }
    }

    // 5. *Wagoya* attic lattice (*koyagumi*): vertical *koyazuka* & *munazuka* struts (`stage = 6`),
    //    penetrating X & Y *koya-nuki* ties (`stages = 7, 8`), and beveled *moya* purlins + pentagonal *munagi* (`stage = 9`).
    const double post_w = 0.90 * d.purlin_size;
    std::vector<PostRef> attic_posts;
    std::vector<double> station_xs;
    std::vector<double> station_moya_bots;

    for (int k = 1; k <= 2 * n_pb - 1; ++k) {
        const double xk = d.span * static_cast<double>(k) / static_cast<double>(2 * n_pb);
        const bool is_ridge = (k == n_pb);
        const double z_sof = (k <= n_pb) ? (d.eaves_height + p * xk) : (d.eaves_height + p * (d.span - xk));
        const double z_moya_bot = std::max(
            z_hari_top + 90.0,
            z_sof - (is_ridge ? 1.12 * d.purlin_size : d.purlin_size)
        );
        station_xs.push_back(xk);
        station_moya_bots.push_back(z_moya_bot);

        for (int b = 0; b < n_bents; ++b) {
            const double yc = b * d.bay_spacing;
            const size_t idx_p = _members.size();
            _members.push_back(make_straight_member(
                Point(xk, yc, z_hari_top),
                Point(xk, yc, z_moya_bot),
                post_w,
                post_w,
                X,
                {},
                "wagoya_post",
                6
            ));
            attic_posts.push_back(PostRef{idx_p, xk, yc, post_w, post_w, z_hari_top, z_moya_bot});
        }
    }

    // Transverse & longitudinal *koya-nuki* piercing the taller *koyazuka* and *munazuka* struts (`stages = 7, 8`).
    const double kn_w = 0.28 * post_w;
    const double kn_h = 0.68 * post_w;
    const double kn_tail = 0.90 * post_w;
    const double z_kn_x = z_hari_top + 220.0;
    const double z_kn_y = z_kn_x + kn_h + 22.0;
    const double z_muna_y = z_kn_y + kn_h + 260.0;

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        double x_kn_min = 1e9;
        double x_kn_max = -1e9;
        for (size_t s = 0; s < station_xs.size(); ++s) {
            if (station_moya_bots[s] >= z_kn_x + kn_h + 30.0) {
                x_kn_min = std::min(x_kn_min, station_xs[s]);
                x_kn_max = std::max(x_kn_max, station_xs[s]);
            }
        }
        if (x_kn_max > x_kn_min + 50.0) {
            append_x_nuki(
                _members,
                attic_posts,
                x_kn_min - 0.5 * post_w - kn_tail,
                x_kn_max + 0.5 * post_w + kn_tail,
                yc,
                kn_w,
                kn_h,
                z_kn_x,
                7
            );
        }
    }

    for (size_t s = 0; s < station_xs.size(); ++s) {
        if (station_moya_bots[s] >= z_kn_y + kn_h + 30.0) {
            append_y_nuki(
                _members,
                attic_posts,
                station_xs[s],
                -kn_tail,
                total_y + kn_tail,
                kn_w,
                kn_h,
                z_kn_y,
                8
            );
        }
        if (station_moya_bots[s] >= z_muna_y + kn_h + 35.0) {
            append_y_nuki(
                _members,
                attic_posts,
                station_xs[s],
                -kn_tail,
                total_y + kn_tail,
                kn_w,
                kn_h,
                z_muna_y,
                8
            );
        }
    }

    for (int k = 1; k <= 2 * n_pb - 1; ++k) {
        const size_t s = static_cast<size_t>(k - 1);
        const double xk = station_xs[s];
        const double z_sof = (k <= n_pb) ? (d.eaves_height + p * xk) : (d.eaves_height + p * (d.span - xk));
        std::vector<Plane> top_cuts;
        if (k < n_pb) {
            top_cuts = {keep_below_left};
        } else if (k > n_pb) {
            top_cuts = {keep_below_right};
        } else {
            top_cuts = {keep_below_left, keep_below_right};
        }
        _members.push_back(make_beveled_purlin(
            xk, y0, y1, d.purlin_size, station_moya_bots[s], z_sof, p, top_cuts, "wagoya_purlin", 9
        ));
    }

    // Longitudinal *kayaoi* eave soffit battens (`stage = 9`, supporting the outer rafter tips).
    const double x_eave_l = -d.eaves_left;
    const double x_eave_r = x_outer_r + d.eaves_right;
    const double w_kayaoi = 95.0;
    const double d_kayaoi = 115.0;
    const double x_kay_l = x_eave_l + 110.0;
    const double x_kay_r = x_eave_r - 110.0;
    _members.push_back(make_beveled_purlin(
        x_kay_l,
        y0,
        y1,
        w_kayaoi,
        (d.eaves_height + p * x_kay_l) - d_kayaoi,
        d.eaves_height + p * x_kay_l,
        p,
        {keep_below_left},
        "kayaoi",
        9
    ));
    _members.push_back(make_beveled_purlin(
        x_kay_r,
        y0,
        y1,
        w_kayaoi,
        (d.eaves_height + p * (d.span - x_kay_r)) - d_kayaoi,
        d.eaves_height + p * (d.span - x_kay_r),
        p,
        {keep_below_right},
        "kayaoi",
        9
    ));

    // 6. Sloped *taruki* common rafters (`stage = 10`) meeting at a plumb ridge miter.
    const double span_y = y1 - y0 - d.rafter_width;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(200.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * d.rafter_width) +
                          span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_ridge, yr, d.rafter_width, d.rafter_depth, x_ridge, z_apex, p, "rafter", 10
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_ridge, x_eave_r, yr, d.rafter_width, d.rafter_depth, x_ridge, z_apex, -p, "rafter", 10
        ));
    }

    if (std::abs(offset_x) > 1e-6)
        shift_x(offset_x);
    draw();
}

FrameGuide::FrameGuide(const HanegiLeverFrame& d, double offset_x)
    : WoodSession("hanegi_lever_frame") {

    const int n_bents = std::max(2, d.bents);
    const int sub = std::max(1, d.levers_per_bay);
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double p_ji = std::max(0.18, d.ji_pitch);
    const double p_hien = std::clamp(d.hien_pitch, 0.06, p_ji - 0.06);
    const double p_no = std::max(0.32, d.noyane_pitch);

    const double x_moya_l = -0.5 * d.moya_span;
    const double x_moya_r = 0.5 * d.moya_span;
    const double x_wall_r = x_moya_r + d.aisle_span;
    const double x_wall_l = -x_wall_r;

    // Analytical geometry in local outward coordinate `u = s * (x - x_wall)` (`u = 0` at outer wall, `u = u_eave` at eave tip).
    const double u_eave = std::max(1800.0, d.eave_overhang);
    const double u_moya = -d.aisle_span;
    const double u_ji_0 = -300.0;
    const double u_ji_1 = 0.52 * u_eave;
    const double u_kioi = u_ji_1 - 95.0;
    const double u_hien_0 = u_kioi - 540.0;
    const double u_uke = u_hien_0 + 75.0;
    const double u_kayaoi = u_eave - 135.0;

    const double w_raf = 76.0;
    const double h_ji = 96.0;
    const double h_hien = 90.0;
    const double h_no = 100.0;
    const double dz_ji = h_ji * std::sqrt(1.0 + p_ji * p_ji);
    const double dz_hien = h_hien * std::sqrt(1.0 + p_hien * p_hien);

    const double z_eaves = d.eaves_height;
    const double z_ji_top_0 = z_eaves + dz_ji;
    const double z_ji_top_kioi = (z_eaves - p_ji * u_kioi) + dz_ji;
    const double z_hien_bot_kioi = z_ji_top_kioi + 108.0;
    const double z_hien_top_kayaoi =
        (z_hien_bot_kioi - p_hien * (u_kayaoi - u_kioi)) + dz_hien;
    const double w_kayaoi = 160.0;
    const double z_kayaoi_top = z_hien_top_kayaoi + 0.5 * w_kayaoi * p_hien + 115.0;

    // Fulcrum height of *hanegi-makura* over *ji-daruki* at `u = 0` sets exact lever slope `p_lev` lifting *kayaoi*.
    const double dz_makura = std::max(185.0, d.hanegi_pitch * 860.0);
    const double z_makura_top_0 = z_ji_top_0 + dz_makura;
    const double p_lev = std::max(0.10, (z_makura_top_0 - z_kayaoi_top) / u_kayaoi);

    const double dz_lev_root = d.lever_root_depth * std::sqrt(1.0 + p_lev * p_lev);
    const double dz_lev_tip = d.lever_tip_depth * std::sqrt(1.0 + p_lev * p_lev);
    const double z_han_bot_moya = z_makura_top_0 - p_lev * u_moya;
    const double z_osae_top =
        z_han_bot_moya + dz_lev_root + 0.5 * d.column_size * p_lev + 195.0;

    // Upper *noyane* weather roof soffit rising inward at `p_no` from above the outer *hanegi* nose to the central ridge `x = 0`.
    const double z_no_at_kayaoi = z_kayaoi_top + dz_lev_tip + 95.0;
    const double z_no_apex = z_no_at_kayaoi + p_no * (x_wall_r + u_kayaoi);

    const double z_soseki_top = 140.0;
    const double col_wall = 0.92 * d.column_size;
    const double z_wall_col_top = z_eaves - 230.0;
    const double z_moya_col_top = d.double_sided
                                      ? (z_han_bot_moya - 240.0)
                                      : (z_han_bot_moya - 240.0);
    const double z_rear_soffit = z_no_apex - p_no * (0.5 * d.moya_span);
    const double z_rear_col_top = z_rear_soffit - 230.0;

    // 1. Stone *soseki* plinths (`stage = 0`) and inner *moya-bashira* + outer *gawa-bashira* columns (`stage = 1`).
    std::vector<PostRef> posts;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        if (d.double_sided) {
            _blocks.push_back(make_soseki_plinth(x_wall_l, yc, z_soseki_top, col_wall, 0));
            const size_t idx_wl = _members.size();
            _members.push_back(make_straight_member(
                Point(x_wall_l, yc, z_soseki_top),
                Point(x_wall_l, yc, z_wall_col_top),
                col_wall,
                col_wall,
                X,
                {},
                "hashira",
                1
            ));
            posts.push_back(PostRef{idx_wl, x_wall_l, yc, col_wall, col_wall, z_soseki_top, z_wall_col_top});
        }

        const double z_ml_top = d.double_sided ? z_moya_col_top : z_rear_col_top;
        _blocks.push_back(make_soseki_plinth(x_moya_l, yc, z_soseki_top, d.column_size, 0));
        const size_t idx_ml = _members.size();
        _members.push_back(make_straight_member(
            Point(x_moya_l, yc, z_soseki_top),
            Point(x_moya_l, yc, z_ml_top),
            d.column_size,
            d.column_size,
            X,
            {},
            "hashira",
            1
        ));
        posts.push_back(PostRef{idx_ml, x_moya_l, yc, d.column_size, d.column_size, z_soseki_top, z_ml_top});

        _blocks.push_back(make_soseki_plinth(x_moya_r, yc, z_soseki_top, d.column_size, 0));
        const size_t idx_mr = _members.size();
        _members.push_back(make_straight_member(
            Point(x_moya_r, yc, z_soseki_top),
            Point(x_moya_r, yc, z_moya_col_top),
            d.column_size,
            d.column_size,
            X,
            {},
            "hashira",
            1
        ));
        posts.push_back(PostRef{idx_mr, x_moya_r, yc, d.column_size, d.column_size, z_soseki_top, z_moya_col_top});

        _blocks.push_back(make_soseki_plinth(x_wall_r, yc, z_soseki_top, col_wall, 0));
        const size_t idx_wr = _members.size();
        _members.push_back(make_straight_member(
            Point(x_wall_r, yc, z_soseki_top),
            Point(x_wall_r, yc, z_wall_col_top),
            col_wall,
            col_wall,
            X,
            {},
            "hashira",
            1
        ));
        posts.push_back(PostRef{idx_wr, x_wall_r, yc, col_wall, col_wall, z_soseki_top, z_wall_col_top});
    }

    // 2. Penetrating *nuki* tie-rails (`stages = 2, 3`) + transverse aisle/core *kōryō* tie beams (`stage = 4`).
    const double nw = 0.26 * d.column_size;
    const double nh = 0.66 * d.column_size;
    const double n_tail = 0.80 * d.column_size;
    const double z_ashi_y = z_soseki_top + 340.0;
    const double z_ashi_x = z_ashi_y + nh + 24.0;
    const double z_uchi_y = 2240.0;
    const double z_uchi_x = z_uchi_y + nh + 24.0;
    const double x_nuki_l = (d.double_sided ? x_wall_l : x_moya_l) - n_tail;
    const double x_nuki_r = x_wall_r + n_tail;

    if (d.double_sided) {
        append_y_nuki(_members, posts, x_wall_l, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 2);
        append_y_nuki(_members, posts, x_wall_l, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
    } else {
        append_engawa_deck(
            _members, x_moya_r, d.column_size, x_wall_r, col_wall, n_bents, d.bay_spacing, 540.0, 2, 3
        );
    }
    append_y_nuki(_members, posts, x_moya_l, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 2);
    append_y_nuki(_members, posts, x_moya_r, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 2);
    if (d.double_sided)
        append_y_nuki(_members, posts, x_wall_r, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 2);
    append_y_nuki(_members, posts, x_moya_l, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
    append_y_nuki(_members, posts, x_moya_r, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
    append_y_nuki(_members, posts, x_wall_r, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);

    const double x_ashi_r = d.double_sided ? x_nuki_r : (x_moya_r + n_tail);
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        if (b == 0 || b == n_bents - 1)
            append_x_nuki(_members, posts, x_nuki_l, x_ashi_r, yc, nw, nh, z_ashi_x, 3);
        append_x_nuki(_members, posts, x_nuki_l, x_nuki_r, yc, nw, nh, z_uchi_x, 3);

        // Transverse *tsunagi-bari* & central *moya-bari* resting directly on the continuous transverse *uchinori-nuki*!
        const double z_bari_0 = z_uchi_x + nh;
        const double h_bari = 210.0;
        const double w_bari = 0.78 * d.column_size;
        _members.push_back(make_straight_member(
            Point(x_moya_l + 0.5 * d.column_size, yc, z_bari_0 + 0.5 * h_bari),
            Point(x_moya_r - 0.5 * d.column_size, yc, z_bari_0 + 0.5 * h_bari),
            w_bari,
            h_bari,
            Z,
            {},
            "wagoya_beam",
            4
        ));
        _members.push_back(make_straight_member(
            Point(x_moya_r + 0.5 * d.column_size, yc, z_bari_0 + 0.5 * h_bari),
            Point(x_wall_r - 0.5 * col_wall, yc, z_bari_0 + 0.5 * h_bari),
            w_bari,
            h_bari,
            Z,
            {},
            "wagoya_beam",
            4
        ));
        if (d.double_sided) {
            _members.push_back(make_straight_member(
                Point(x_wall_l + 0.5 * col_wall, yc, z_bari_0 + 0.5 * h_bari),
                Point(x_moya_l - 0.5 * d.column_size, yc, z_bari_0 + 0.5 * h_bari),
                w_bari,
                h_bari,
                Z,
                {},
                "wagoya_beam",
                4
            ));
        }
    }

    // Rafter Y-stations across `[y0, y1]`.
    const double span_y = y1 - y0 - w_raf;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(200.0, d.rafter_spacing))));

    // Helper building one complete *futatsu-daruki + hanegi + noyane* eave side (`side = +1` right, `-1` left).
    const std::vector<double> sides = d.double_sided ? std::vector<double>{-1.0, 1.0} : std::vector<double>{1.0};
    for (double s : sides) {
        const double x_wall = s * x_wall_r;
        const double x_moya = s * x_moya_r;
        const double m_ji = -s * p_ji;
        const double m_hien = -s * p_hien;
        const double m_lev = -s * p_lev;
        const double m_no = -s * p_no;

        const Plane below_ji_bot = plane_keep_below_xz(x_wall, z_eaves, m_ji);
        const Plane above_ji_top = plane_keep_above_xz(x_wall, z_ji_top_0, m_ji);
        const Plane below_hien_bot = plane_keep_below_xz(x_wall + s * u_kioi, z_hien_bot_kioi, m_hien);
        const Plane above_hien_top =
            plane_keep_above_xz(x_wall + s * u_kioi, z_hien_bot_kioi + dz_hien, m_hien);
        const Plane below_han_bot = plane_keep_below_xz(x_wall, z_makura_top_0, m_lev);
        const Plane above_han_top_root =
            plane_keep_above_xz(x_wall, z_makura_top_0 + dz_lev_root, m_lev);
        const Plane below_no_bot = plane_keep_below_xz(0.0, z_no_apex, m_no);

        // 3a. Outer *marugeta* (`stage = 5`) & inner *moya-geta* (`stage = 5`) atop columns.
        _members.push_back(make_beveled_purlin(
            x_wall, y0, y1, col_wall, z_wall_col_top, z_eaves, p_ji, {below_ji_bot}, "keta", 5
        ));
        _members.push_back(make_beveled_purlin(
            x_moya, y0, y1, d.column_size, z_moya_col_top, z_han_bot_moya, p_lev, {below_han_bot}, "keta", 5
        ));

        // 3b. Lower exposed *ji-daruki* base rafters (`stage = 6`).
        const double x_ji_a = std::min(x_wall + s * u_ji_0, x_wall + s * u_ji_1);
        const double x_ji_b = std::max(x_wall + s * u_ji_0, x_wall + s * u_ji_1);
        for (int i = 0; i <= n_raf; ++i) {
            const double yr = (y0 + 0.5 * w_raf) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
            _members.push_back(make_sloped_rafter_xz(
                x_ji_a, x_ji_b, yr, w_raf, h_ji, x_wall, z_eaves, m_ji, "rafter", 6
            ));
        }

        // 3c. *Kioi* & inner *kioi-uke* battens (`stage = 7`) + *hanegi-makura* fulcrum girder (`stage = 7`).
        _members.push_back(make_wedged_purlin(
            x_wall + s * u_uke,
            y0,
            y1,
            90.0,
            z_ji_top_0 - p_ji * u_uke - 60.0,
            z_hien_bot_kioi - p_hien * (u_uke - u_kioi) + 60.0,
            {above_ji_top, below_hien_bot},
            "kayaoi",
            7
        ));
        _members.push_back(make_wedged_purlin(
            x_wall + s * u_kioi,
            y0,
            y1,
            135.0,
            z_ji_top_kioi - 80.0,
            z_hien_bot_kioi + 80.0,
            {above_ji_top, below_hien_bot},
            "kayaoi",
            7
        ));
        _members.push_back(make_wedged_purlin(
            x_wall,
            y0,
            y1,
            col_wall,
            z_ji_top_0 - 90.0,
            z_makura_top_0 + 90.0,
            {above_ji_top, below_han_bot},
            "keta",
            7
        ));

        // 3d. Outer upward-tilted *hien-daruki* flying rafters (`stage = 8`) + heavy *kayaoi* eave fascia (`stage = 9`).
        const double x_hien_a = std::min(x_wall + s * u_hien_0, x_wall + s * u_eave);
        const double x_hien_b = std::max(x_wall + s * u_hien_0, x_wall + s * u_eave);
        for (int i = 0; i <= n_raf; ++i) {
            const double yr = (y0 + 0.5 * w_raf) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
            _members.push_back(make_sloped_rafter_xz(
                x_hien_a,
                x_hien_b,
                yr,
                w_raf,
                h_hien,
                x_wall + s * u_kioi,
                z_hien_bot_kioi,
                m_hien,
                "rafter",
                8
            ));
        }

        _members.push_back(make_wedged_purlin(
            x_wall + s * u_kayaoi,
            y0,
            y1,
            w_kayaoi,
            z_hien_top_kayaoi - 90.0,
            z_kayaoi_top + 60.0,
            {above_hien_top, below_han_bot},
            "kayaoi",
            9
        ));

        // 3e. Tapered *hanegi* lever beams (`stage = 10`) pivoting over *hanegi-makura* from *moya-geta* to *kayaoi*.
        const double u_tail = u_moya - 0.5 * d.column_size - 80.0;
        const double u_nose = u_kayaoi + 0.45 * w_kayaoi;
        const int n_levers = (n_bents - 1) * sub + 1;
        for (int i = 0; i < n_levers; ++i) {
            const double yl = d.bay_spacing * static_cast<double>(i) / static_cast<double>(sub);
            std::vector<double> us = {u_tail, 0.0, u_nose};
            std::vector<double> dzs = {dz_lev_root, dz_lev_root, dz_lev_tip};
            if (s < 0.0) {
                std::reverse(us.begin(), us.end());
                std::reverse(dzs.begin(), dzs.end());
            }
            std::vector<Polyline> secs;
            for (size_t k = 0; k < us.size(); ++k) {
                const double xk = x_wall + s * us[k];
                const double zb = z_makura_top_0 - p_lev * us[k];
                secs.push_back(rafter_section_xz(xk, yl, d.lever_width, zb, zb + dzs[k]));
            }
            _members.push_back(make_variable_member(secs, {}, "hanegi", 10));
        }

        // 3f. *Hanegi-osae* counterweight girder (`stage = 11`) pressing down on the inner *hanegi* tails + *noyane* upper roof (`stages = 12..14`).
        const Plane flat_osae_top = plane_keep_below_xz(x_moya, z_osae_top, 0.0);
        _members.push_back(make_wedged_purlin(
            x_moya,
            y0,
            y1,
            d.column_size,
            z_han_bot_moya + dz_lev_root - 90.0,
            z_osae_top + 40.0,
            {above_han_top_root, flat_osae_top},
            "keta",
            11
        ));

        // Eave *no-geta* filler on top of outer *hanegi* tips (`stage = 13`).
        const double slope_taper_top =
            ((z_makura_top_0 + dz_lev_root) - (z_makura_top_0 - p_lev * u_nose + dz_lev_tip)) / u_nose;
        const Plane above_han_taper = plane_keep_above_xz(
            x_wall, z_makura_top_0 + dz_lev_root, -s * slope_taper_top
        );
        _members.push_back(make_wedged_purlin(
            x_wall + s * u_kayaoi,
            y0,
            y1,
            135.0,
            z_kayaoi_top + dz_lev_tip - 80.0,
            z_no_at_kayaoi + 90.0,
            {above_han_taper, below_no_bot},
            "wagoya_purlin",
            13
        ));

        // Two *noyane* purlin lines (`x = x_moya` over *hanegi-osae*, and `u_out = -120` just inboard of fulcrum on flat *hanegi* back).
        const double pur_w = 150.0;
        const double x_no_mid = x_wall - s * 120.0;
        const double z_nomoya_moya_sof = z_no_apex - p_no * std::abs(x_moya);
        const double z_nomoya_moya_bot = std::max(z_osae_top + 90.0, z_nomoya_moya_sof - pur_w);
        const double z_han_top_mid = z_makura_top_0 + 120.0 * p_lev + dz_lev_root;
        const double z_nomoya_wall_sof = z_no_apex - p_no * std::abs(x_no_mid);
        const double z_nomoya_wall_bot = std::max(z_han_top_mid + 90.0, z_nomoya_wall_sof - pur_w);

        for (int b = 0; b < n_bents; ++b) {
            const double yc = b * d.bay_spacing;
            _members.push_back(make_straight_member(
                Point(x_moya, yc, z_osae_top),
                Point(x_moya, yc, z_nomoya_moya_bot),
                d.lever_width,
                d.lever_width,
                X,
                {},
                "wagoya_post",
                12
            ));
            _members.push_back(make_straight_member(
                Point(x_no_mid, yc, z_han_top_mid - 50.0),
                Point(x_no_mid, yc, z_nomoya_wall_bot),
                d.lever_width,
                d.lever_width,
                X,
                {above_han_top_root},
                "wagoya_post",
                12
            ));
        }

        _members.push_back(make_beveled_purlin(
            x_moya, y0, y1, pur_w, z_nomoya_moya_bot, z_nomoya_moya_sof, p_no, {below_no_bot}, "wagoya_purlin", 13
        ));
        _members.push_back(make_beveled_purlin(
            x_no_mid, y0, y1, pur_w, z_nomoya_wall_bot, z_nomoya_wall_sof, p_no, {below_no_bot}, "wagoya_purlin", 13
        ));

        // Upper *no-daruki* weather rafters (`stage = 14`).
        const double x_no_a = std::min(0.0, x_wall + s * u_eave);
        const double x_no_b = std::max(0.0, x_wall + s * u_eave);
        for (int i = 0; i <= n_raf; ++i) {
            const double yr = (y0 + 0.5 * w_raf) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
            _members.push_back(make_sloped_rafter_xz(
                x_no_a, x_no_b, yr, w_raf, h_no, 0.0, z_no_apex, m_no, "rafter", 14
            ));
        }
    }

    // Rear single-tier slope on `-X` when `double_sided` is false (`single_engawa_hanegi`).
    if (!d.double_sided) {
        if (z_rear_col_top > z_uchi_y + 2.5 * nh + 400.0) {
            append_y_nuki(
                _members,
                posts,
                x_moya_l,
                -n_tail,
                total_y + n_tail,
                nw,
                nh,
                z_rear_col_top - nh - 380.0,
                2
            );
        }
        const Plane below_rear = plane_keep_below_xz(0.0, z_no_apex, p_no);
        _members.push_back(make_beveled_purlin(
            x_moya_l, y0, y1, d.column_size, z_rear_col_top, z_rear_soffit, p_no, {below_rear}, "keta", 5
        ));
        const double x_rear_eave = x_moya_l - 1150.0;
        const double x_rear_kay = x_rear_eave + 110.0;
        _members.push_back(make_beveled_purlin(
            x_rear_kay,
            y0,
            y1,
            100.0,
            (z_no_apex + p_no * x_rear_kay) - 115.0,
            z_no_apex + p_no * x_rear_kay,
            p_no,
            {below_rear},
            "kayaoi",
            13
        ));
        for (int i = 0; i <= n_raf; ++i) {
            const double yr = (y0 + 0.5 * w_raf) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
            _members.push_back(make_sloped_rafter_xz(
                x_rear_eave, 0.0, yr, w_raf, h_no, 0.0, z_no_apex, p_no, "rafter", 14
            ));
        }
    }

    // Central *munazuka* ridge struts & pentagonal *munagi* ridgepole (`stages = 12, 13`).
    const double z_bari_top = z_uchi_x + nh + 210.0;
    const double pur_w = 160.0;
    const double z_munagi_bot = z_no_apex - 1.12 * pur_w;
    std::vector<PostRef> muna_posts;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        const size_t idx_mp = _members.size();
        _members.push_back(make_straight_member(
            Point(0.0, yc, z_bari_top),
            Point(0.0, yc, z_munagi_bot),
            d.lever_width,
            d.lever_width,
            X,
            {},
            "wagoya_post",
            12
        ));
        muna_posts.push_back(PostRef{idx_mp, 0.0, yc, d.lever_width, d.lever_width, z_bari_top, z_munagi_bot});
    }
    append_y_nuki(
        _members,
        muna_posts,
        0.0,
        -n_tail,
        total_y + n_tail,
        0.28 * d.lever_width,
        0.68 * d.lever_width,
        0.5 * (z_bari_top + z_munagi_bot),
        12
    );
    _members.push_back(make_beveled_purlin(
        0.0,
        y0,
        y1,
        pur_w,
        z_munagi_bot,
        z_no_apex,
        p_no,
        {plane_keep_below_xz(0.0, z_no_apex, p_no), plane_keep_below_xz(0.0, z_no_apex, -p_no)},
        "wagoya_purlin",
        13
    ));

    // Shift local origin so leftmost point starts near `x = 0` before applying `offset_x`.
    const double x_leftmost = d.double_sided ? (x_wall_l - u_eave) : (x_moya_l - 1150.0);
    shift_x(-x_leftmost + offset_x);
    draw();
}

FrameGuide::FrameGuide(const KumimonoBracketFrame& d, double offset_x)
    : WoodSession("kumimono_bracket_frame") {

    const int nx = std::max(1, d.bays_x);
    const int ny = std::max(1, d.bays_y);
    const int n_steps = std::clamp(d.steps, 1, 3);
    const int inter = std::max(0, d.intercolumnar_sets);
    const double D = std::max(180.0, d.column_size);
    const double s = std::max(1.10 * D, d.step_projection);

    const double total_x = nx * d.bay_x;
    const double total_y = ny * d.bay_y;

    // *Kiwari* modular proportions derived from pillar diameter `D`.
    const double z_soseki_top = 140.0;
    const double z_col_top = z_soseki_top + d.column_height;
    const double w_kashira = 0.44 * D;
    const double h_kashira = 0.76 * D;
    const double z_kashira_bot = z_col_top - h_kashira;
    const double kibana_proj = 1.15 * D;

    const double w_daiwa = 1.08 * D;
    const double h_daiwa = 0.42 * D;
    const double z_daiwa_top = z_col_top + h_daiwa;
    const double daiwa_proj = 1.28 * D;

    const double w_hijiki = 0.40 * D;
    const double h_hijiki = 0.56 * D;
    const double h_masu = 0.40 * D;
    const double daito_bot = 1.04 * D;
    const double daito_top = 1.24 * D;
    const double makito_bot = 0.50 * D;
    const double makito_top = 0.62 * D;
    const double tail = 0.5 * makito_top + 0.24 * D;
    const double chamfer = 0.28 * D;

    // 1. Perimeter *soseki* plinths (`stage = 0`) and *hashira* columns (`stage = 1`) with open-top *kashiranuki* crown slots.
    std::vector<PostRef> cols;
    for (int ix = 0; ix <= nx; ++ix) {
        for (int iy = 0; iy <= ny; ++iy) {
            if (ix > 0 && ix < nx && iy > 0 && iy < ny)
                continue;
            const double cx = ix * d.bay_x;
            const double cy = iy * d.bay_y;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_soseki_top, D, 0));

            MemberSpec col = make_straight_member(
                Point(cx, cy, z_soseki_top), Point(cx, cy, z_col_top), D, D, X, {}, "hashira", 1
            );
            if (iy == 0 || iy == ny) {
                col.subtractions.push_back(make_axis_box_cutter(
                    cx - 0.5 * D - 20.0,
                    cx + 0.5 * D + 20.0,
                    cy - 0.5 * w_kashira,
                    cy + 0.5 * w_kashira,
                    z_kashira_bot,
                    z_col_top + 20.0
                ));
            }
            if (ix == 0 || ix == nx) {
                col.subtractions.push_back(make_axis_box_cutter(
                    cx - 0.5 * w_kashira,
                    cx + 0.5 * w_kashira,
                    cy - 0.5 * D - 20.0,
                    cy + 0.5 * D + 20.0,
                    z_kashira_bot,
                    z_col_top + 20.0
                ));
            }
            const size_t idx_c = _members.size();
            _members.push_back(col);
            cols.push_back(PostRef{idx_c, cx, cy, D, D, z_soseki_top, z_kashira_bot});
        }
    }

    // 2. Penetrating *ashigatame-nuki* & *uchinori-nuki* wall tie-rails (`stages = 2..5`).
    const double nw = 0.25 * D;
    const double nh = 0.62 * D;
    const double n_tail = 0.72 * D;
    const double z_ashi_x = z_soseki_top + 360.0;
    const double z_ashi_y = z_ashi_x + nh + 24.0;
    const double z_uchi_x = std::min(z_kashira_bot - 2.0 * nh - 120.0, 2050.0);
    const double z_uchi_y = z_uchi_x + nh + 24.0;

    append_x_nuki(_members, cols, -n_tail, total_x + n_tail, 0.0, nw, nh, z_ashi_x, 2);
    append_x_nuki(_members, cols, -n_tail, total_x + n_tail, total_y, nw, nh, z_ashi_x, 2);
    append_y_nuki(_members, cols, 0.0, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);
    append_y_nuki(_members, cols, total_x, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);

    append_x_nuki(_members, cols, -n_tail, total_x + n_tail, 0.0, nw, nh, z_uchi_x, 4);
    append_x_nuki(_members, cols, -n_tail, total_x + n_tail, total_y, nw, nh, z_uchi_x, 4);
    append_y_nuki(_members, cols, 0.0, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 5);
    append_y_nuki(_members, cols, total_x, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 5);

    // 3. *Kashiranuki* head tie-beams (`stages = 6, 7`) with *kibana* noses + *Daiwa* architrave ring (`stages = 8, 9`).
    const std::array<double, 2> wall_ys = {0.0, total_y};
    const std::array<double, 2> wall_xs = {0.0, total_x};
    std::vector<size_t> kash_x_idx;
    std::vector<size_t> kash_y_idx;
    for (double wy : wall_ys) {
        const Point pa(-kibana_proj, wy, z_kashira_bot + 0.5 * h_kashira);
        const Point pb(total_x + kibana_proj, wy, z_kashira_bot + 0.5 * h_kashira);
        kash_x_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_kashira,
            h_kashira,
            Z,
            make_hijiki_tip_cuts(pa, pb, X, z_kashira_bot, h_kashira, 0.45 * D),
            "nuki",
            6
        ));
    }
    for (double wx : wall_xs) {
        const Point pa(wx, -kibana_proj, z_kashira_bot + 0.5 * h_kashira);
        const Point pb(wx, total_y + kibana_proj, z_kashira_bot + 0.5 * h_kashira);
        kash_y_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_kashira,
            h_kashira,
            Z,
            make_hijiki_tip_cuts(pa, pb, Y, z_kashira_bot, h_kashira, 0.45 * D),
            "nuki",
            7
        ));
    }
    for (size_t i = 0; i < kash_x_idx.size(); ++i) {
        for (size_t j = 0; j < kash_y_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[kash_x_idx[i]],
                wall_ys[i],
                w_kashira,
                z_kashira_bot,
                z_col_top,
                _members[kash_y_idx[j]],
                wall_xs[j],
                w_kashira,
                z_kashira_bot,
                z_col_top,
                0.5 * (z_kashira_bot + z_col_top),
                true
            );
        }
    }

    std::vector<size_t> daiwa_x_idx;
    std::vector<size_t> daiwa_y_idx;
    for (double wy : wall_ys) {
        const Point pa(-daiwa_proj, wy, z_col_top + 0.5 * h_daiwa);
        const Point pb(total_x + daiwa_proj, wy, z_col_top + 0.5 * h_daiwa);
        daiwa_x_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_daiwa,
            h_daiwa,
            Z,
            make_hijiki_tip_cuts(pa, pb, X, z_col_top, h_daiwa, 0.35 * D),
            "daiwa",
            8
        ));
    }
    for (double wx : wall_xs) {
        const Point pa(wx, -daiwa_proj, z_col_top + 0.5 * h_daiwa);
        const Point pb(wx, total_y + daiwa_proj, z_col_top + 0.5 * h_daiwa);
        daiwa_y_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_daiwa,
            h_daiwa,
            Z,
            make_hijiki_tip_cuts(pa, pb, Y, z_col_top, h_daiwa, 0.35 * D),
            "daiwa",
            9
        ));
    }
    for (size_t i = 0; i < daiwa_x_idx.size(); ++i) {
        for (size_t j = 0; j < daiwa_y_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[daiwa_x_idx[i]],
                wall_ys[i],
                w_daiwa,
                z_col_top,
                z_daiwa_top,
                _members[daiwa_y_idx[j]],
                wall_xs[j],
                w_daiwa,
                z_col_top,
                z_daiwa_top,
                0.5 * (z_col_top + z_daiwa_top),
                true
            );
        }
    }

    // 4. Outward-stepping *Tokyō / Kumimono* capitals along the *Daiwa* (`Wayō` column sets + `Zenshūyō` *tsume-gumi* sets).
    const int sub_x = nx * (1 + inter);
    const int sub_y = ny * (1 + inter);
    std::vector<double> xs(static_cast<size_t>(sub_x + 1), 0.0);
    std::vector<double> ys(static_cast<size_t>(sub_y + 1), 0.0);
    for (int i = 0; i <= sub_x; ++i)
        xs[static_cast<size_t>(i)] = total_x * static_cast<double>(i) / static_cast<double>(sub_x);
    for (int j = 0; j <= sub_y; ++j)
        ys[static_cast<size_t>(j)] = total_y * static_cast<double>(j) / static_cast<double>(sub_y);

    const double min_pitch = std::min(total_x / sub_x, total_y / sub_y);
    const double m_span = std::max(makito_top + 30.0, std::min(0.88 * s, 0.44 * min_pitch - tail));

    std::vector<Arm1D> prev_x_arms;
    std::vector<Arm1D> prev_y_arms;

    for (int r = 0; r < n_steps; ++r) {
        const int st_masu = 10 + 3 * r;
        const int st_x = 11 + 3 * r;
        const int st_y = 12 + 3 * r;
        const double z_m0 = z_daiwa_top + r * (h_masu + h_hijiki);
        const double z_m1 = z_m0 + h_masu;
        const double z_a0 = z_m1;
        const double z_a1 = z_a0 + h_hijiki;
        const double z_ac = 0.5 * (z_a0 + z_a1);

        std::vector<Arm1D> curr_x_arms;
        std::vector<Arm1D> curr_y_arms;

        auto emit_x_arm = [&](double y_line, double xa, double xb) {
            const Point pa(xa, y_line, z_ac);
            const Point pb(xb, y_line, z_ac);
            const size_t idx = _members.size();
            _members.push_back(make_straight_member(
                pa,
                pb,
                w_hijiki,
                h_hijiki,
                Z,
                make_hijiki_tip_cuts(pa, pb, X, z_a0, h_hijiki, chamfer),
                "hijiki",
                st_x
            ));
            curr_x_arms.push_back(Arm1D{y_line, xa, xb, idx});
        };

        auto emit_y_arm = [&](double x_line, double ya, double yb) {
            const Point pa(x_line, ya, z_ac);
            const Point pb(x_line, yb, z_ac);
            const size_t idx = _members.size();
            _members.push_back(make_straight_member(
                pa,
                pb,
                w_hijiki,
                h_hijiki,
                Z,
                make_hijiki_tip_cuts(pa, pb, Y, z_a0, h_hijiki, chamfer),
                "hijiki",
                st_y
            ));
            curr_y_arms.push_back(Arm1D{x_line, ya, yb, idx});
        };

        // Outward *ude-gi* cantilever arms from all West/East (`ys`) and South/North (`xs`) stations.
        const double in_reach = (r == 0) ? (m_span + tail) : tail;
        for (double y_st : ys) {
            emit_x_arm(y_st, -(r + 1) * s - tail, in_reach);
            emit_x_arm(y_st, total_x - in_reach, total_x + (r + 1) * s + tail);
        }
        for (double x_st : xs) {
            emit_y_arm(x_st, -(r + 1) * s - tail, in_reach);
            emit_y_arm(x_st, total_y - in_reach, total_y + (r + 1) * s + tail);
        }

        // Wall-parallel *mitsudo* / *yoko-hijiki* arms along the wall plane (`0`) and current outer bearing ring (`r * s`).
        for (int i = 1; i < sub_x; ++i) {
            emit_x_arm(0.0, xs[static_cast<size_t>(i)] - m_span - tail, xs[static_cast<size_t>(i)] + m_span + tail);
            emit_x_arm(total_y, xs[static_cast<size_t>(i)] - m_span - tail, xs[static_cast<size_t>(i)] + m_span + tail);
        }
        for (int j = 1; j < sub_y; ++j) {
            emit_y_arm(0.0, ys[static_cast<size_t>(j)] - m_span - tail, ys[static_cast<size_t>(j)] + m_span + tail);
            emit_y_arm(total_x, ys[static_cast<size_t>(j)] - m_span - tail, ys[static_cast<size_t>(j)] + m_span + tail);
        }
        if (r >= 1) {
            const std::array<double, 2> out_ys = {-r * s, total_y + r * s};
            for (double oy : out_ys) {
                emit_x_arm(oy, -(r + 1) * s - tail, m_span + tail);
                for (int i = 1; i < sub_x; ++i) {
                    emit_x_arm(oy, xs[static_cast<size_t>(i)] - m_span - tail, xs[static_cast<size_t>(i)] + m_span + tail);
                }
                emit_x_arm(oy, total_x - m_span - tail, total_x + (r + 1) * s + tail);
            }
            const std::array<double, 2> out_xs = {-r * s, total_x + r * s};
            for (double ox : out_xs) {
                emit_y_arm(ox, -(r + 1) * s - tail, m_span + tail);
                for (int j = 1; j < sub_y; ++j) {
                    emit_y_arm(ox, ys[static_cast<size_t>(j)] - m_span - tail, ys[static_cast<size_t>(j)] + m_span + tail);
                }
                emit_y_arm(ox, total_y - m_span - tail, total_y + (r + 1) * s + tail);
            }
        }

        // Cross-lap every intersecting X/Y *hijiki* arm (`sashi-hijiki`).
        for (const Arm1D& xa : curr_x_arms) {
            for (const Arm1D& ya : curr_y_arms) {
                if (ya.fixed > xa.a0 - 0.5 * w_hijiki && ya.fixed < xa.a1 + 0.5 * w_hijiki &&
                    xa.fixed > ya.a0 - 0.5 * w_hijiki && xa.fixed < ya.a1 + 0.5 * w_hijiki) {
                    add_xy_cross_lap(
                        _members[xa.member_idx],
                        xa.fixed,
                        w_hijiki,
                        z_a0,
                        z_a1,
                        _members[ya.member_idx],
                        ya.fixed,
                        w_hijiki,
                        z_a0,
                        z_a1,
                        z_ac,
                        true
                    );
                }
            }
        }

        // Bearing blocks: *Daito* on the *Daiwa* (`r == 0`) or *Makito* at every shared bearing node (`r >= 1`).
        if (r == 0) {
            for (int i = 0; i <= sub_x; ++i) {
                _blocks.push_back(make_masu_block(xs[static_cast<size_t>(i)], 0.0, z_m0, z_m1, daito_bot, daito_top, st_masu));
                _blocks.push_back(make_masu_block(xs[static_cast<size_t>(i)], total_y, z_m0, z_m1, daito_bot, daito_top, st_masu));
            }
            for (int j = 1; j < sub_y; ++j) {
                _blocks.push_back(make_masu_block(0.0, ys[static_cast<size_t>(j)], z_m0, z_m1, daito_bot, daito_top, st_masu));
                _blocks.push_back(make_masu_block(total_x, ys[static_cast<size_t>(j)], z_m0, z_m1, daito_bot, daito_top, st_masu));
            }
        } else {
            std::vector<double> cx_list;
            std::vector<double> cy_list;
            for (int i = 0; i <= sub_x; ++i) {
                const double x_st = xs[static_cast<size_t>(i)];
                push_unique_coord(cx_list, x_st, 20.0);
                if (i > 0 && i < sub_x) {
                    push_unique_coord(cx_list, x_st - m_span, 20.0);
                    push_unique_coord(cx_list, x_st + m_span, 20.0);
                }
            }
            for (int j = 0; j <= sub_y; ++j) {
                const double y_st = ys[static_cast<size_t>(j)];
                push_unique_coord(cy_list, y_st, 20.0);
                if (j > 0 && j < sub_y) {
                    push_unique_coord(cy_list, y_st - m_span, 20.0);
                    push_unique_coord(cy_list, y_st + m_span, 20.0);
                }
            }
            for (int k = 1; k <= r; ++k) {
                push_unique_coord(cx_list, -k * s, 20.0);
                push_unique_coord(cx_list, total_x + k * s, 20.0);
                push_unique_coord(cy_list, -k * s, 20.0);
                push_unique_coord(cy_list, total_y + k * s, 20.0);
            }
            for (double bx : cx_list) {
                for (double by : cy_list) {
                    if (covered_by_arms(bx, by, prev_x_arms, prev_y_arms, 0.45 * makito_bot) &&
                        covered_by_arms(bx, by, curr_x_arms, curr_y_arms, 0.45 * makito_top)) {
                        _blocks.push_back(make_masu_block(bx, by, z_m0, z_m1, makito_bot, makito_top, st_masu));
                    }
                }
            }
        }

        prev_x_arms = curr_x_arms;
        prev_y_arms = curr_y_arms;
    }

    // 5. Top *makito* cushions (including three-block *mitsudo* clusters along outer *yoko-hijiki*!) + double-ring *gawa-geta* & *marugeta* eaves girders.
    const double reach = n_steps * s;
    const int st_top_masu = 10 + 3 * n_steps;
    const int st_keta_x = 11 + 3 * n_steps;
    const int st_keta_y = 12 + 3 * n_steps;
    const double z_tm0 = z_daiwa_top + n_steps * (h_masu + h_hijiki);
    const double z_tm1 = z_tm0 + h_masu;
    const double keta_d = 0.68 * D;
    const double z_k0 = z_tm1;
    const double z_k1 = z_k0 + keta_d;
    const double z_kc = 0.5 * (z_k0 + z_k1);

    const std::array<double, 4> y_rings = {-reach, 0.0, total_y, total_y + reach};
    const std::array<double, 4> x_rings = {-reach, 0.0, total_x, total_x + reach};
    const double gx0 = -reach - d.corner_tail;
    const double gx1 = total_x + reach + d.corner_tail;
    const double gy0 = -reach - d.corner_tail;
    const double gy1 = total_y + reach + d.corner_tail;

    std::vector<Arm1D> keta_x_arms;
    std::vector<Arm1D> keta_y_arms;
    for (double yl : y_rings) {
        const Point pa(gx0, yl, z_kc);
        const Point pb(gx1, yl, z_kc);
        const size_t idx = _members.size();
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_hijiki,
            keta_d,
            Z,
            make_hijiki_tip_cuts(pa, pb, X, z_k0, keta_d, chamfer),
            "keta",
            st_keta_x
        ));
        keta_x_arms.push_back(Arm1D{yl, gx0, gx1, idx});
    }
    for (double xl : x_rings) {
        const Point pa(xl, gy0, z_kc);
        const Point pb(xl, gy1, z_kc);
        const size_t idx = _members.size();
        _members.push_back(make_straight_member(
            pa,
            pb,
            w_hijiki,
            keta_d,
            Z,
            make_hijiki_tip_cuts(pa, pb, Y, z_k0, keta_d, chamfer),
            "keta",
            st_keta_y
        ));
        keta_y_arms.push_back(Arm1D{xl, gy0, gy1, idx});
    }
    for (const Arm1D& xa : keta_x_arms) {
        for (const Arm1D& ya : keta_y_arms) {
            add_xy_cross_lap(
                _members[xa.member_idx],
                xa.fixed,
                w_hijiki,
                z_k0,
                z_k1,
                _members[ya.member_idx],
                ya.fixed,
                w_hijiki,
                z_k0,
                z_k1,
                z_kc,
                true
            );
        }
    }

    std::vector<double> top_cx;
    std::vector<double> top_cy;
    for (double v : x_rings)
        push_unique_coord(top_cx, v, 25.0);
    for (double v : y_rings)
        push_unique_coord(top_cy, v, 25.0);
    for (int i = 0; i <= sub_x; ++i) {
        const double x_st = xs[static_cast<size_t>(i)];
        push_unique_coord(top_cx, x_st, 25.0);
        if (i > 0 && i < sub_x) {
            push_unique_coord(top_cx, x_st - m_span, 25.0);
            push_unique_coord(top_cx, x_st + m_span, 25.0);
        }
    }
    for (int j = 0; j <= sub_y; ++j) {
        const double y_st = ys[static_cast<size_t>(j)];
        push_unique_coord(top_cy, y_st, 25.0);
        if (j > 0 && j < sub_y) {
            push_unique_coord(top_cy, y_st - m_span, 25.0);
            push_unique_coord(top_cy, y_st + m_span, 25.0);
        }
    }
    for (double bx : top_cx) {
        for (double by : top_cy) {
            if (covered_by_arms(bx, by, prev_x_arms, prev_y_arms, 0.45 * makito_bot) &&
                covered_by_arms(bx, by, keta_x_arms, keta_y_arms, 0.45 * makito_top)) {
                _blocks.push_back(make_masu_block(bx, by, z_tm0, z_tm1, makito_bot, makito_top, st_top_masu));
            }
        }
    }

    shift_x(-gx0 + offset_x);
    draw();
}

FrameGuide::FrameGuide(const IgetaCrossedFrame& d, double offset_x)
    : WoodSession("igeta_crossed_frame") {

    const int nx = std::max(1, d.bays_x);
    const int ny = std::max(1, d.bays_y);
    const int n_levels = std::clamp(d.levels, 1, 4);
    const double lambda = std::clamp(d.lap_ratio, 0.20, 1.0);
    const double total_x = nx * d.bay_x;
    const double total_y = ny * d.bay_y;
    const double z_soseki_top = 140.0;

    const double bx0 = -d.cantilever;
    const double bx1 = total_x + d.cantilever;
    const double by0 = -d.cantilever;
    const double by1 = total_y + d.cantilever;

    if (d.paired_beams) {
        // Mode B: Twin-cheek *hasami-bari* (`挟み梁`) multi-level `井` spatial lattice around continuous *hashira* columns.
        const double col_w = d.column_size;
        const double bw = d.beam_width;
        const double bd = d.beam_depth;
        const double off = 0.5 * col_w + 0.5 * bw;
        const double bolster_w = 0.34 * col_w;
        const double bolster_h = 0.62 * col_w;
        const double bolster_half = 0.5 * col_w + bw + 75.0;

        const double z_top_level_bot = d.height;
        const double level_step =
            n_levels > 1 ? std::max(bd + bolster_h + 450.0, (d.height - z_soseki_top - 950.0) / n_levels) : 0.0;
        const double z_first_bot = z_top_level_bot - (n_levels - 1) * level_step;
        const double z_col_top = z_top_level_bot + (2.0 - lambda) * bd + 180.0;

        std::vector<PostRef> cols;
        for (int ix = 0; ix <= nx; ++ix) {
            for (int iy = 0; iy <= ny; ++iy) {
                if (d.perimeter_columns_only && ix > 0 && ix < nx && iy > 0 && iy < ny)
                    continue;
                const double cx = ix * d.bay_x;
                const double cy = iy * d.bay_y;
                _blocks.push_back(make_soseki_plinth(cx, cy, z_soseki_top, col_w, 0));
                const size_t idx_c = _members.size();
                _members.push_back(make_straight_member(
                    Point(cx, cy, z_soseki_top), Point(cx, cy, z_col_top), col_w, col_w, X, {}, "hashira", 1
                ));
                cols.push_back(PostRef{idx_c, cx, cy, col_w, col_w, z_soseki_top, z_col_top});
            }
        }

        // Lower *ashigatame-nuki* foot tie-rails (`stages = 2, 3`).
        const double nw = 0.28 * col_w;
        const double nh = 0.65 * col_w;
        const double n_tail = 0.85 * col_w;
        const double z_ashi_x = z_soseki_top + 300.0;
        const double z_ashi_y = z_ashi_x + nh + 22.0;
        for (int iy = 0; iy <= ny; ++iy)
            append_x_nuki(_members, cols, -n_tail, total_x + n_tail, iy * d.bay_y, nw, nh, z_ashi_x, 2);
        for (int ix = 0; ix <= nx; ++ix)
            append_y_nuki(_members, cols, ix * d.bay_x, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);

        for (int lv = 0; lv < n_levels; ++lv) {
            const int st_bol = 4 + 3 * lv;
            const int st_x = 5 + 3 * lv;
            const int st_y = 6 + 3 * lv;
            const double zx0 = z_first_bot + lv * level_step;
            const double zx1 = zx0 + bd;
            const double zy0 = zx0 + (1.0 - lambda) * bd;
            const double zy1 = zy0 + bd;
            const double z_lap = zx0 + (1.0 - 0.5 * lambda) * bd;

            // Short *ukegi* bolster keys piercing each column along Y directly beneath the twin X-beams (`stage = st_bol`).
            for (const PostRef& pr : cols) {
                const double z_b0 = zx0 - bolster_h;
                _members[pr.member_idx].subtractions.push_back(make_axis_box_cutter(
                    pr.cx - 0.5 * bolster_w,
                    pr.cx + 0.5 * bolster_w,
                    pr.cy - 0.5 * col_w - 20.0,
                    pr.cy + 0.5 * col_w + 20.0,
                    z_b0,
                    zx0
                ));
                const Point pa(pr.cx, pr.cy - bolster_half, z_b0 + 0.5 * bolster_h);
                const Point pb(pr.cx, pr.cy + bolster_half, z_b0 + 0.5 * bolster_h);
                MemberSpec bol = make_straight_member(
                    pa,
                    pb,
                    bolster_w,
                    bolster_h,
                    Z,
                    make_hijiki_tip_cuts(pa, pb, Y, z_b0, bolster_h, 0.32 * col_w),
                    "hijiki",
                    st_bol
                );
                bol.ways = {Y, -Y};
                _members.push_back(bol);
            }

            std::vector<double> y_lines;
            std::vector<size_t> x_idx;
            for (int iy = 0; iy <= ny; ++iy) {
                const double yc = iy * d.bay_y;
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    const double yl = yc + sgn * off;
                    y_lines.push_back(yl);
                    x_idx.push_back(_members.size());
                    _members.push_back(make_straight_member(
                        Point(bx0, yl, 0.5 * (zx0 + zx1)),
                        Point(bx1, yl, 0.5 * (zx0 + zx1)),
                        bw,
                        bd,
                        Z,
                        {},
                        "igeta_beam",
                        st_x
                    ));
                }
            }

            std::vector<double> x_lines;
            std::vector<size_t> y_idx;
            for (int ix = 0; ix <= nx; ++ix) {
                const double xc = ix * d.bay_x;
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    const double xl = xc + sgn * off;
                    x_lines.push_back(xl);
                    y_idx.push_back(_members.size());
                    _members.push_back(make_straight_member(
                        Point(xl, by0, 0.5 * (zy0 + zy1)),
                        Point(xl, by1, 0.5 * (zy0 + zy1)),
                        bw,
                        bd,
                        Z,
                        {},
                        "igeta_beam",
                        st_y
                    ));
                }
            }

            for (size_t i = 0; i < x_idx.size(); ++i) {
                for (size_t j = 0; j < y_idx.size(); ++j) {
                    add_xy_cross_lap(
                        _members[x_idx[i]],
                        y_lines[i],
                        bw,
                        zx0,
                        zx1,
                        _members[y_idx[j]],
                        x_lines[j],
                        bw,
                        zy0,
                        zy1,
                        z_lap,
                        true
                    );
                }
            }
        }
    } else {
        // Mode A: Castle-jointed (*igeta-shikuchi* 井桁仕口) coffered `#` grillage on *soseki* stone plinths.
        const int sub = std::max(1, d.subdivisions);
        const bool castle_crown = (n_levels == 1) && (d.column_size >= d.beam_width + 50.0);
        const double z_zy1 = d.height + (2.0 - lambda) * d.beam_depth;
        const double z_col_top = castle_crown ? z_zy1 : d.height;

        std::vector<PostRef> cols;
        for (int ix = 0; ix <= nx; ++ix) {
            for (int iy = 0; iy <= ny; ++iy) {
                if (d.perimeter_columns_only && ix > 0 && ix < nx && iy > 0 && iy < ny)
                    continue;
                const double cx = ix * d.bay_x;
                const double cy = iy * d.bay_y;
                _blocks.push_back(make_soseki_plinth(cx, cy, z_soseki_top, d.column_size, 0));

                MemberSpec col = make_straight_member(
                    Point(cx, cy, z_soseki_top),
                    Point(cx, cy, z_col_top),
                    d.column_size,
                    d.column_size,
                    X,
                    {},
                    "hashira",
                    1
                );
                if (castle_crown) {
                    // Four-pronged cruciform *igeta-shikuchi* castle joint (Bauer & Pauli pp. 716-717).
                    col.subtractions.push_back(make_axis_box_cutter(
                        cx - 0.5 * d.column_size - 20.0,
                        cx + 0.5 * d.column_size + 20.0,
                        cy - 0.5 * d.beam_width,
                        cy + 0.5 * d.beam_width,
                        d.height,
                        z_col_top + 20.0
                    ));
                    col.subtractions.push_back(make_axis_box_cutter(
                        cx - 0.5 * d.beam_width,
                        cx + 0.5 * d.beam_width,
                        cy - 0.5 * d.column_size - 20.0,
                        cy + 0.5 * d.column_size + 20.0,
                        d.height + (1.0 - lambda) * d.beam_depth,
                        z_col_top + 20.0
                    ));
                }
                const size_t idx_c = _members.size();
                _members.push_back(col);
                cols.push_back(PostRef{idx_c, cx, cy, d.column_size, d.column_size, z_soseki_top, d.height});
            }
        }

        // Penetrating *ashigatame-nuki* foot ties (`stages = 2, 3`).
        const double nw = 0.26 * d.column_size;
        const double nh = 0.64 * d.column_size;
        const double n_tail = 0.80 * d.column_size;
        const double z_ashi_x = z_soseki_top + 340.0;
        const double z_ashi_y = z_ashi_x + nh + 24.0;
        if (d.perimeter_columns_only) {
            append_x_nuki(_members, cols, -n_tail, total_x + n_tail, 0.0, nw, nh, z_ashi_x, 2);
            append_x_nuki(_members, cols, -n_tail, total_x + n_tail, total_y, nw, nh, z_ashi_x, 2);
            append_y_nuki(_members, cols, 0.0, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);
            append_y_nuki(_members, cols, total_x, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);
        } else {
            for (int iy = 0; iy <= ny; ++iy)
                append_x_nuki(_members, cols, -n_tail, total_x + n_tail, iy * d.bay_y, nw, nh, z_ashi_x, 2);
            for (int ix = 0; ix <= nx; ++ix)
                append_y_nuki(_members, cols, ix * d.bay_x, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 3);
        }

        const int gx_count = nx * sub;
        const int gy_count = ny * sub;
        std::vector<double> xs(static_cast<size_t>(gx_count + 1), 0.0);
        std::vector<double> ys(static_cast<size_t>(gy_count + 1), 0.0);
        for (int i = 0; i <= gx_count; ++i)
            xs[static_cast<size_t>(i)] = total_x * static_cast<double>(i) / static_cast<double>(gx_count);
        for (int j = 0; j <= gy_count; ++j)
            ys[static_cast<size_t>(j)] = total_y * static_cast<double>(j) / static_cast<double>(gy_count);

        const int total_layers = 2 * n_levels;
        const double eff_lambda = total_layers > 2 ? std::min(lambda, 0.42) : lambda;
        std::vector<std::vector<size_t>> layer_members(static_cast<size_t>(total_layers));
        for (int lv = 0; lv < total_layers; ++lv) {
            const double z0 = d.height + lv * (1.0 - eff_lambda) * d.beam_depth;
            const double zc = z0 + 0.5 * d.beam_depth;
            const bool along_x = (lv % 2) == 0;
            const int stage = 4 + lv;

            if (along_x) {
                for (double y : ys) {
                    layer_members[static_cast<size_t>(lv)].push_back(_members.size());
                    _members.push_back(make_straight_member(
                        Point(bx0, y, zc), Point(bx1, y, zc), d.beam_width, d.beam_depth, Z, {}, "igeta_beam", stage
                    ));
                }
            } else {
                for (double x : xs) {
                    layer_members[static_cast<size_t>(lv)].push_back(_members.size());
                    _members.push_back(make_straight_member(
                        Point(x, by0, zc), Point(x, by1, zc), d.beam_width, d.beam_depth, Z, {}, "igeta_beam", stage
                    ));
                }
            }
        }

        for (int lv = 0; lv + 1 < total_layers; ++lv) {
            const double z_low0 = d.height + lv * (1.0 - eff_lambda) * d.beam_depth;
            const double z_low1 = z_low0 + d.beam_depth;
            const double z_up0 = d.height + (lv + 1) * (1.0 - eff_lambda) * d.beam_depth;
            const double z_up1 = z_up0 + d.beam_depth;
            const double z_lap = z_low0 + (1.0 - 0.5 * eff_lambda) * d.beam_depth;
            const bool lower_is_x = (lv % 2) == 0;

            if (lower_is_x) {
                for (size_t iy = 0; iy < ys.size(); ++iy) {
                    for (size_t ix = 0; ix < xs.size(); ++ix) {
                        add_xy_cross_lap(
                            _members[layer_members[static_cast<size_t>(lv)][iy]],
                            ys[iy],
                            d.beam_width,
                            z_low0,
                            z_low1,
                            _members[layer_members[static_cast<size_t>(lv + 1)][ix]],
                            xs[ix],
                            d.beam_width,
                            z_up0,
                            z_up1,
                            z_lap,
                            true
                        );
                    }
                }
            } else {
                for (size_t ix = 0; ix < xs.size(); ++ix) {
                    for (size_t iy = 0; iy < ys.size(); ++iy) {
                        add_xy_cross_lap(
                            _members[layer_members[static_cast<size_t>(lv + 1)][iy]],
                            ys[iy],
                            d.beam_width,
                            z_up0,
                            z_up1,
                            _members[layer_members[static_cast<size_t>(lv)][ix]],
                            xs[ix],
                            d.beam_width,
                            z_low0,
                            z_low1,
                            z_lap,
                            false
                        );
                    }
                }
            }
        }
    }

    shift_x(-bx0 + offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 6: European & Alpine Historic Roof & Barn Frames (Hewett; Kolb B10)
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// Inclined or horizontal bar in vertical plane `y = yc` from `pa` to `pb` (`width_y` along Y, `depth_xz` in XZ), trimmed by `cuts`.
MemberSpec make_trimmed_bar_xz(
    const Point& pa,
    const Point& pb,
    double width_y,
    double depth_xz,
    const std::vector<Plane>& cuts,
    const std::string& family,
    int stage,
    const std::vector<Vector>& ways = {}
) {
    const Vector u = (pb - pa).normalized();
    Vector n_xz(-u[2], 0.0, u[0]);
    if (n_xz.dot(n_xz) < 1e-12)
        n_xz = X;
    else
        n_xz = n_xz.normalized();
    if (n_xz[2] < 0.0)
        n_xz = -n_xz;
    const double ext = 1.4 * depth_xz + 90.0;
    MemberSpec m = make_straight_member(
        pa - u * ext, pb + u * ext, width_y, depth_xz, n_xz, cuts, family, stage
    );
    m.ways = ways;
    return m;
}

/// Inclined or horizontal bar in vertical plane `x = xc` from `pa` to `pb` (`width_x` along X, `depth_yz` in YZ), trimmed by `cuts`.
MemberSpec make_trimmed_bar_yz(
    const Point& pa,
    const Point& pb,
    double width_x,
    double depth_yz,
    const std::vector<Plane>& cuts,
    const std::string& family,
    int stage,
    const std::vector<Vector>& ways = {}
) {
    const Vector u = (pb - pa).normalized();
    Vector n_yz(0.0, -u[2], u[1]);
    if (n_yz.dot(n_yz) < 1e-12)
        n_yz = Y;
    else
        n_yz = n_yz.normalized();
    if (n_yz[2] < 0.0)
        n_yz = -n_yz;
    const double ext = 1.4 * depth_yz + 90.0;
    MemberSpec m = make_straight_member(
        pa - u * ext, pb + u * ext, width_x, depth_yz, n_yz, cuts, family, stage
    );
    m.ways = ways;
    return m;
}

/// Curved Gothic arch-brace bracket in XZ (`y = yc`) bearing vertically against `x = x_post_face` and horizontally under `z = z_beam_soffit`.
MemberSpec make_arch_bracket_xz(
    double x_post_face,
    double sgn_inward,
    double reach_x,
    double drop_z,
    double yc,
    double width_y,
    double z_beam_soffit,
    int stage
) {
    const int n_seg = 5;
    std::vector<Polyline> secs;
    secs.reserve(static_cast<size_t>(n_seg + 1));
    for (int i = 0; i <= n_seg; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n_seg);
        const double s = sgn_inward > 0.0 ? t : (1.0 - t);
        const double xk = x_post_face + sgn_inward * reach_x * s;
        // Quarter-elliptic Gothic intrados tangent to post at `s = 0` and rising to a crisp nib `110 mm` thick at `s = 1`.
        const double rise_frac = std::sqrt(std::max(0.0, 1.0 - (1.0 - s) * (1.0 - s)));
        const double z_bot = (z_beam_soffit - drop_z) + (drop_z - 110.0) * rise_frac;
        secs.push_back(rafter_section_xz(xk, yc, width_y, z_bot, z_beam_soffit));
    }
    MemberSpec m = make_variable_member(secs, {}, "brace", stage);
    m.ways = {Vector(-sgn_inward, 0.0, 0.0), Vector(0.0, 0.0, -1.0)};
    return m;
}

/// Appends paired longitudinal 45-degree *Kopfbänder* knee braces in YZ between posts along `x = xc` beneath `z_plate_bot`.
void append_longitudinal_knee_braces(
    std::vector<MemberSpec>& members,
    double xc,
    int n_bents,
    double bay_spacing,
    double post_wy,
    double brace_w,
    double brace_d,
    double z_plate_bot,
    double drop,
    int stage
) {
    const Plane keep_below_plate = Plane::from_point_normal(Point(xc, 0.0, z_plate_bot), -Z);
    for (int b = 0; b + 1 < n_bents; ++b) {
        const double y_left_face = b * bay_spacing + 0.5 * post_wy;
        const double y_right_face = (b + 1) * bay_spacing - 0.5 * post_wy;
        if (y_right_face - y_left_face < 2.2 * drop + 200.0)
            continue;

        const Plane keep_after_left = Plane::from_point_normal(Point(xc, y_left_face, 0.0), Y);
        members.push_back(make_trimmed_bar_yz(
            Point(xc, y_left_face, z_plate_bot - drop),
            Point(xc, y_left_face + drop, z_plate_bot),
            brace_w,
            brace_d,
            {keep_after_left, keep_below_plate},
            "brace",
            stage,
            {-Y, -Z}
        ));

        const Plane keep_before_right = Plane::from_point_normal(Point(xc, y_right_face, 0.0), -Y);
        members.push_back(make_trimmed_bar_yz(
            Point(xc, y_right_face - drop, z_plate_bot),
            Point(xc, y_right_face, z_plate_bot - drop),
            brace_w,
            brace_d,
            {keep_before_right, keep_below_plate},
            "brace",
            stage,
            {Y, -Z}
        ));
    }
}

} // namespace

FrameGuide::FrameGuide(const HammerbeamFrame& d, double offset_x)
    : WoodSession("hammerbeam_hall_frame") {

    const int n_bents = std::max(2, d.bents);
    const double p = std::max(0.45, d.roof_pitch);
    const double x_mid = 0.5 * d.span;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_plinth_top = 160.0;
    const double pw = d.post_size;
    const double bw = 0.84 * pw;
    const double z_hb_bot = d.wall_height;
    const double z_hb_top = z_hb_bot + d.beam_depth;

    // Purlin depth separates the principal hammerbeam bents from the continuous common-rafter roof plane.
    const double pur_d = 175.0;
    const double z_prin_eaves = z_hb_top + 110.0;
    const double z_prin_apex = z_prin_eaves + p * x_mid;
    const double z_raf_eaves = z_prin_eaves + pur_d * std::sqrt(1.0 + p * p);
    const double z_raf_apex = z_raf_eaves + p * x_mid;

    const Plane below_prin_l = plane_keep_below_xz(x_mid, z_prin_apex, p);
    const Plane below_prin_r = plane_keep_below_xz(x_mid, z_prin_apex, -p);
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_raf_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_raf_apex, -p);

    const double hp_w = 0.78 * pw;
    const double x_hb_in = std::min(0.36 * d.span, std::max(1400.0, d.hammer_projection));
    const double x_hp_l = x_hb_in - 0.5 * hp_w - 130.0;
    const double x_hp_r = d.span - x_hp_l;
    const double z_hp_prin = z_prin_eaves + p * (x_hp_l + 0.5 * hp_w);
    const double prin_d = 210.0;
    const double prin_dz = prin_d * std::sqrt(1.0 + p * p);
    const double z_collar_top = z_hp_prin - prin_dz + 40.0;
    const double z_collar_bot = z_collar_top - 0.88 * d.beam_depth;

    // 1. Stone corbel plinths (`stage = 0`) and heavy wall posts (`stage = 1`).
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_plinth_top, pw, 0));
        _blocks.push_back(make_soseki_plinth(d.span, yc, z_plinth_top, pw, 0));
        _members.push_back(make_straight_member(
            Point(0.0, yc, z_plinth_top), Point(0.0, yc, z_hb_bot), pw, pw, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(d.span, yc, z_plinth_top), Point(d.span, yc, z_hb_bot), pw, pw, X, {}, "column", 1
        ));
    }

    // Longitudinal wall plates trimmed between bents (`stage = 2`) + longitudinal knee braces (`stage = 1`).
    const double z_girt = z_hb_bot - 220.0;
    append_longitudinal_knee_braces(_members, 0.0, n_bents, d.bay_spacing, pw, 0.58 * pw, 0.65 * pw, z_girt - 110.0, 680.0, 1);
    append_longitudinal_knee_braces(_members, d.span, n_bents, d.bay_spacing, pw, 0.58 * pw, 0.65 * pw, z_girt - 110.0, 680.0, 1);
    for (int b = 0; b + 1 < n_bents; ++b) {
        const double ya = b * d.bay_spacing + 0.5 * pw;
        const double yb = (b + 1) * d.bay_spacing - 0.5 * pw;
        _members.push_back(make_straight_member(
            Point(0.0, ya, z_girt), Point(0.0, yb, z_girt), 0.72 * pw, 220.0, Z, {}, "keta", 2
        ));
        _members.push_back(make_straight_member(
            Point(d.span, ya, z_girt), Point(d.span, yb, z_girt), 0.72 * pw, 220.0, Z, {}, "keta", 2
        ));
    }

    // 2. Curved Gothic lower hammer-braces (`stage = 2`), projecting hammerbeams (`stage = 3`),
    //    vertical hammer-posts (`stage = 4`), upper collar arch-braces (`stage = 5`), collar beam (`stage = 6`),
    //    crown post & principal rafters (`stage = 7`).
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        const double low_reach = x_hb_in - 0.5 * pw - 90.0;
        _members.push_back(make_arch_bracket_xz(0.5 * pw, 1.0, low_reach, 1380.0, yc, 0.70 * pw, z_hb_bot, 2));
        _members.push_back(make_arch_bracket_xz(d.span - 0.5 * pw, -1.0, low_reach, 1380.0, yc, 0.70 * pw, z_hb_bot, 2));

        _members.push_back(make_straight_member(
            Point(-0.5 * pw, yc, 0.5 * (z_hb_bot + z_hb_top)),
            Point(x_hb_in, yc, 0.5 * (z_hb_bot + z_hb_top)),
            bw,
            d.beam_depth,
            Z,
            {below_prin_l},
            "beam",
            3
        ));
        _members.push_back(make_straight_member(
            Point(d.span - x_hb_in, yc, 0.5 * (z_hb_bot + z_hb_top)),
            Point(d.span + 0.5 * pw, yc, 0.5 * (z_hb_bot + z_hb_top)),
            bw,
            d.beam_depth,
            Z,
            {below_prin_r},
            "beam",
            3
        ));

        _members.push_back(make_straight_member(
            Point(x_hp_l, yc, z_hb_top), Point(x_hp_l, yc, z_collar_bot), hp_w, hp_w, X, {}, "post", 4
        ));
        _members.push_back(make_straight_member(
            Point(x_hp_r, yc, z_hb_top), Point(x_hp_r, yc, z_collar_bot), hp_w, hp_w, X, {}, "post", 4
        ));

        const double up_clear = (x_hp_r - 0.5 * hp_w) - (x_hp_l + 0.5 * hp_w);
        const double up_reach = 0.5 * up_clear - 35.0;
        const double up_drop = std::min(1050.0, (z_collar_bot - z_hb_top) - 120.0);
        if (up_reach > 350.0 && up_drop > 260.0) {
            _members.push_back(make_arch_bracket_xz(
                x_hp_l + 0.5 * hp_w, 1.0, up_reach, up_drop, yc, 0.66 * pw, z_collar_bot, 5
            ));
            _members.push_back(make_arch_bracket_xz(
                x_hp_r - 0.5 * hp_w, -1.0, up_reach, up_drop, yc, 0.66 * pw, z_collar_bot, 5
            ));
        }

        const Plane below_prin_soffit_l = plane_keep_below_xz(x_mid, z_prin_apex - prin_dz, p);
        const Plane below_prin_soffit_r = plane_keep_below_xz(x_mid, z_prin_apex - prin_dz, -p);
        _members.push_back(make_straight_member(
            Point(x_hp_l - 0.5 * hp_w, yc, 0.5 * (z_collar_bot + z_collar_top)),
            Point(x_hp_r + 0.5 * hp_w, yc, 0.5 * (z_collar_bot + z_collar_top)),
            bw,
            z_collar_top - z_collar_bot,
            Z,
            {below_prin_soffit_l, below_prin_soffit_r},
            "collar",
            6
        ));

        // Short central crown post above the collar beam.
        const double z_crown_top = (z_prin_apex - prin_dz) - 20.0;
        if (z_crown_top > z_collar_top + 160.0) {
            _members.push_back(make_straight_member(
                Point(x_mid, yc, z_collar_top),
                Point(x_mid, yc, z_crown_top + 120.0),
                0.68 * pw,
                0.68 * pw,
                X,
                {below_prin_soffit_l, below_prin_soffit_r},
                "post",
                7
            ));
        }

        // Principal rafters resting on the outer hammerbeam heels and meeting at the ridge.
        const Plane above_hb_top = Plane::from_point_normal(Point(0.0, yc, z_hb_top), Z);
        const Plane keep_left_half = Plane::from_point_normal(Point(x_mid, yc, 0.0), -X);
        const Plane keep_right_half = Plane::from_point_normal(Point(x_mid, yc, 0.0), X);
        const Vector u_l = Vector(1.0, 0.0, p).normalized();
        const Vector n_l = Vector(-p, 0.0, 1.0).normalized();
        const Point apex_p(x_mid, yc, z_prin_apex);
        const double run_prin = (x_mid + 0.5 * pw + 200.0) / u_l[0];
        _members.push_back(make_straight_member(
            apex_p - u_l * run_prin - n_l * (0.5 * prin_d),
            apex_p + u_l * 160.0 - n_l * (0.5 * prin_d),
            0.78 * pw,
            prin_d,
            n_l,
            {above_hb_top, keep_left_half},
            "rafter",
            7
        ));
        const Vector u_r = Vector(1.0, 0.0, -p).normalized();
        const Vector n_r = Vector(p, 0.0, 1.0).normalized();
        _members.push_back(make_straight_member(
            apex_p - u_r * 160.0 - n_r * (0.5 * prin_d),
            apex_p + u_r * run_prin - n_r * (0.5 * prin_d),
            0.78 * pw,
            prin_d,
            n_r,
            {keep_right_half, above_hb_top},
            "rafter",
            7
        ));
    }

    // 3. Longitudinal purlins seated on the principal rafters (`stage = 8`) + common rafters (`stage = 9`).
    const Plane above_prin_l = plane_keep_above_xz(x_mid, z_prin_apex, p);
    const Plane above_prin_r = plane_keep_above_xz(x_mid, z_prin_apex, -p);
    const std::array<double, 3> pur_fracs = {0.04, 0.36, 0.68};
    for (double f : pur_fracs) {
        const double xl = x_mid * f;
        const double xr = d.span - xl;
        const double zb_l = z_prin_eaves + p * xl - 90.0;
        const double zt_l = z_raf_eaves + p * xl + 90.0;
        _members.push_back(make_wedged_purlin(
            xl, y0, y1, 155.0, zb_l, zt_l, {above_prin_l, below_raf_l}, "purlin", 8
        ));
        _members.push_back(make_wedged_purlin(
            xr, y0, y1, 155.0, zb_l, zt_l, {above_prin_r, below_raf_r}, "purlin", 8
        ));
    }
    _members.push_back(make_wedged_purlin(
        x_mid,
        y0,
        y1,
        170.0,
        z_prin_apex - 110.0,
        z_raf_apex + 60.0,
        {above_prin_l, above_prin_r, below_raf_l, below_raf_r},
        "purlin",
        8
    ));

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.span + d.eaves_overhang;
    const double span_y = y1 - y0 - d.rafter_width;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * d.rafter_width) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, d.rafter_width, d.rafter_depth, x_mid, z_raf_apex, p, "rafter", 9
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, d.rafter_width, d.rafter_depth, x_mid, z_raf_apex, -p, "rafter", 9
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const CruckFrame& d, double offset_x)
    : WoodSession("cruck_blade_barn") {

    const int n_bents = std::max(2, d.bents);
    const double x_mid = 0.5 * d.span;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_pad_top = 150.0;
    const double p = (d.ridge_height - d.wall_height) / x_mid;
    const Plane below_raf_l = plane_keep_below_xz(x_mid, d.ridge_height, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, d.ridge_height, -p);

    const double pur_h = 165.0;
    const double dz_pur = pur_h * std::sqrt(1.0 + p * p);
    const double z_back_0 = d.wall_height - dz_pur;
    const Plane above_cruck_l = plane_keep_above_xz(0.0, z_back_0, p);
    const Plane above_cruck_r = plane_keep_above_xz(d.span, z_back_0, -p);

    const double z_cruck_apex = d.ridge_height - dz_pur - 180.0;
    const double x_foot_l = 0.5 * (d.span - d.cruck_foot_span);
    const double x_foot_r = d.span - x_foot_l;

    // 6-station curved oak cruck profile `[z_k, x_outer_k, x_inner_k]`: lower shin curves outward to the knee (`k = 2`),
    // and upper flank (`k = 2..5`) aligns its outer back along `z_back_0 + p * x` to carry back-purlins flush!
    const double z_knee = z_back_0 + p * std::max(380.0, x_foot_l - 340.0);
    const double z_mid_flank = 0.5 * (z_knee + d.collar_height);
    const std::array<double, 6> cz = {
        z_pad_top,
        0.52 * z_knee,
        z_knee,
        z_mid_flank,
        d.collar_height,
        z_cruck_apex,
    };
    const std::array<double, 6> depths = {
        d.blade_tip_depth,
        0.82 * d.blade_knee_depth,
        d.blade_knee_depth,
        0.84 * d.blade_knee_depth,
        0.68 * d.blade_knee_depth,
        d.blade_tip_depth,
    };
    std::array<double, 6> cx_out = {};
    std::array<double, 6> cx_in = {};
    for (size_t k = 0; k < 6; ++k) {
        if (k == 0) {
            cx_out[k] = x_foot_l - 0.5 * d.blade_tip_depth;
        } else if (k == 1) {
            const double x_k2 = (z_knee - z_back_0) / p;
            cx_out[k] = 0.45 * (x_foot_l - 0.5 * d.blade_tip_depth) + 0.55 * x_k2 - 60.0;
        } else {
            cx_out[k] = (cz[k] - z_back_0) / p;
        }
        cx_in[k] = std::min(x_mid - 15.0, cx_out[k] + depths[k]);
    }

    const double aisle_pw = 195.0;
    const double spur_h = 190.0;
    const double z_spur_top = d.wall_height - pur_h;
    const double z_spur_bot = z_spur_top - spur_h;

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_pad_top, aisle_pw, 0));
        _blocks.push_back(make_soseki_plinth(x_foot_l, yc, z_pad_top, d.blade_width, 0));
        _blocks.push_back(make_soseki_plinth(x_foot_r, yc, z_pad_top, d.blade_width, 0));
        _blocks.push_back(make_soseki_plinth(d.span, yc, z_pad_top, aisle_pw, 0));

        // Low outer aisle wall posts (`stage = 1`).
        _members.push_back(make_straight_member(
            Point(0.0, yc, z_pad_top), Point(0.0, yc, z_spur_bot), aisle_pw, aisle_pw, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(d.span, yc, z_pad_top), Point(d.span, yc, z_spur_bot), aisle_pw, aisle_pw, X, {}, "column", 1
        ));

        // Left & right full-height curved oak cruck blades (`stage = 1`).
        std::vector<Polyline> secs_l;
        std::vector<Polyline> secs_r;
        for (size_t k = 0; k < 6; ++k) {
            secs_l.push_back(leg_section_xz(cx_out[k], cx_in[k], yc, d.blade_width, cz[k]));
            secs_r.push_back(leg_section_xz(d.span - cx_in[k], d.span - cx_out[k], yc, d.blade_width, cz[k]));
        }
        _members.push_back(make_variable_member(secs_l, {}, "cruck", 1));
        _members.push_back(make_variable_member(secs_r, {}, "cruck", 1));

        // Horizontal *spur ties* (`stage = 2`) linking outer aisle walls to the cruck knees (clasping front/back cheeks!).
        const double spur_w = 85.0;
        const double off_y = 0.5 * d.blade_width + 0.5 * spur_w;
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            _members.push_back(make_straight_member(
                Point(-0.5 * aisle_pw, yc + sgn * off_y, 0.5 * (z_spur_bot + z_spur_top)),
                Point(cx_in[2] - 40.0, yc + sgn * off_y, 0.5 * (z_spur_bot + z_spur_top)),
                spur_w,
                spur_h,
                Z,
                {below_raf_l},
                "beam",
                2
            ));
            _members.push_back(make_straight_member(
                Point(d.span - cx_in[2] + 40.0, yc + sgn * off_y, 0.5 * (z_spur_bot + z_spur_top)),
                Point(d.span + 0.5 * aisle_pw, yc + sgn * off_y, 0.5 * (z_spur_bot + z_spur_top)),
                spur_w,
                spur_h,
                Z,
                {below_raf_r},
                "beam",
                2
            ));

            // Paired halved *collar beams* (`stage = 3`) clasping both cheeks of the cruck blades at `d.collar_height`!
            const double col_h = 210.0;
            _members.push_back(make_straight_member(
                Point(cx_out[4] + 30.0, yc + sgn * off_y, d.collar_height - 0.5 * col_h),
                Point(d.span - (cx_out[4] + 30.0), yc + sgn * off_y, d.collar_height - 0.5 * col_h),
                spur_w,
                col_h,
                Z,
                {below_raf_l, below_raf_r},
                "collar",
                3
            ));
        }

        // Ridge *yoke / saddle block* (`stage = 3`) crowning the cruck apex beneath the ridge purlin.
        const Plane below_cruck_l = plane_keep_below_xz(0.0, z_back_0, p);
        const Plane below_cruck_r = plane_keep_below_xz(d.span, z_back_0, -p);
        const double yoke_h = (d.ridge_height - dz_pur - 6.0) - z_cruck_apex;
        const double yoke_half_x = (d.ridge_height - dz_pur - z_cruck_apex) / p + 40.0;
        _members.push_back(make_straight_member(
            Point(x_mid - yoke_half_x, yc, z_cruck_apex + 0.5 * yoke_h),
            Point(x_mid + yoke_half_x, yc, z_cruck_apex + 0.5 * yoke_h),
            d.blade_width,
            yoke_h,
            Z,
            {below_cruck_l, below_cruck_r},
            "collar",
            3
        ));
    }

    // Longitudinal aisle wall plates, back-purlins & ridge purlin (`stage = 4`) + common rafters (`stage = 5`).
    _members.push_back(make_beveled_purlin(
        0.0, y0, y1, aisle_pw, z_spur_top, d.wall_height, p, {below_raf_l}, "purlin", 4
    ));
    _members.push_back(make_beveled_purlin(
        d.span, y0, y1, aisle_pw, z_spur_top, d.wall_height, p, {below_raf_r}, "purlin", 4
    ));
    for (int k = 1; k <= 2; ++k) {
        const double xl = x_mid * (0.34 * k);
        const double xr = d.span - xl;
        const double zb = z_back_0 + p * xl - 110.0;
        const double zt = d.wall_height + p * xl + 110.0;
        _members.push_back(make_wedged_purlin(xl, y0, y1, 155.0, zb, zt, {above_cruck_l, below_raf_l}, "purlin", 4));
        _members.push_back(make_wedged_purlin(xr, y0, y1, 155.0, zb, zt, {above_cruck_r, below_raf_r}, "purlin", 4));
    }
    _members.push_back(make_wedged_purlin(
        x_mid,
        y0,
        y1,
        175.0,
        d.ridge_height - dz_pur - 90.0,
        d.ridge_height + 60.0,
        {above_cruck_l, above_cruck_r, below_raf_l, below_raf_r},
        "purlin",
        4
    ));

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.span + d.eaves_overhang;
    const double raf_w = 85.0;
    const double raf_d = 135.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, d.ridge_height, p, "rafter", 5
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, d.ridge_height, -p, "rafter", 5
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const LiegenderStuhlFrame& d, double offset_x)
    : WoodSession("liegender_dachstuhl_frame") {

    const int n_bents = std::max(2, d.bents);
    const double p = std::max(0.45, d.roof_pitch);
    const double x_mid = 0.5 * d.span;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_plinth_top = 150.0;
    const double z_tie_bot = d.wall_height;
    const double z_tie_top = z_tie_bot + d.tie_depth;
    const double pur_h = 185.0;
    const double z_eaves = z_tie_top + 170.0;
    const double z_apex = z_eaves + p * x_mid;

    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);
    const Plane above_tie_top = Plane::from_point_normal(Point(0.0, 0.0, z_tie_top), Z);

    // Geometry of raking *liegende Stuhlsäulen* & paired *Zangen* clamping collars (Kolb 2024 p. 299 Fig. 46).
    const double x_pur_l = 0.30 * d.span;
    const double x_pur_r = d.span - x_pur_l;
    const double z_pur_sof = z_eaves + p * x_pur_l;
    const double z_zange_top = z_pur_sof - pur_h;
    const double z_zange_bot = z_zange_top - d.zange_depth;
    const Plane below_strut_cap = Plane::from_point_normal(Point(0.0, 0.0, z_zange_top), -Z);

    const double x_strut_foot_l = 0.5 * d.post_size + 360.0;
    const double x_strut_head_l = x_pur_l + 0.5 * pur_h + 70.0;
    const double z_first_bot = z_apex - 1.10 * pur_h;

    // 1. Stone plinths (`stage = 0`), outer & spine ground posts (`stage = 1`), longitudinal plates (`stage = 2`).
    const double z_plate_bot = z_tie_bot - 200.0;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_plinth_top, d.post_size, 0));
        _blocks.push_back(make_soseki_plinth(x_mid, yc, z_plinth_top, d.post_size, 0));
        _blocks.push_back(make_soseki_plinth(d.span, yc, z_plinth_top, d.post_size, 0));

        _members.push_back(make_straight_member(
            Point(0.0, yc, z_plinth_top), Point(0.0, yc, z_plate_bot), d.post_size, d.post_size, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(x_mid, yc, z_plinth_top), Point(x_mid, yc, z_plate_bot), d.post_size, d.post_size, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(d.span, yc, z_plinth_top), Point(d.span, yc, z_plate_bot), d.post_size, d.post_size, X, {}, "column", 1
        ));
    }

    append_longitudinal_knee_braces(
        _members, 0.0, n_bents, d.bay_spacing, d.post_size, 0.60 * d.post_size, 0.65 * d.post_size, z_plate_bot, 620.0, 1
    );
    append_longitudinal_knee_braces(
        _members, x_mid, n_bents, d.bay_spacing, d.post_size, 0.60 * d.post_size, 0.65 * d.post_size, z_plate_bot, 620.0, 1
    );
    append_longitudinal_knee_braces(
        _members, d.span, n_bents, d.bay_spacing, d.post_size, 0.60 * d.post_size, 0.65 * d.post_size, z_plate_bot, 620.0, 1
    );

    for (double x_line : {0.0, x_mid, d.span}) {
        _members.push_back(make_straight_member(
            Point(x_line, y0, z_plate_bot + 100.0),
            Point(x_line, y1, z_plate_bot + 100.0),
            d.post_size,
            200.0,
            Z,
            {},
            "keta",
            2
        ));
    }

    // 2. Transverse *Bundbalken* tie beams (`stage = 3`), raking *liegende Stuhlsäulen* & suspended *Hängepfosten* (`stage = 4`),
    //    and twin *Doppelzangen* clamping collars (`stage = 5`).
    const double off_z = 0.5 * d.strut_size + 0.5 * d.zange_width;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _members.push_back(make_straight_member(
            Point(-0.5 * d.post_size - 160.0, yc, 0.5 * (z_tie_bot + z_tie_top)),
            Point(d.span + 0.5 * d.post_size + 160.0, yc, 0.5 * (z_tie_bot + z_tie_top)),
            d.strut_size,
            d.tie_depth,
            Z,
            {below_raf_l, below_raf_r},
            "beam",
            3
        ));

        // Left & right raking *liegende Stuhlsäulen* clearing the entire central attic!
        _members.push_back(make_trimmed_bar_xz(
            Point(x_strut_foot_l, yc, z_tie_top),
            Point(x_strut_head_l, yc, z_zange_top),
            d.strut_size,
            d.strut_size,
            {above_tie_top, below_strut_cap},
            "strut",
            4
        ));
        _members.push_back(make_trimmed_bar_xz(
            Point(d.span - x_strut_head_l, yc, z_zange_top),
            Point(d.span - x_strut_foot_l, yc, z_tie_top),
            d.strut_size,
            d.strut_size,
            {above_tie_top, below_strut_cap},
            "strut",
            4
        ));

        // Central *Hängepfosten* (suspended 90 mm clear above the *Bundbalken* just like a true *Hängewerk*!, rising to *Firstpfette*).
        _members.push_back(make_straight_member(
            Point(x_mid, yc, z_zange_bot - 110.0),
            Point(x_mid, yc, z_first_bot),
            d.strut_size,
            d.strut_size,
            X,
            {},
            "post",
            4
        ));

        // Upper raking *Streben* from the *Zangen* / *Stuhlsäulen* head into the *Hängepfosten* crown (`stage = 4`).
        const Plane keep_left_post = Plane::from_point_normal(Point(x_mid - 0.5 * d.strut_size, yc, 0.0), -X);
        const Plane keep_right_post = Plane::from_point_normal(Point(x_mid + 0.5 * d.strut_size, yc, 0.0), X);
        const Plane above_zange_top = Plane::from_point_normal(Point(0.0, yc, z_zange_top), Z);
        _members.push_back(make_trimmed_bar_xz(
            Point(x_strut_head_l + 60.0, yc, z_zange_top),
            Point(x_mid - 0.5 * d.strut_size, yc, z_first_bot - 100.0),
            0.80 * d.strut_size,
            0.80 * d.strut_size,
            {above_zange_top, keep_left_post, below_raf_l},
            "strut",
            5,
            {-X, -Z}
        ));
        _members.push_back(make_trimmed_bar_xz(
            Point(x_mid + 0.5 * d.strut_size, yc, z_first_bot - 100.0),
            Point(d.span - x_strut_head_l - 60.0, yc, z_zange_top),
            0.80 * d.strut_size,
            0.80 * d.strut_size,
            {above_zange_top, keep_right_post, below_raf_r},
            "strut",
            5,
            {X, -Z}
        ));

        // Paired *Doppelzangen* clamping collars (`stage = 5`) clasping both cheeks of the raking struts and central hanger post!
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            _members.push_back(make_straight_member(
                Point(x_pur_l - 380.0, yc + sgn * off_z, 0.5 * (z_zange_bot + z_zange_top)),
                Point(x_pur_r + 380.0, yc + sgn * off_z, 0.5 * (z_zange_bot + z_zange_top)),
                d.zange_width,
                d.zange_depth,
                Z,
                {below_raf_l, below_raf_r},
                "collar",
                5
            ));
        }
    }

    // Longitudinal *Kopfbänder* bracing the central *Hängepfosten* under the *Firstpfette* (`stage = 5`).
    append_longitudinal_knee_braces(
        _members, x_mid, n_bents, d.bay_spacing, d.strut_size, 0.65 * d.strut_size, 0.70 * d.strut_size, z_first_bot, 560.0, 5
    );

    // 3. *Fußpfetten*, *Mittelpfetten* & *Firstpfette* (`stage = 6`) + *Sparren* rafters (`stage = 7`).
    _members.push_back(make_beveled_purlin(0.0, y0, y1, 170.0, z_tie_top, z_eaves, p, {below_raf_l}, "purlin", 6));
    _members.push_back(make_beveled_purlin(d.span, y0, y1, 170.0, z_tie_top, z_eaves, p, {below_raf_r}, "purlin", 6));
    _members.push_back(make_beveled_purlin(x_pur_l, y0, y1, pur_h, z_zange_top, z_pur_sof, p, {below_raf_l}, "purlin", 6));
    _members.push_back(make_beveled_purlin(x_pur_r, y0, y1, pur_h, z_zange_top, z_pur_sof, p, {below_raf_r}, "purlin", 6));
    _members.push_back(make_beveled_purlin(
        x_mid, y0, y1, pur_h, z_first_bot, z_apex, p, {below_raf_l, below_raf_r}, "purlin", 6
    ));

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.span + d.eaves_overhang;
    const double raf_w = 85.0;
    const double raf_d = 145.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p, "rafter", 7
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_apex, -p, "rafter", 7
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const AisledBarnFrame& d, double offset_x)
    : WoodSession("aisled_tithe_barn") {

    const int n_bents = std::max(2, d.bents);
    const double p = std::max(0.45, d.roof_pitch);
    const double total_w = 2.0 * d.aisle_span + d.nave_span;
    const double x_al = d.aisle_span;
    const double x_ar = d.aisle_span + d.nave_span;
    const double x_mid = 0.5 * total_w;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_plinth_top = 160.0;
    const double z_arc_sof = d.arcade_height;
    const double z_apex = z_arc_sof + p * (0.5 * d.nave_span);
    const double z_aisle_sof = z_arc_sof - p * d.aisle_span;

    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);

    const double plate_d = 240.0;
    const double z_arc_col_top = z_arc_sof - plate_d;
    const double z_aisle_col_top = z_aisle_sof - 190.0;
    const double ago = 55.0;
    const double z_tie_seat = z_arc_sof - 0.5 * d.arcade_post_size * p - ago;
    const double z_tie_top = z_tie_seat + d.tie_depth;
    const double tie_w = 0.88 * d.arcade_post_size;

    // 1. Stone plinths (`stage = 0`), outer aisle posts & tall interior arcade posts (`stage = 1`).
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_plinth_top, d.aisle_post_size, 0));
        _blocks.push_back(make_soseki_plinth(x_al, yc, z_plinth_top, d.arcade_post_size, 0));
        _blocks.push_back(make_soseki_plinth(x_ar, yc, z_plinth_top, d.arcade_post_size, 0));
        _blocks.push_back(make_soseki_plinth(total_w, yc, z_plinth_top, d.aisle_post_size, 0));

        _members.push_back(make_straight_member(
            Point(0.0, yc, z_plinth_top), Point(0.0, yc, z_aisle_col_top), d.aisle_post_size, d.aisle_post_size, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(x_al, yc, z_plinth_top), Point(x_al, yc, z_arc_col_top), d.arcade_post_size, d.arcade_post_size, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(x_ar, yc, z_plinth_top), Point(x_ar, yc, z_arc_col_top), d.arcade_post_size, d.arcade_post_size, X, {}, "column", 1
        ));
        _members.push_back(make_straight_member(
            Point(total_w, yc, z_plinth_top), Point(total_w, yc, z_aisle_col_top), d.aisle_post_size, d.aisle_post_size, X, {}, "column", 1
        ));
    }

    // 2. Longitudinal arcade knee-braces (`stage = 2`) + aisle ties & raking shores (`stage = 2`) + arcade & aisle plates (`stage = 3`).
    append_longitudinal_knee_braces(
        _members, x_al, n_bents, d.bay_spacing, d.arcade_post_size, 0.58 * d.arcade_post_size, 0.65 * d.arcade_post_size, z_arc_col_top, 820.0, 2
    );
    append_longitudinal_knee_braces(
        _members, x_ar, n_bents, d.bay_spacing, d.arcade_post_size, 0.58 * d.arcade_post_size, 0.65 * d.arcade_post_size, z_arc_col_top, 820.0, 2
    );

    const size_t arc_plate_l = _members.size();
    _members.push_back(make_beveled_purlin(
        x_al, y0, y1, d.arcade_post_size, z_arc_col_top, z_arc_sof, p, {below_raf_l}, "keta", 3
    ));
    const size_t arc_plate_r = _members.size();
    _members.push_back(make_beveled_purlin(
        x_ar, y0, y1, d.arcade_post_size, z_arc_col_top, z_arc_sof, p, {below_raf_r}, "keta", 3
    ));
    _members.push_back(make_beveled_purlin(
        0.0, y0, y1, d.aisle_post_size, z_aisle_col_top, z_aisle_sof, p, {below_raf_l}, "purlin", 3
    ));
    _members.push_back(make_beveled_purlin(
        total_w, y0, y1, d.aisle_post_size, z_aisle_col_top, z_aisle_sof, p, {below_raf_r}, "purlin", 3
    ));

    // 3. Aisle tie-beams, curved nave arch-braces (`stage = 3`), cogged nave tie-beams (`stage = 4`),
    //    and queen-post *stehender Stuhl* attic frame (`stages = 5, 6`).
    const double qp_w = 175.0;
    const double x_qp_l = x_al + 0.28 * d.nave_span;
    const double x_qp_r = total_w - x_qp_l;
    const double pur_h = 175.0;
    const double z_qp_sof = z_arc_sof + p * (x_qp_l - x_al);
    const double z_collar_top = z_qp_sof - pur_h;
    const double z_collar_bot = z_collar_top - 210.0;

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        // Horizontal aisle ties linking outer aisle posts to arcade posts.
        const double z_at = z_aisle_col_top - 110.0;
        _members.push_back(make_straight_member(
            Point(0.5 * d.aisle_post_size, yc, z_at),
            Point(x_al - 0.5 * d.arcade_post_size, yc, z_at),
            0.75 * d.aisle_post_size,
            190.0,
            Z,
            {},
            "beam",
            2
        ));
        _members.push_back(make_straight_member(
            Point(x_ar + 0.5 * d.arcade_post_size, yc, z_at),
            Point(total_w - 0.5 * d.aisle_post_size, yc, z_at),
            0.75 * d.aisle_post_size,
            190.0,
            Z,
            {},
            "beam",
            2
        ));

        // Curved arch-braces springing from arcade posts up to the nave tie-beam soffit!
        _members.push_back(make_arch_bracket_xz(
            x_al + 0.5 * d.arcade_post_size, 1.0, 1250.0, 1250.0, yc, 0.68 * d.arcade_post_size, z_tie_seat, 3
        ));
        _members.push_back(make_arch_bracket_xz(
            x_ar - 0.5 * d.arcade_post_size, -1.0, 1250.0, 1250.0, yc, 0.68 * d.arcade_post_size, z_tie_seat, 3
        ));

        // Cogged *watari-ago* / lap-dovetail pockets in arcade plates receiving the main nave tie-beam.
        _members[arc_plate_l].subtractions.push_back(make_axis_box_cutter(
            x_al - 0.5 * d.arcade_post_size - 20.0,
            x_al + 0.5 * d.arcade_post_size + 20.0,
            yc - 0.5 * tie_w,
            yc + 0.5 * tie_w,
            z_tie_seat,
            z_apex + 100.0
        ));
        _members[arc_plate_r].subtractions.push_back(make_axis_box_cutter(
            x_ar - 0.5 * d.arcade_post_size - 20.0,
            x_ar + 0.5 * d.arcade_post_size + 20.0,
            yc - 0.5 * tie_w,
            yc + 0.5 * tie_w,
            z_tie_seat,
            z_apex + 100.0
        ));
        _members.push_back(make_straight_member(
            Point(x_al - 0.5 * d.arcade_post_size, yc, 0.5 * (z_tie_seat + z_tie_top)),
            Point(x_ar + 0.5 * d.arcade_post_size, yc, 0.5 * (z_tie_seat + z_tie_top)),
            tie_w,
            d.tie_depth,
            Z,
            {below_raf_l, below_raf_r},
            "beam",
            4
        ));

        // Queen posts (`stage = 5`) + collar beam (`stage = 6`) above the nave tie-beam.
        _members.push_back(make_straight_member(
            Point(x_qp_l, yc, z_tie_top), Point(x_qp_l, yc, z_collar_bot), qp_w, qp_w, X, {}, "post", 5
        ));
        _members.push_back(make_straight_member(
            Point(x_qp_r, yc, z_tie_top), Point(x_qp_r, yc, z_collar_bot), qp_w, qp_w, X, {}, "post", 5
        ));
        _members.push_back(make_straight_member(
            Point(x_qp_l - 0.5 * qp_w - 180.0, yc, 0.5 * (z_collar_bot + z_collar_top)),
            Point(x_qp_r + 0.5 * qp_w + 180.0, yc, 0.5 * (z_collar_bot + z_collar_top)),
            qp_w,
            210.0,
            Z,
            {below_raf_l, below_raf_r},
            "collar",
            6
        ));
        _members.push_back(make_straight_member(
            Point(x_mid, yc, z_collar_top), Point(x_mid, yc, z_apex - 1.10 * pur_h), qp_w, qp_w, X, {}, "post", 6
        ));
    }

    // Intermediate aisle purlins, queen-post purlins, and ridgepiece (`stage = 7`) + continuous sweeping rafters (`stage = 8`).
    const double x_ap_l = 0.5 * x_al;
    const double x_ap_r = total_w - x_ap_l;
    const double z_ap_sof = z_aisle_sof + p * x_ap_l;
    _members.push_back(make_beveled_purlin(x_ap_l, y0, y1, 155.0, z_ap_sof - 155.0, z_ap_sof, p, {below_raf_l}, "purlin", 7));
    _members.push_back(make_beveled_purlin(x_ap_r, y0, y1, 155.0, z_ap_sof - 155.0, z_ap_sof, p, {below_raf_r}, "purlin", 7));
    _members.push_back(make_beveled_purlin(x_qp_l, y0, y1, pur_h, z_collar_top, z_qp_sof, p, {below_raf_l}, "purlin", 7));
    _members.push_back(make_beveled_purlin(x_qp_r, y0, y1, pur_h, z_collar_top, z_qp_sof, p, {below_raf_r}, "purlin", 7));
    _members.push_back(make_beveled_purlin(
        x_mid, y0, y1, pur_h, z_apex - 1.10 * pur_h, z_apex, p, {below_raf_l, below_raf_r}, "purlin", 7
    ));

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = total_w + d.eaves_overhang;
    const double raf_w = 85.0;
    const double raf_d = 145.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p, "rafter", 8
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_apex, -p, "rafter", 8
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 7: Vernacular Wall-and-Roof Systems (Fachwerk, Blockbau, Stavkirke, Gasshō)
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// Builds a flush skewed half-lapped *Andreaskreuz* (St. Andrew's X-brace) in an XZ wall `[xa, xb] x [za, zb]` at `y = yc` (`thickness = w`).
void append_andreaskreuz_xz(
    std::vector<MemberSpec>& members,
    double xa,
    double xb,
    double yc,
    double w,
    double za,
    double zb,
    double brace_d,
    double outward_sgn_y,
    int stage_a,
    int stage_b
) {
    const Plane bot_p = Plane::from_point_normal(Point(xa, yc, za), Z);
    const Plane top_p = Plane::from_point_normal(Point(xa, yc, zb), -Z);
    const Plane left_p = Plane::from_point_normal(Point(xa, yc, za), X);
    const Plane right_p = Plane::from_point_normal(Point(xb, yc, za), -X);
    const std::vector<Plane> box_cuts = {bot_p, top_p, left_p, right_p};

    MemberSpec d1 = make_trimmed_bar_xz(
        Point(xa + 0.45 * brace_d, yc, za),
        Point(xb - 0.45 * brace_d, yc, zb),
        w,
        brace_d,
        box_cuts,
        "brace",
        stage_a,
        {Vector(0.0, -outward_sgn_y, 0.0), Vector(0.0, outward_sgn_y, 0.0)}
    );
    MemberSpec d2 = make_trimmed_bar_xz(
        Point(xa + 0.45 * brace_d, yc, zb),
        Point(xb - 0.45 * brace_d, yc, za),
        w,
        brace_d,
        box_cuts,
        "brace",
        stage_b,
        {Vector(0.0, -outward_sgn_y, 0.0), Vector(0.0, outward_sgn_y, 0.0)}
    );

    // Exact skewed half-thickness cutters built from the crossing diagonal's own geometry!
    const double half_w = 0.5 * w + 12.0;
    const double y_out_c = yc + outward_sgn_y * (0.25 * w + 6.0);
    const double y_in_c = yc - outward_sgn_y * (0.25 * w + 6.0);

    MemberSpec c_for_d1 = make_trimmed_bar_xz(
        Point(xa + 0.45 * brace_d, y_out_c, zb),
        Point(xb - 0.45 * brace_d, y_out_c, za),
        half_w,
        brace_d + 2.0,
        {},
        "cutter",
        0
    );
    EdgeStraightElement elem_c1(
        Polyline({c_for_d1.axis.start(), c_for_d1.axis.end()}),
        c_for_d1.sections,
        {c_for_d1.up},
        "cutter"
    );
    d1.subtractions.push_back(elem_c1.model_geometry_mesh());

    MemberSpec c_for_d2 = make_trimmed_bar_xz(
        Point(xa + 0.45 * brace_d, y_in_c, za),
        Point(xb - 0.45 * brace_d, y_in_c, zb),
        half_w,
        brace_d + 2.0,
        {},
        "cutter",
        0
    );
    EdgeStraightElement elem_c2(
        Polyline({c_for_d2.axis.start(), c_for_d2.axis.end()}),
        c_for_d2.sections,
        {c_for_d2.up},
        "cutter"
    );
    d2.subtractions.push_back(elem_c2.model_geometry_mesh());

    members.push_back(d1);
    members.push_back(d2);
}

/// Builds a flush skewed half-lapped *Andreaskreuz* in a YZ wall `[ya, yb] x [za, zb]` at `x = xc` (`thickness = w`).
void append_andreaskreuz_yz(
    std::vector<MemberSpec>& members,
    double xc,
    double ya,
    double yb,
    double w,
    double za,
    double zb,
    double brace_d,
    double outward_sgn_x,
    int stage_a,
    int stage_b
) {
    const Plane bot_p = Plane::from_point_normal(Point(xc, ya, za), Z);
    const Plane top_p = Plane::from_point_normal(Point(xc, ya, zb), -Z);
    const Plane left_p = Plane::from_point_normal(Point(xc, ya, za), Y);
    const Plane right_p = Plane::from_point_normal(Point(xc, yb, za), -Y);
    const std::vector<Plane> box_cuts = {bot_p, top_p, left_p, right_p};

    MemberSpec d1 = make_trimmed_bar_yz(
        Point(xc, ya + 0.45 * brace_d, za),
        Point(xc, yb - 0.45 * brace_d, zb),
        w,
        brace_d,
        box_cuts,
        "brace",
        stage_a,
        {Vector(-outward_sgn_x, 0.0, 0.0), Vector(outward_sgn_x, 0.0, 0.0)}
    );
    MemberSpec d2 = make_trimmed_bar_yz(
        Point(xc, ya + 0.45 * brace_d, zb),
        Point(xc, yb - 0.45 * brace_d, za),
        w,
        brace_d,
        box_cuts,
        "brace",
        stage_b,
        {Vector(-outward_sgn_x, 0.0, 0.0), Vector(outward_sgn_x, 0.0, 0.0)}
    );

    const double half_w = 0.5 * w + 12.0;
    const double x_out_c = xc + outward_sgn_x * (0.25 * w + 6.0);
    const double x_in_c = xc - outward_sgn_x * (0.25 * w + 6.0);

    MemberSpec c_for_d1 = make_trimmed_bar_yz(
        Point(x_out_c, ya + 0.45 * brace_d, zb),
        Point(x_out_c, yb - 0.45 * brace_d, za),
        half_w,
        brace_d + 2.0,
        {},
        "cutter",
        0
    );
    EdgeStraightElement elem_c1(
        Polyline({c_for_d1.axis.start(), c_for_d1.axis.end()}),
        c_for_d1.sections,
        {c_for_d1.up},
        "cutter"
    );
    d1.subtractions.push_back(elem_c1.model_geometry_mesh());

    MemberSpec c_for_d2 = make_trimmed_bar_yz(
        Point(x_in_c, ya + 0.45 * brace_d, za),
        Point(x_in_c, yb - 0.45 * brace_d, zb),
        half_w,
        brace_d + 2.0,
        {},
        "cutter",
        0
    );
    EdgeStraightElement elem_c2(
        Polyline({c_for_d2.axis.start(), c_for_d2.axis.end()}),
        c_for_d2.sections,
        {c_for_d2.up},
        "cutter"
    );
    d2.subtractions.push_back(elem_c2.model_geometry_mesh());

    members.push_back(d1);
    members.push_back(d2);
}

/// Appends one complete 4-wall *Fachwerk* storey cage (`[x0, x1] x [y0, y1]`, `[z_sill_bot, z_plate_top]`).
void append_fachwerk_storey(
    std::vector<MemberSpec>& members,
    double x0,
    double x1,
    double y0,
    double y1,
    double z_sill_bot,
    double z_plate_top,
    double pw,
    int nx_panels,
    int ny_panels,
    bool doorway_on_south,
    int st_base
) {
    const double sill_h = 0.85 * pw;
    const double plate_h = 0.95 * pw;
    const double z_sill_top = z_sill_bot + sill_h;
    const double z_plate_bot = z_plate_top - plate_h;
    const double z_parapet = z_sill_top + 0.36 * (z_plate_bot - z_sill_top);
    const double z_lintel = z_plate_bot - 0.18 * (z_plate_bot - z_sill_top);
    const double rail_h = 0.78 * pw;
    const double brace_d = 0.76 * pw;

    // 1. Half-lapped bottom *Schwellen* sill ring (`st_base` & `st_base + 1`).
    const std::array<double, 2> wy = {y0, y1};
    const std::array<double, 2> wx = {x0, x1};
    std::vector<size_t> sx_idx;
    std::vector<size_t> sy_idx;
    for (double y_line : wy) {
        sx_idx.push_back(members.size());
        members.push_back(make_straight_member(
            Point(x0 - 0.5 * pw, y_line, z_sill_bot + 0.5 * sill_h),
            Point(x1 + 0.5 * pw, y_line, z_sill_bot + 0.5 * sill_h),
            pw,
            sill_h,
            Z,
            {},
            "sill",
            st_base
        ));
    }
    for (double x_line : wx) {
        sy_idx.push_back(members.size());
        members.push_back(make_straight_member(
            Point(x_line, y0 - 0.5 * pw, z_sill_bot + 0.5 * sill_h),
            Point(x_line, y1 + 0.5 * pw, z_sill_bot + 0.5 * sill_h),
            pw,
            sill_h,
            Z,
            {},
            "sill",
            st_base + 1
        ));
    }
    for (size_t i = 0; i < sx_idx.size(); ++i) {
        for (size_t j = 0; j < sy_idx.size(); ++j) {
            add_xy_cross_lap(
                members[sx_idx[i]], wy[i], pw, z_sill_bot, z_sill_top,
                members[sy_idx[j]], wx[j], pw, z_sill_bot, z_sill_top,
                0.5 * (z_sill_bot + z_sill_top), true
            );
        }
    }

    // 2. Corner, window, and principal *Pfosten* posts (`st_base + 2`).
    std::vector<double> xs(static_cast<size_t>(nx_panels + 1), 0.0);
    std::vector<double> ys(static_cast<size_t>(ny_panels + 1), 0.0);
    for (int i = 0; i <= nx_panels; ++i)
        xs[static_cast<size_t>(i)] = x0 + (x1 - x0) * static_cast<double>(i) / static_cast<double>(nx_panels);
    for (int j = 0; j <= ny_panels; ++j)
        ys[static_cast<size_t>(j)] = y0 + (y1 - y0) * static_cast<double>(j) / static_cast<double>(ny_panels);

    for (int i = 0; i <= nx_panels; ++i) {
        members.push_back(make_straight_member(
            Point(xs[static_cast<size_t>(i)], y0, z_sill_top),
            Point(xs[static_cast<size_t>(i)], y0, z_plate_bot),
            pw, pw, X, {}, "column", st_base + 2
        ));
        members.push_back(make_straight_member(
            Point(xs[static_cast<size_t>(i)], y1, z_sill_top),
            Point(xs[static_cast<size_t>(i)], y1, z_plate_bot),
            pw, pw, X, {}, "column", st_base + 2
        ));
    }
    for (int j = 1; j < ny_panels; ++j) {
        members.push_back(make_straight_member(
            Point(x0, ys[static_cast<size_t>(j)], z_sill_top),
            Point(x0, ys[static_cast<size_t>(j)], z_plate_bot),
            pw, pw, X, {}, "column", st_base + 2
        ));
        members.push_back(make_straight_member(
            Point(x1, ys[static_cast<size_t>(j)], z_sill_top),
            Point(x1, ys[static_cast<size_t>(j)], z_plate_bot),
            pw, pw, X, {}, "column", st_base + 2
        ));
    }

    // 3. *Streben* corner braces, *Riegel* parapet/lintel rails, and *Andreaskreuze* (`st_base + 3, st_base + 4`).
    const Plane bot_cut = Plane::from_point_normal(Point(0.0, 0.0, z_sill_top), Z);
    const Plane top_cut = Plane::from_point_normal(Point(0.0, 0.0, z_plate_bot), -Z);

    for (int side = 0; side < 2; ++side) {
        const double yc = side == 0 ? y0 : y1;
        const double out_y = side == 0 ? -1.0 : 1.0;
        const std::vector<Vector> ways_y = {Vector(0.0, -out_y, 0.0), Vector(0.0, out_y, 0.0)};
        for (int i = 0; i < nx_panels; ++i) {
            const double xa = xs[static_cast<size_t>(i)] + 0.5 * pw;
            const double xb = xs[static_cast<size_t>(i + 1)] - 0.5 * pw;
            const Plane left_cut = Plane::from_point_normal(Point(xa, yc, 0.0), X);
            const Plane right_cut = Plane::from_point_normal(Point(xb, yc, 0.0), -X);
            if (i == 0) {
                members.push_back(make_trimmed_bar_xz(
                    Point(xb - 0.45 * brace_d, yc, z_sill_top),
                    Point(xa + 0.45 * brace_d, yc, z_plate_bot),
                    pw,
                    brace_d,
                    {bot_cut, top_cut, left_cut, right_cut},
                    "brace",
                    st_base + 3,
                    ways_y
                ));
            } else if (i == nx_panels - 1) {
                members.push_back(make_trimmed_bar_xz(
                    Point(xa + 0.45 * brace_d, yc, z_sill_top),
                    Point(xb - 0.45 * brace_d, yc, z_plate_bot),
                    pw,
                    brace_d,
                    {bot_cut, top_cut, left_cut, right_cut},
                    "brace",
                    st_base + 3,
                    ways_y
                ));
            } else {
                const bool is_door = doorway_on_south && (side == 0) && (i == nx_panels / 2);
                if (!is_door) {
                    append_andreaskreuz_xz(
                        members, xa, xb, yc, pw, z_sill_top, z_parapet - 0.5 * rail_h, 0.70 * pw, out_y, st_base + 3, st_base + 4
                    );
                    members.push_back(make_straight_member(
                        Point(xa, yc, z_parapet), Point(xb, yc, z_parapet), pw, rail_h, Z, {}, "nuki", st_base + 3
                    ));
                }
                members.push_back(make_straight_member(
                    Point(xa, yc, z_lintel), Point(xb, yc, z_lintel), pw, rail_h, Z, {}, "nuki", st_base + 4
                ));
            }
        }
    }

    for (int side = 0; side < 2; ++side) {
        const double xc = side == 0 ? x0 : x1;
        const double out_x = side == 0 ? -1.0 : 1.0;
        const std::vector<Vector> ways_x = {Vector(-out_x, 0.0, 0.0), Vector(out_x, 0.0, 0.0)};
        for (int j = 0; j < ny_panels; ++j) {
            const double ya = ys[static_cast<size_t>(j)] + 0.5 * pw;
            const double yb = ys[static_cast<size_t>(j + 1)] - 0.5 * pw;
            const Plane front_cut = Plane::from_point_normal(Point(xc, ya, 0.0), Y);
            const Plane back_cut = Plane::from_point_normal(Point(xc, yb, 0.0), -Y);
            if (j == 0) {
                members.push_back(make_trimmed_bar_yz(
                    Point(xc, yb - 0.45 * brace_d, z_sill_top),
                    Point(xc, ya + 0.45 * brace_d, z_plate_bot),
                    pw,
                    brace_d,
                    {bot_cut, top_cut, front_cut, back_cut},
                    "brace",
                    st_base + 3,
                    ways_x
                ));
            } else if (j == ny_panels - 1) {
                members.push_back(make_trimmed_bar_yz(
                    Point(xc, ya + 0.45 * brace_d, z_sill_top),
                    Point(xc, yb - 0.45 * brace_d, z_plate_bot),
                    pw,
                    brace_d,
                    {bot_cut, top_cut, front_cut, back_cut},
                    "brace",
                    st_base + 3,
                    ways_x
                ));
            } else {
                if ((j % 2) == 1) {
                    append_andreaskreuz_yz(
                        members, xc, ya, yb, pw, z_sill_top, z_parapet - 0.5 * rail_h, 0.70 * pw, out_x, st_base + 3, st_base + 4
                    );
                }
                members.push_back(make_straight_member(
                    Point(xc, ya, z_parapet), Point(xc, yb, z_parapet), pw, rail_h, Z, {}, "nuki", st_base + 3
                ));
                members.push_back(make_straight_member(
                    Point(xc, ya, z_lintel), Point(xc, yb, z_lintel), pw, rail_h, Z, {}, "nuki", st_base + 4
                ));
            }
        }
    }

    // 4. Half-lapped top *Rähm / Einbinder* wall-plate ring (`st_base + 5` & `st_base + 6`).
    std::vector<size_t> px_idx;
    std::vector<size_t> py_idx;
    for (double y_line : wy) {
        px_idx.push_back(members.size());
        members.push_back(make_straight_member(
            Point(x0 - 0.5 * pw, y_line, z_plate_bot + 0.5 * plate_h),
            Point(x1 + 0.5 * pw, y_line, z_plate_bot + 0.5 * plate_h),
            pw,
            plate_h,
            Z,
            {},
            "keta",
            st_base + 5
        ));
    }
    for (double x_line : wx) {
        py_idx.push_back(members.size());
        members.push_back(make_straight_member(
            Point(x_line, y0 - 0.5 * pw, z_plate_bot + 0.5 * plate_h),
            Point(x_line, y1 + 0.5 * pw, z_plate_bot + 0.5 * plate_h),
            pw,
            plate_h,
            Z,
            {},
            "keta",
            st_base + 6
        ));
    }
    for (size_t i = 0; i < px_idx.size(); ++i) {
        for (size_t j = 0; j < py_idx.size(); ++j) {
            add_xy_cross_lap(
                members[px_idx[i]], wy[i], pw, z_plate_bot, z_plate_top,
                members[py_idx[j]], wx[j], pw, z_plate_bot, z_plate_top,
                0.5 * (z_plate_bot + z_plate_top), true
            );
        }
    }
}

} // namespace

FrameGuide::FrameGuide(const FachwerkFrame& d, double offset_x)
    : WoodSession("jettied_fachwerk_frame") {

    const double pw = d.post_size;
    const double z_plinth = 130.0;
    const int nx_p = std::max(4, static_cast<int>(std::round(d.width_x / 1300.0)));
    const int ny_p = std::max(5, static_cast<int>(std::round(d.length_y / 1350.0)));

    // 1. Stone corner & mid-wall foundation blocks (`stage = 0`).
    for (double cx : {0.0, 0.5 * d.width_x, d.width_x}) {
        for (double cy : {0.0, 0.5 * d.length_y, d.length_y}) {
            if (cx > 1.0 && cx < d.width_x - 1.0 && cy > 1.0 && cy < d.length_y - 1.0)
                continue;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_plinth, pw, 0));
        }
    }

    // 2. Ground-storey *Fachwerk* cage (`stages = 1..7`).
    const double z_g_top = z_plinth + d.ground_height;
    append_fachwerk_storey(
        _members, 0.0, d.width_x, 0.0, d.length_y, z_plinth, z_g_top, pw, nx_p, ny_p, true, 1
    );

    // 3. Cantilevered *Balkenlage* jetty floor joists (`stage = 8`) projecting `d.jetty_overhang` on both eaves sides!
    const double ux0 = -d.jetty_overhang;
    const double ux1 = d.width_x + d.jetty_overhang;
    const double z_u_bot = z_g_top + d.joist_depth;
    const double joist_w = 125.0;
    const int n_joists = std::max(4, static_cast<int>(std::round(d.length_y / std::max(350.0, d.rafter_spacing))));
    for (int j = 0; j <= n_joists; ++j) {
        const double yj = d.length_y * static_cast<double>(j) / static_cast<double>(n_joists);
        const Point pa(ux0 - 0.5 * pw, yj, z_g_top + 0.5 * d.joist_depth);
        const Point pb(ux1 + 0.5 * pw, yj, z_g_top + 0.5 * d.joist_depth);
        _members.push_back(make_straight_member(
            pa,
            pb,
            joist_w,
            d.joist_depth,
            Z,
            make_hijiki_tip_cuts(pa, pb, X, z_g_top, d.joist_depth, 140.0),
            "joist",
            8
        ));
    }

    // 4. Overhanging upper-storey *Fachwerk* cage (`stages = 10..16`).
    const double z_u_top = z_u_bot + d.upper_height;
    append_fachwerk_storey(
        _members, ux0, ux1, 0.0, d.length_y, z_u_bot, z_u_top, pw, nx_p + 1, ny_p, false, 10
    );

    // 5. Steep *Kehlbalkendach* collar-beam rafter roof (`stages = 17..19`, Kolb B10.30 Fig. 23).
    const double p = std::max(0.65, d.roof_pitch);
    const double x_mid = 0.5 * d.width_x;
    const double half_u = 0.5 * (ux1 - ux0);
    const double z_roof_base = z_u_top + d.joist_depth;
    const double z_apex = z_roof_base + p * (half_u + 320.0);
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);
    const Plane above_tie = Plane::from_point_normal(Point(x_mid, 0.0, z_roof_base), Z);

    const double z_kehl = z_roof_base + 0.52 * (z_apex - z_roof_base);
    const double kehl_h = 165.0;
    const double kehl_w = 70.0;
    const double raf_w = 95.0;
    const double raf_d = 155.0;
    const double off_kehl = 0.5 * raf_w + 0.5 * kehl_w;

    for (int j = 0; j <= n_joists; ++j) {
        const double yj = d.length_y * static_cast<double>(j) / static_cast<double>(n_joists);
        // Roof tie-beam (*Dachbalken*, `stage = 17`) trimmed under the steep roof eaves.
        _members.push_back(make_straight_member(
            Point(ux0 - 380.0, yj, z_u_top + 0.5 * d.joist_depth),
            Point(ux1 + 380.0, yj, z_u_top + 0.5 * d.joist_depth),
            raf_w + 30.0,
            d.joist_depth,
            Z,
            {below_raf_l, below_raf_r},
            "joist",
            17
        ));

        // Coupled steep *Sparren* rafters seated on top of *Dachbalken* (`stage = 18`).
        const Plane keep_l = Plane::from_point_normal(Point(x_mid, yj, 0.0), -X);
        const Plane keep_r = Plane::from_point_normal(Point(x_mid, yj, 0.0), X);
        const Vector ul = Vector(1.0, 0.0, p).normalized();
        const Vector nl = Vector(-p, 0.0, 1.0).normalized();
        const Vector ur = Vector(1.0, 0.0, -p).normalized();
        const Vector nr = Vector(p, 0.0, 1.0).normalized();
        const Point apex_p(x_mid, yj, z_apex);
        const double run = (half_u + 650.0) / ul[0];

        _members.push_back(make_straight_member(
            apex_p - ul * run + nl * (0.5 * raf_d),
            apex_p + ul * 180.0 + nl * (0.5 * raf_d),
            raf_w,
            raf_d,
            nl,
            {above_tie, keep_l},
            "rafter",
            18
        ));
        _members.push_back(make_straight_member(
            apex_p - ur * 180.0 + nr * (0.5 * raf_d),
            apex_p + ur * run + nr * (0.5 * raf_d),
            raf_w,
            raf_d,
            nr,
            {keep_r, above_tie},
            "rafter",
            18
        ));

        // Twin *Kehlbalken-Zangen* collar ties (`stage = 19`) clasping each rafter pair!
        const double x_kb_half = (z_apex - (z_kehl - 0.5 * kehl_h)) / p;
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            _members.push_back(make_straight_member(
                Point(x_mid - x_kb_half, yj + sgn * off_kehl, z_kehl),
                Point(x_mid + x_kb_half, yj + sgn * off_kehl, z_kehl),
                kehl_w,
                kehl_h,
                Z,
                {below_raf_l, below_raf_r},
                "collar",
                19
            ));
        }
    }

    shift_x(-(ux0 - 380.0) + offset_x);
    draw();
}

FrameGuide::FrameGuide(const AlpineBlockbauFrame& d, double offset_x)
    : WoodSession("alpine_strickbau_chalet") {

    const int n_wall = std::max(7, d.wall_courses);
    const double t = d.log_thickness;
    const double hc = d.course_height;
    const double vh = d.vorholz;
    const double p = std::max(0.32, d.roof_pitch);
    const double x_mid = 0.5 * d.span_x;

    const double z_plinth = 140.0;
    for (double cx : {0.0, x_mid, d.span_x}) {
        for (double cy : {0.0, 0.5 * d.length_y, d.length_y}) {
            if (cx > 1.0 && cx < d.span_x - 1.0 && cy > 1.0 && cy < d.length_y - 1.0)
                continue;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_plinth, 1.3 * t, 0));
        }
    }

    const double x_log_0 = -0.5 * t - vh;
    const double x_log_1 = d.span_x + 0.5 * t + vh;
    const double y_log_0 = -0.5 * t - vh;
    const double y_log_1 = d.length_y + 0.5 * t + vh;

    // Doorway on South (`y = 0`) and ribbon windows on West/East (`x = 0, d.span_x`) framed by *Blockfutter* jambs.
    const double jamb_w = t;
    const double door_x0 = x_mid - 580.0;
    const double door_x1 = x_mid + 580.0;
    const int door_c1 = std::min(n_wall - 2, 7);

    const double win_y0 = 0.5 * d.length_y - 950.0;
    const double win_y1 = 0.5 * d.length_y + 950.0;
    const int win_c0 = 4;
    const int win_c1 = std::min(n_wall - 2, 7);

    // 1. Interlocked perimeter *Strickbau* squared-log courses with 50% *Gwätt* corner notches (`stages = 1 .. 2 * n_wall`).
    for (int c = 0; c < n_wall; ++c) {
        const double z0 = z_plinth + c * hc;
        const double z1 = z0 + hc;
        const double zc = 0.5 * (z0 + z1);
        const int st_x = 1 + 2 * c;
        const int st_y = 2 + 2 * c;

        std::vector<std::pair<size_t, double>> x_segs;
        if (c >= 1 && c <= door_c1) {
            const size_t i_sl = _members.size();
            _members.push_back(make_straight_member(
                Point(x_log_0, 0.0, zc), Point(door_x0 - 0.5 * jamb_w, 0.0, zc), t, hc, Z, {}, "log", st_x
            ));
            const size_t i_sr = _members.size();
            _members.push_back(make_straight_member(
                Point(door_x1 + 0.5 * jamb_w, 0.0, zc), Point(x_log_1, 0.0, zc), t, hc, Z, {}, "log", st_x
            ));
            x_segs.emplace_back(i_sl, 0.0);
            x_segs.emplace_back(i_sr, 0.0);
        } else {
            const size_t i_s = _members.size();
            _members.push_back(make_straight_member(
                Point(x_log_0, 0.0, zc), Point(x_log_1, 0.0, zc), t, hc, Z, {}, "log", st_x
            ));
            x_segs.emplace_back(i_s, 0.0);
        }
        const size_t i_n = _members.size();
        _members.push_back(make_straight_member(
            Point(x_log_0, d.length_y, zc), Point(x_log_1, d.length_y, zc), t, hc, Z, {}, "log", st_x
        ));
        x_segs.emplace_back(i_n, d.length_y);

        std::vector<std::pair<size_t, double>> y_segs;
        for (double x_wall : {0.0, d.span_x}) {
            if (c >= win_c0 && c <= win_c1) {
                const size_t j_a = _members.size();
                _members.push_back(make_straight_member(
                    Point(x_wall, y_log_0, zc), Point(x_wall, win_y0 - 0.5 * jamb_w, zc), t, hc, Z, {}, "log", st_y
                ));
                const size_t j_b = _members.size();
                _members.push_back(make_straight_member(
                    Point(x_wall, win_y1 + 0.5 * jamb_w, zc), Point(x_wall, y_log_1, zc), t, hc, Z, {}, "log", st_y
                ));
                y_segs.emplace_back(j_a, x_wall);
                y_segs.emplace_back(j_b, x_wall);
            } else {
                const size_t j_full = _members.size();
                _members.push_back(make_straight_member(
                    Point(x_wall, y_log_0, zc), Point(x_wall, y_log_1, zc), t, hc, Z, {}, "log", st_y
                ));
                y_segs.emplace_back(j_full, x_wall);
            }
        }

        for (const std::pair<size_t, double>& xs : x_segs) {
            const MemberSpec& mx = _members[xs.first];
            const double xa = std::min(mx.axis.start()[0], mx.axis.end()[0]);
            const double xb = std::max(mx.axis.start()[0], mx.axis.end()[0]);
            for (const std::pair<size_t, double>& ys : y_segs) {
                const MemberSpec& my = _members[ys.first];
                const double ya = std::min(my.axis.start()[1], my.axis.end()[1]);
                const double yb = std::max(my.axis.start()[1], my.axis.end()[1]);
                if (ys.second >= xa && ys.second <= xb && xs.second >= ya && xs.second <= yb) {
                    add_xy_cross_lap(
                        _members[xs.first], xs.second, t, z0, z1,
                        _members[ys.first], ys.second, t, z0, z1, zc, true
                    );
                }
            }
        }
    }

    // *Blockfutter* vertical jamb posts framing the door and window openings (`ways` perpendicular to wall plane!).
    const int st_jamb = 2 * n_wall + 1;
    for (double dx : {door_x0, door_x1}) {
        MemberSpec jm = make_straight_member(
            Point(dx, 0.0, z_plinth + hc), Point(dx, 0.0, z_plinth + (door_c1 + 1) * hc), jamb_w, t, X, {}, "column", st_jamb
        );
        jm.ways = {Y, -Y};
        _members.push_back(jm);
    }
    for (double x_wall : {0.0, d.span_x}) {
        for (double wy_j : {win_y0, win_y1}) {
            MemberSpec jm = make_straight_member(
                Point(x_wall, wy_j, z_plinth + win_c0 * hc),
                Point(x_wall, wy_j, z_plinth + (win_c1 + 1) * hc),
                t,
                jamb_w,
                X,
                {},
                "column",
                st_jamb
            );
            jm.ways = {X, -X};
            _members.push_back(jm);
        }
    }

    // 2. Stepped Alpine corbel & gable log courses + heavy longitudinal *Pfetten* purlins projecting `d.gable_overhang`!
    const double z_eaves_wall = z_plinth + n_wall * hc;
    // Two outward-corbeling courses on both gables (`g = 0, 1`), then inward-stepping gable triangle (`g >= 2`)!
    const double x_cor_max = 2.0 * d.corbel_step;
    const double z_raf_at_cor = z_eaves_wall + 2.0 * hc;
    const double z_apex = z_raf_at_cor + p * (x_mid + x_cor_max);
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);

    const double py0 = -d.gable_overhang;
    const double py1 = d.length_y + d.gable_overhang;
    const int n_gable_courses = static_cast<int>(std::floor((z_apex - hc - z_eaves_wall) / hc));

    int st_cur = st_jamb + 1;
    std::vector<double> purlin_xs;
    for (int g = 0; g < n_gable_courses; ++g) {
        const double z0 = z_eaves_wall + g * hc;
        const double z1 = z0 + hc;
        const double zc = 0.5 * (z0 + z1);

        double half_len = 0.0;
        if (g == 0) {
            half_len = x_mid + 0.5 * t + vh + d.corbel_step;
        } else if (g == 1) {
            half_len = x_mid + 0.5 * t + vh + 2.0 * d.corbel_step;
        } else {
            half_len = std::max(280.0, (z_apex - z1) / p - 40.0);
        }

        const Point s_a(x_mid - half_len, 0.0, zc);
        const Point s_b(x_mid + half_len, 0.0, zc);
        const Point n_a(x_mid - half_len, d.length_y, zc);
        const Point n_b(x_mid + half_len, d.length_y, zc);
        std::vector<Plane> s_cuts =
            (g <= 1) ? make_hijiki_tip_cuts(s_a, s_b, X, z0, hc, 130.0) : std::vector<Plane>{};
        s_cuts.push_back(below_raf_l);
        s_cuts.push_back(below_raf_r);
        std::vector<Plane> n_cuts =
            (g <= 1) ? make_hijiki_tip_cuts(n_a, n_b, X, z0, hc, 130.0) : std::vector<Plane>{};
        n_cuts.push_back(below_raf_l);
        n_cuts.push_back(below_raf_r);

        const size_t g_s = _members.size();
        _members.push_back(make_straight_member(s_a, s_b, t, hc, Z, s_cuts, "log", st_cur));
        const size_t g_n = _members.size();
        _members.push_back(make_straight_member(n_a, n_b, t, hc, Z, n_cuts, "log", st_cur));

        // Interlock heavy longitudinal *Pfetten* purlins at `g == 1` (cantilevered eaves purlins!) and every 2nd gable course!
        if (g == 1 || (g >= 3 && (g % 2) == 1 && half_len > 550.0)) {
            const double xp_l = (g == 1) ? (-x_cor_max) : (x_mid - (z_apex - z1) / p);
            const double xp_r = d.span_x - xp_l;
            const double z_sof = z_apex - p * std::abs(x_mid - xp_l);
            const size_t pl_idx = _members.size();
            _members.push_back(make_beveled_purlin(xp_l, py0, py1, t, z0, z_sof, p, {below_raf_l}, "purlin", st_cur + 1));
            const size_t pr_idx = _members.size();
            _members.push_back(make_beveled_purlin(xp_r, py0, py1, t, z0, z_sof, p, {below_raf_r}, "purlin", st_cur + 1));

            for (size_t gi : {g_s, g_n}) {
                const double gy = (gi == g_s) ? 0.0 : d.length_y;
                add_xy_cross_lap(_members[gi], gy, t, z0, z1, _members[pl_idx], xp_l, t, z0, z_sof + 40.0, zc, true);
                add_xy_cross_lap(_members[gi], gy, t, z0, z1, _members[pr_idx], xp_r, t, z0, z_sof + 40.0, zc, true);
            }
            st_cur += 2;
        } else {
            st_cur += 1;
        }
    }

    // Heavy *Firstpfette* ridge purlin resting on the top gable log course!
    const double z_top_gable = z_eaves_wall + n_gable_courses * hc;
    _members.push_back(make_beveled_purlin(
        x_mid, py0, py1, 1.15 * t, z_top_gable, z_apex, p, {below_raf_l, below_raf_r}, "purlin", st_cur
    ));

    // 3. Wide-eave Alpine *Sparren* rafters (`stage = st_cur + 1`).
    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.span_x + d.eaves_overhang;
    const double raf_w = 90.0;
    const double raf_d = 150.0;
    const double span_y = py1 - py0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (py0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p, "rafter", st_cur + 1
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_apex, -p, "rafter", st_cur + 1
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const StavkirkeFrame& d, double offset_x)
    : WoodSession("nordic_stavkirke_frame") {

    const int n_bays = std::max(2, d.bays);
    const double x_n0 = d.aisle_width;
    const double x_n1 = x_n0 + d.nave_span;
    const double total_w = x_n1 + d.aisle_width;
    const double nave_len = d.nave_span * static_cast<double>(n_bays) / 2.0;
    const double y_n0 = d.aisle_width;
    const double y_n1 = y_n0 + nave_len;
    const double total_y = y_n1 + d.aisle_width;
    const double x_mid = 0.5 * total_w;

    const double z_plinth = 150.0;
    const double z_sill_top = z_plinth + d.sill_depth;
    const double sill_w = 0.88 * d.stave_size;
    const double sill_tail = 420.0;

    // 1. Stone plinths (`stage = 0`) + crossed half-lapped *grunnstokker* ground-sill raft (`stages = 1, 2`).
    for (double cx : {0.0, x_n0, x_n1, total_w}) {
        for (double cy : {0.0, y_n0, y_n1, total_y}) {
            if ((cx == 0.0 || cx == total_w) && (cy > 0.0 && cy < total_y) && (cy != y_n0 && cy != y_n1))
                continue;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_plinth, d.stave_size, 0));
        }
    }

    const std::array<double, 4> sill_ys = {0.0, y_n0, y_n1, total_y};
    const std::array<double, 4> sill_xs = {0.0, x_n0, x_n1, total_w};
    std::vector<size_t> sx_idx;
    std::vector<size_t> sy_idx;
    for (double sy : sill_ys) {
        const bool is_main = (std::abs(sy - y_n0) < 1.0 || std::abs(sy - y_n1) < 1.0);
        const double xa = is_main ? (-sill_tail) : (-0.5 * sill_w);
        const double xb = is_main ? (total_w + sill_tail) : (total_w + 0.5 * sill_w);
        const Point pa(xa, sy, z_plinth + 0.5 * d.sill_depth);
        const Point pb(xb, sy, z_plinth + 0.5 * d.sill_depth);
        sx_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            sill_w,
            d.sill_depth,
            Z,
            is_main ? make_hijiki_tip_cuts(pa, pb, X, z_plinth, d.sill_depth, 220.0) : std::vector<Plane>{},
            "sill",
            1
        ));
    }
    for (double sx : sill_xs) {
        const bool is_main = (std::abs(sx - x_n0) < 1.0 || std::abs(sx - x_n1) < 1.0);
        const double ya = is_main ? (-sill_tail) : (-0.5 * sill_w);
        const double yb = is_main ? (total_y + sill_tail) : (total_y + 0.5 * sill_w);
        const Point pa(sx, ya, z_plinth + 0.5 * d.sill_depth);
        const Point pb(sx, yb, z_plinth + 0.5 * d.sill_depth);
        sy_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            pa,
            pb,
            sill_w,
            d.sill_depth,
            Z,
            is_main ? make_hijiki_tip_cuts(pa, pb, Y, z_plinth, d.sill_depth, 220.0) : std::vector<Plane>{},
            "sill",
            2
        ));
    }
    for (size_t i = 0; i < sx_idx.size(); ++i) {
        for (size_t j = 0; j < sy_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[sx_idx[i]], sill_ys[i], sill_w, z_plinth, z_sill_top,
                _members[sy_idx[j]], sill_xs[j], sill_w, z_plinth, z_sill_top,
                0.5 * (z_plinth + z_sill_top), true
            );
        }
    }

    // 2. Tall continuous central *staver* mast columns + outer ambulatory *svalgang* posts (`stage = 3`).
    const double z_mast_top = d.mast_height;
    const double plate_h = 210.0;
    const double z_stavlegje_bot = z_mast_top - plate_h;
    const double amb_pw = 0.72 * d.stave_size;
    const double z_amb_top = d.aisle_height - 180.0;

    std::vector<double> m_xs;
    std::vector<double> m_ys;
    for (int i = 0; i <= n_bays; ++i)
        m_xs.push_back(x_n0 + d.nave_span * static_cast<double>(i) / static_cast<double>(n_bays));
    for (int j = 0; j <= n_bays; ++j)
        m_ys.push_back(y_n0 + nave_len * static_cast<double>(j) / static_cast<double>(n_bays));

    for (int i = 0; i <= n_bays; ++i) {
        for (int j = 0; j <= n_bays; ++j) {
            if (i > 0 && i < n_bays && j > 0 && j < n_bays)
                continue;
            _members.push_back(make_straight_member(
                Point(m_xs[static_cast<size_t>(i)], m_ys[static_cast<size_t>(j)], z_sill_top),
                Point(m_xs[static_cast<size_t>(i)], m_ys[static_cast<size_t>(j)], z_stavlegje_bot),
                d.stave_size,
                d.stave_size,
                X,
                {},
                "stave",
                3
            ));
        }
    }

    for (double ax : {0.0, x_n0, x_n1, total_w}) {
        for (double ay : {0.0, y_n0, y_n1, total_y}) {
            if (ax > 0.0 && ax < total_w && ay > 0.0 && ay < total_y)
                continue;
            _members.push_back(make_straight_member(
                Point(ax, ay, z_sill_top), Point(ax, ay, z_amb_top), amb_pw, amb_pw, X, {}, "column", 3
            ));
        }
    }

    // 3. Outer ambulatory wall plates (`stages = 4, 5`) + side-aisle pentice roofs (`stage = 6`).
    const double p_aisle = 0.55;
    const double z_pent_eave = z_amb_top + 180.0;
    const double z_pent_in = z_pent_eave + p_aisle * d.aisle_width;
    const Plane below_pent_l = plane_keep_below_xz(0.0, z_pent_eave, p_aisle);
    const Plane below_pent_r = plane_keep_below_xz(total_w, z_pent_eave, -p_aisle);

    std::vector<size_t> ax_idx;
    std::vector<size_t> ay_idx;
    for (double ay : {0.0, total_y}) {
        ax_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(-0.5 * amb_pw, ay, z_amb_top + 90.0),
            Point(total_w + 0.5 * amb_pw, ay, z_amb_top + 90.0),
            amb_pw, 180.0, Z, {below_pent_l, below_pent_r}, "keta", 4
        ));
    }
    for (double ax : {0.0, total_w}) {
        ay_idx.push_back(_members.size());
        const Plane pent_cut = (ax < 1.0) ? below_pent_l : below_pent_r;
        _members.push_back(make_straight_member(
            Point(ax, -0.5 * amb_pw, z_amb_top + 90.0),
            Point(ax, total_y + 0.5 * amb_pw, z_amb_top + 90.0),
            amb_pw, 180.0, Z, {pent_cut}, "keta", 5
        ));
    }
    for (size_t i = 0; i < ax_idx.size(); ++i) {
        for (size_t j = 0; j < ay_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[ax_idx[i]], i == 0 ? 0.0 : total_y, amb_pw, z_amb_top, z_amb_top + 180.0,
                _members[ay_idx[j]], j == 0 ? 0.0 : total_w, amb_pw, z_amb_top, z_amb_top + 180.0,
                z_amb_top + 90.0, true
            );
        }
    }

    // Ambulatory aisle tie beams tying outer ambulatory posts directly into the corner *staver* masts (`stages = 4, 5`).
    for (double ny_p : {y_n0, y_n1}) {
        _members.push_back(make_straight_member(
            Point(0.5 * amb_pw, ny_p, z_amb_top + 90.0),
            Point(x_n0 - 0.5 * d.stave_size, ny_p, z_amb_top + 90.0),
            0.82 * amb_pw, 150.0, Z, {}, "beam", 4
        ));
        _members.push_back(make_straight_member(
            Point(x_n1 + 0.5 * d.stave_size, ny_p, z_amb_top + 90.0),
            Point(total_w - 0.5 * amb_pw, ny_p, z_amb_top + 90.0),
            0.82 * amb_pw, 150.0, Z, {}, "beam", 4
        ));
    }
    for (double nx_p : {x_n0, x_n1}) {
        _members.push_back(make_straight_member(
            Point(nx_p, 0.5 * amb_pw, z_amb_top + 90.0),
            Point(nx_p, y_n0 - 0.5 * d.stave_size, z_amb_top + 90.0),
            0.82 * amb_pw, 150.0, Z, {}, "beam", 5
        ));
        _members.push_back(make_straight_member(
            Point(nx_p, y_n1 + 0.5 * d.stave_size, z_amb_top + 90.0),
            Point(nx_p, total_y - 0.5 * amb_pw, z_amb_top + 90.0),
            0.82 * amb_pw, 150.0, Z, {}, "beam", 5
        ));
    }

    // Longitudinal pentice ledger purlins against the outer mast cheeks (`stage = 5`) + lean-to *svalgang* rafters (`stage = 6`)!
    const double led_w = 105.0;
    const double led_h = 145.0;
    const double x_led_l = x_n0 - 0.5 * d.stave_size - 0.5 * led_w;
    const double x_led_r = x_n1 + 0.5 * d.stave_size + 0.5 * led_w;
    const double z_led_sof = z_pent_eave + p_aisle * x_led_l;
    _members.push_back(make_beveled_purlin(
        x_led_l, y_n0 - 240.0, y_n1 + 240.0, led_w, z_led_sof - led_h, z_led_sof, p_aisle, {below_pent_l}, "purlin", 5
    ));
    _members.push_back(make_beveled_purlin(
        x_led_r, y_n0 - 240.0, y_n1 + 240.0, led_w, z_led_sof - led_h, z_led_sof, p_aisle, {below_pent_r}, "purlin", 5
    ));

    const double py_a0 = y_n0 - 180.0;
    const double py_a1 = y_n1 + 180.0;
    const int n_araf = std::max(4, static_cast<int>(std::round((py_a1 - py_a0) / std::max(300.0, d.rafter_spacing))));
    for (int i = 0; i <= n_araf; ++i) {
        const double yr = py_a0 + (py_a1 - py_a0) * static_cast<double>(i) / static_cast<double>(n_araf);
        _members.push_back(make_sloped_rafter_xz(
            -380.0, x_n0 - 0.5 * d.stave_size - 2.0, yr, 80.0, 120.0, 0.0, z_pent_eave, p_aisle, "rafter", 6
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_n1 + 0.5 * d.stave_size + 2.0, total_w + 380.0, yr, 80.0, 120.0, total_w, z_pent_eave, -p_aisle, "rafter", 6
        ));
    }

    // 4. Clerestory twin *tang* clamping ties (`stages = 7, 8`) + *andreaskors* X-braces (`stages = 8, 9`) + upper *stavlegje* (`stages = 10, 11`).
    const double tang_w = 75.0;
    const double tang_h = 175.0;
    const double z_tang_0 = z_pent_in + 260.0;
    const double z_tang_1 = z_tang_0 + tang_h;
    const double off_t = 0.5 * d.stave_size + 0.5 * tang_w;

    std::vector<std::pair<size_t, double>> tx_arms;
    std::vector<std::pair<size_t, double>> ty_arms;
    for (double ny : {y_n0, y_n1}) {
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            const double yl = ny + sgn * off_t;
            tx_arms.emplace_back(_members.size(), yl);
            _members.push_back(make_straight_member(
                Point(x_n0 - off_t - 120.0, yl, 0.5 * (z_tang_0 + z_tang_1)),
                Point(x_n1 + off_t + 120.0, yl, 0.5 * (z_tang_0 + z_tang_1)),
                tang_w, tang_h, Z, {}, "collar", 7
            ));
        }
    }
    for (double nx_v : {x_n0, x_n1}) {
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            const double xl = nx_v + sgn * off_t;
            ty_arms.emplace_back(_members.size(), xl);
            _members.push_back(make_straight_member(
                Point(xl, y_n0 - off_t - 120.0, 0.5 * (z_tang_0 + z_tang_1)),
                Point(xl, y_n1 + off_t + 120.0, 0.5 * (z_tang_0 + z_tang_1)),
                tang_w, tang_h, Z, {}, "collar", 8
            ));
        }
    }
    for (const std::pair<size_t, double>& tx : tx_arms) {
        for (const std::pair<size_t, double>& ty : ty_arms) {
            add_xy_cross_lap(
                _members[tx.first], tx.second, tang_w, z_tang_0, z_tang_1,
                _members[ty.first], ty.second, tang_w, z_tang_0, z_tang_1,
                0.5 * (z_tang_0 + z_tang_1), true
            );
        }
    }

    // Clerestory *Andreaskors* X-braces between the masts around all 4 nave faces!
    const double z_ak_0 = z_tang_1;
    const double z_ak_1 = z_stavlegje_bot;
    if (z_ak_1 - z_ak_0 > 450.0) {
        for (int i = 0; i < n_bays; ++i) {
            const double xa = m_xs[static_cast<size_t>(i)] + 0.5 * d.stave_size;
            const double xb = m_xs[static_cast<size_t>(i + 1)] - 0.5 * d.stave_size;
            append_andreaskreuz_xz(_members, xa, xb, y_n0, 0.55 * d.stave_size, z_ak_0, z_ak_1, 130.0, -1.0, 8, 9);
            append_andreaskreuz_xz(_members, xa, xb, y_n1, 0.55 * d.stave_size, z_ak_0, z_ak_1, 130.0, 1.0, 8, 9);
        }
        for (int j = 0; j < n_bays; ++j) {
            const double ya = m_ys[static_cast<size_t>(j)] + 0.5 * d.stave_size;
            const double yb = m_ys[static_cast<size_t>(j + 1)] - 0.5 * d.stave_size;
            append_andreaskreuz_yz(_members, x_n0, ya, yb, 0.55 * d.stave_size, z_ak_0, z_ak_1, 130.0, -1.0, 8, 9);
            append_andreaskreuz_yz(_members, x_n1, ya, yb, 0.55 * d.stave_size, z_ak_0, z_ak_1, 130.0, 1.0, 8, 9);
        }
    }

    // Upper *stavlegje* crown plate ring (`stages = 10, 11`), top-beveled under the steep nave rafters!
    const double p_nave = std::max(0.85, d.nave_roof_pitch);
    const double z_nave_apex = z_mast_top + p_nave * (0.5 * d.nave_span);
    const Plane above_mast = Plane::from_point_normal(Point(x_mid, 0.0, z_mast_top), Z);
    const Plane below_nraf_l = plane_keep_below_xz(x_mid, z_nave_apex, p_nave);
    const Plane below_nraf_r = plane_keep_below_xz(x_mid, z_nave_apex, -p_nave);

    std::vector<size_t> ux_idx;
    std::vector<size_t> uy_idx;
    for (double ny : {y_n0, y_n1}) {
        ux_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(x_n0 - 0.5 * d.stave_size - 240.0, ny, z_stavlegje_bot + 0.5 * plate_h),
            Point(x_n1 + 0.5 * d.stave_size + 240.0, ny, z_stavlegje_bot + 0.5 * plate_h),
            d.stave_size, plate_h, Z, {below_nraf_l, below_nraf_r}, "keta", 10
        ));
    }
    for (double nx_v : {x_n0, x_n1}) {
        uy_idx.push_back(_members.size());
        const Plane nraf_cut = (std::abs(nx_v - x_n0) < 1.0) ? below_nraf_l : below_nraf_r;
        _members.push_back(make_straight_member(
            Point(nx_v, y_n0 - 0.5 * d.stave_size - 240.0, z_stavlegje_bot + 0.5 * plate_h),
            Point(nx_v, y_n1 + 0.5 * d.stave_size + 240.0, z_stavlegje_bot + 0.5 * plate_h),
            d.stave_size, plate_h, Z, {nraf_cut}, "keta", 11
        ));
    }
    for (size_t i = 0; i < ux_idx.size(); ++i) {
        for (size_t j = 0; j < uy_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[ux_idx[i]], i == 0 ? y_n0 : y_n1, d.stave_size, z_stavlegje_bot, z_mast_top,
                _members[uy_idx[j]], j == 0 ? x_n0 : x_n1, d.stave_size, z_stavlegje_bot, z_mast_top,
                0.5 * (z_stavlegje_bot + z_mast_top), true
            );
        }
    }

    // 5. Steep Nordic *saksesperrer* scissor-truss rafters crowning the raised nave (`stages = 12..14`)!
    const double ry0 = y_n0 - 450.0;
    const double ry1 = y_n1 + 450.0;
    const double nraf_w = 90.0;
    const double nraf_d = 150.0;
    const int n_nraf = std::max(3, static_cast<int>(std::round((ry1 - ry0 - nraf_w) / std::max(260.0, d.rafter_spacing))));
    for (int i = 0; i <= n_nraf; ++i) {
        const double yr = (ry0 + 0.5 * nraf_w) + (ry1 - ry0 - nraf_w) * static_cast<double>(i) / static_cast<double>(n_nraf);
        _members.push_back(make_sloped_rafter_xz(
            x_n0 - 480.0, x_mid, yr, nraf_w, nraf_d, x_mid, z_nave_apex, p_nave, "rafter", 12
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_n1 + 480.0, yr, nraf_w, nraf_d, x_mid, z_nave_apex, -p_nave, "rafter", 12
        ));
    }

    // Scissor *saksesperrer* diagonal braces at each mast bent (`stages = 13, 14`, clasping front/back of mast stations!).
    for (int j = 0; j <= n_bays; ++j) {
        const double ym = m_ys[static_cast<size_t>(j)];
        const double sc_w = 70.0;
        _members.push_back(make_trimmed_bar_xz(
            Point(x_n0 + 180.0, ym - 0.5 * sc_w - 2.0, z_mast_top),
            Point(x_mid + 0.24 * d.nave_span, ym - 0.5 * sc_w - 2.0, z_mast_top + 0.68 * (z_nave_apex - z_mast_top)),
            sc_w,
            135.0,
            {above_mast, below_nraf_l, below_nraf_r},
            "brace",
            13,
            {Y, -Y}
        ));
        _members.push_back(make_trimmed_bar_xz(
            Point(x_mid - 0.24 * d.nave_span, ym + 0.5 * sc_w + 2.0, z_mast_top + 0.68 * (z_nave_apex - z_mast_top)),
            Point(x_n1 - 180.0, ym + 0.5 * sc_w + 2.0, z_mast_top),
            sc_w,
            135.0,
            {above_mast, below_nraf_l, below_nraf_r},
            "brace",
            14,
            {Y, -Y}
        ));
    }

    shift_x(sill_tail + 120.0 + offset_x);
    draw();
}

FrameGuide::FrameGuide(const GasshoZukuriFrame& d, double offset_x)
    : WoodSession("gassho_zukuri_minka") {

    const int n_bents = std::max(2, d.bents);
    const int n_lofts = std::clamp(d.loft_levels, 1, 3);
    const double p = std::max(1.15, d.sasu_pitch);
    const double x_mid = 0.5 * d.span;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_soseki_top = 150.0;
    const double keta_d = 240.0;
    const double z_col_top = d.ground_height;
    const double z_keta_top = z_col_top + keta_d;
    const double ago = 55.0;
    const double z_hari_seat = z_keta_top - ago;
    const double z_hari_top = z_hari_seat + d.hari_depth;
    const double hari_w = 0.92 * d.column_size;
    const double hari_proj = 480.0;

    // 1. Ground *soseki* plinths (`stage = 0`), outer & central *daikoku-bashira* columns (`stage = 1`), and *chigai-nuki* (`stages = 2, 3`).
    std::vector<PostRef> posts;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        for (double cx : {0.0, x_mid, d.span}) {
            _blocks.push_back(make_soseki_plinth(cx, yc, z_soseki_top, d.column_size, 0));
            const size_t idx_p = _members.size();
            const double top_z = (std::abs(cx - x_mid) < 1.0) ? z_hari_seat : z_col_top;
            _members.push_back(make_straight_member(
                Point(cx, yc, z_soseki_top), Point(cx, yc, top_z), d.column_size, d.column_size, X, {}, "hashira", 1
            ));
            posts.push_back(PostRef{idx_p, cx, yc, d.column_size, d.column_size, z_soseki_top, top_z});
        }
    }

    const double nw = 0.26 * d.column_size;
    const double nh = 0.66 * d.column_size;
    const double n_tail = 0.80 * d.column_size;
    const double z_ashi_y = z_soseki_top + 340.0;
    const double z_ashi_x = z_ashi_y + nh + 24.0;
    const double z_uchi_y = 2050.0;
    const double z_uchi_x = z_uchi_y + nh + 24.0;

    for (double cx : {0.0, x_mid, d.span}) {
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_ashi_y, 2);
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
    }
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        if (b == 0 || b == n_bents - 1)
            append_x_nuki(_members, posts, -n_tail, d.span + n_tail, yc, nw, nh, z_ashi_x, 3);
        append_x_nuki(_members, posts, -n_tail, d.span + n_tail, yc, nw, nh, z_uchi_x, 3);
    }

    // 2. Longitudinal *nokigeta* eave girders (`stage = 4`) + projecting *chōna-bari* tie beams (`stage = 5`).
    const size_t keta_l = _members.size();
    _members.push_back(make_straight_member(
        Point(0.0, y0, z_col_top + 0.5 * keta_d), Point(0.0, y1, z_col_top + 0.5 * keta_d), d.column_size, keta_d, Z, {}, "keta", 4
    ));
    const size_t keta_r = _members.size();
    _members.push_back(make_straight_member(
        Point(d.span, y0, z_col_top + 0.5 * keta_d), Point(d.span, y1, z_col_top + 0.5 * keta_d), d.column_size, keta_d, Z, {}, "keta", 4
    ));

    // Steep *sasu* A-frame geometry seated near the projecting *chōna-bari* ends!
    const double x_sasu_foot_l = -hari_proj + 120.0;
    const double z_sasu_apex = z_hari_top + p * (x_mid - x_sasu_foot_l);
    const double pur_d = 145.0;
    const double z_raf_apex = z_sasu_apex + pur_d * std::sqrt(1.0 + p * p);
    const Plane above_hari = Plane::from_point_normal(Point(x_mid, 0.0, z_hari_top), Z);
    const Plane below_sasu_l = plane_keep_below_xz(x_mid, z_sasu_apex, p);
    const Plane below_sasu_r = plane_keep_below_xz(x_mid, z_sasu_apex, -p);
    const Plane above_sasu_l = plane_keep_above_xz(x_mid, z_sasu_apex, p);
    const Plane above_sasu_r = plane_keep_above_xz(x_mid, z_sasu_apex, -p);
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_raf_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_raf_apex, -p);

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _members[keta_l].subtractions.push_back(make_axis_box_cutter(
            -0.5 * d.column_size - 20.0, 0.5 * d.column_size + 20.0,
            yc - 0.5 * hari_w, yc + 0.5 * hari_w, z_hari_seat, z_keta_top + 20.0
        ));
        _members[keta_r].subtractions.push_back(make_axis_box_cutter(
            d.span - 0.5 * d.column_size - 20.0, d.span + 0.5 * d.column_size + 20.0,
            yc - 0.5 * hari_w, yc + 0.5 * hari_w, z_hari_seat, z_keta_top + 20.0
        ));

        const Point ha(-hari_proj, yc, 0.5 * (z_hari_seat + z_hari_top));
        const Point hb(d.span + hari_proj, yc, 0.5 * (z_hari_seat + z_hari_top));
        std::vector<Plane> h_cuts = make_hijiki_tip_cuts(ha, hb, X, z_hari_seat, d.hari_depth, 180.0);
        h_cuts.push_back(below_raf_l);
        h_cuts.push_back(below_raf_r);
        _members.push_back(make_straight_member(
            ha,
            hb,
            hari_w,
            d.hari_depth,
            Z,
            h_cuts,
            "wagoya_beam",
            5
        ));

        // 3. Monumental ~58-degree *sasu* (`叉首`) A-frame blades (`stage = 6`) meeting at a plumb ridge tenon!
        const Plane keep_l = Plane::from_point_normal(Point(x_mid, yc, 0.0), -X);
        const Plane keep_r = Plane::from_point_normal(Point(x_mid, yc, 0.0), X);
        const Vector ul = Vector(1.0, 0.0, p).normalized();
        const Vector nl = Vector(-p, 0.0, 1.0).normalized();
        const Vector ur = Vector(1.0, 0.0, -p).normalized();
        const Vector nr = Vector(p, 0.0, 1.0).normalized();
        const Point apex_p(x_mid, yc, z_sasu_apex);
        const double run_s = (x_mid - x_sasu_foot_l + 350.0) / ul[0];

        _members.push_back(make_straight_member(
            apex_p - ul * run_s - nl * (0.5 * d.sasu_size),
            apex_p + ul * 180.0 - nl * (0.5 * d.sasu_size),
            d.sasu_size,
            d.sasu_size,
            nl,
            {above_hari, keep_l},
            "cruck",
            6
        ));
        _members.push_back(make_straight_member(
            apex_p - ur * 180.0 - nr * (0.5 * d.sasu_size),
            apex_p + ur * run_s - nr * (0.5 * d.sasu_size),
            d.sasu_size,
            d.sasu_size,
            nr,
            {keep_r, above_hari},
            "cruck",
            6
        ));

        // 4. Multi-loft twin *yanaka-bari* collar ties (`stage = 7`) inside the steep sericulture attic!
        const double yb_w = 80.0;
        const double yb_h = 185.0;
        const double off_yb = 0.5 * d.sasu_size + 0.5 * yb_w;
        for (int lv = 1; lv <= n_lofts; ++lv) {
            const double frac = static_cast<double>(lv) / static_cast<double>(n_lofts + 1);
            const double z_loft = z_hari_top + frac * (z_sasu_apex - z_hari_top - 450.0);
            const double half_x = (z_sasu_apex - (z_loft - 0.5 * yb_h)) / p;
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                _members.push_back(make_straight_member(
                    Point(x_mid - half_x, yc + sgn * off_yb, z_loft),
                    Point(x_mid + half_x, yc + sgn * off_yb, z_loft),
                    yb_w,
                    yb_h,
                    Z,
                    {below_sasu_l, below_sasu_r},
                    "collar",
                    7
                ));
            }
        }
    }

    // Longitudinal attic floorboards (`stage = 8`) resting on the lower *yanaka-bari* loft, clear of the inner *sasu* faces!
    const double z_loft1_top =
        z_hari_top + (1.0 / static_cast<double>(n_lofts + 1)) * (z_sasu_apex - z_hari_top - 450.0) + 92.5;
    const double sasu_horiz_w = d.sasu_size * std::sqrt(1.0 + p * p) / p;
    const double half_l1 = (z_sasu_apex - (z_loft1_top + 50.0)) / p - sasu_horiz_w - 125.0;
    if (half_l1 > 650.0) {
        const int n_planks = 5;
        for (int i = 0; i < n_planks; ++i) {
            const double xp = (x_mid - half_l1) + 2.0 * half_l1 * static_cast<double>(i) / static_cast<double>(n_planks - 1);
            _members.push_back(make_straight_member(
                Point(xp, 0.0, z_loft1_top + 25.0), Point(xp, total_y, z_loft1_top + 25.0), 170.0, 50.0, Z, {}, "engawa_deck", 8
            ));
        }
    }

    // 5. Stepped *yanaka* roof purlins seated on the outer backs of the *sasu* blades (`stage = 9`) + snow rafters (`stage = 10`).
    const int n_pur_side = 4;
    for (int k = 0; k < n_pur_side; ++k) {
        const double f = 0.08 + 0.78 * static_cast<double>(k) / static_cast<double>(n_pur_side - 1);
        const double xl = x_sasu_foot_l + (x_mid - x_sasu_foot_l) * f;
        const double xr = d.span - xl;
        const double zb = z_sasu_apex - p * (x_mid - xl) - 110.0;
        const double zt = z_raf_apex - p * (x_mid - xl) + 110.0;
        _members.push_back(make_wedged_purlin(xl, y0, y1, 140.0, zb, zt, {above_sasu_l, below_raf_l}, "wagoya_purlin", 9));
        _members.push_back(make_wedged_purlin(xr, y0, y1, 140.0, zb, zt, {above_sasu_r, below_raf_r}, "wagoya_purlin", 9));
    }
    _members.push_back(make_wedged_purlin(
        x_mid,
        y0,
        y1,
        160.0,
        z_sasu_apex - 120.0,
        z_raf_apex + 60.0,
        {above_sasu_l, above_sasu_r, below_raf_l, below_raf_r},
        "wagoya_purlin",
        9
    ));

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.span + d.eaves_overhang;
    const double raf_w = 78.0;
    const double raf_d = 115.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_raf_apex, p, "rafter", 10
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_raf_apex, -p, "rafter", 10
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 8: East Asian Monumental & Contemporary CNC Skeleton Frames
// ═══════════════════════════════════════════════════════════════════════════

FrameGuide::FrameGuide(const TailiangPalaceFrame& d, double offset_x)
    : WoodSession("chinese_tailiang_hall") {

    const int n_bents = std::max(2, d.bents);
    const double total_w = 2.0 * d.aisle_span + d.moya_span;
    const double x_il = d.aisle_span;
    const double x_ir = d.aisle_span + d.moya_span;
    const double x_mid = 0.5 * total_w;
    const double x_p2_l = x_il + 0.52 * (x_mid - x_il);
    const double x_p2_r = total_w - x_p2_l;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double p1 = std::max(0.24, d.base_pitch);
    const double p2 = std::max(p1 + 0.10, d.mid_pitch);
    const double p3 = std::max(p2 + 0.12, d.ridge_pitch);

    // Progressive *Juzhe* (`举折`) concave roof elevations at purlin stations `0 -> x_il -> x_p2_l -> x_mid`.
    const double z_sof_0 = d.eaves_height;
    const double z_sof_1 = z_sof_0 + p1 * x_il;
    const double z_sof_2 = z_sof_1 + p2 * (x_p2_l - x_il);
    const double z_apex = z_sof_2 + p3 * (x_mid - x_p2_l);

    const double z_plinth = 160.0;
    const double pur_d = 175.0;
    const double col_yan = 0.90 * d.column_size;
    const double z_yan_top = z_sof_0 - pur_d;
    const double z_liang1_top = z_sof_1 - pur_d;
    const double z_liang1_bot = z_liang1_top - d.beam_depth;
    const double z_jin_top = z_liang1_bot;

    const double z_liang2_top = z_sof_2 - pur_d;
    const double z_liang2_bot = z_liang2_top - 0.88 * d.beam_depth;
    const double z_ji_bot = z_apex - 1.12 * pur_d;

    // 1. Stone *zhuchu* bases (`stage = 0`), outer *yan-zhu* & taller inner *jin-zhu* columns (`stage = 1`),
    //    and longitudinal *lan'e* tie-lintels (`stage = 2`).
    std::vector<PostRef> cols;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _blocks.push_back(make_soseki_plinth(0.0, yc, z_plinth, col_yan, 0));
        _blocks.push_back(make_soseki_plinth(x_il, yc, z_plinth, d.column_size, 0));
        _blocks.push_back(make_soseki_plinth(x_ir, yc, z_plinth, d.column_size, 0));
        _blocks.push_back(make_soseki_plinth(total_w, yc, z_plinth, col_yan, 0));

        const size_t i0 = _members.size();
        _members.push_back(make_straight_member(
            Point(0.0, yc, z_plinth), Point(0.0, yc, z_yan_top), col_yan, col_yan, X, {}, "hashira", 1
        ));
        cols.push_back(PostRef{i0, 0.0, yc, col_yan, col_yan, z_plinth, z_yan_top});

        const size_t i1 = _members.size();
        _members.push_back(make_straight_member(
            Point(x_il, yc, z_plinth), Point(x_il, yc, z_jin_top), d.column_size, d.column_size, X, {}, "hashira", 1
        ));
        cols.push_back(PostRef{i1, x_il, yc, d.column_size, d.column_size, z_plinth, z_jin_top});

        const size_t i2 = _members.size();
        _members.push_back(make_straight_member(
            Point(x_ir, yc, z_plinth), Point(x_ir, yc, z_jin_top), d.column_size, d.column_size, X, {}, "hashira", 1
        ));
        cols.push_back(PostRef{i2, x_ir, yc, d.column_size, d.column_size, z_plinth, z_jin_top});

        const size_t i3 = _members.size();
        _members.push_back(make_straight_member(
            Point(total_w, yc, z_plinth), Point(total_w, yc, z_yan_top), col_yan, col_yan, X, {}, "hashira", 1
        ));
        cols.push_back(PostRef{i3, total_w, yc, col_yan, col_yan, z_plinth, z_yan_top});
    }

    // Penetrating *chuanfang* / *lan'e* ties (`stage = 2`).
    const double lf_w = 0.36 * d.column_size;
    const double lf_h = 0.78 * d.column_size;
    const double lf_tail = 0.85 * d.column_size;
    append_y_nuki(_members, cols, 0.0, -lf_tail, total_y + lf_tail, lf_w, lf_h, z_yan_top - lf_h - 140.0, 2);
    append_y_nuki(_members, cols, total_w, -lf_tail, total_y + lf_tail, lf_w, lf_h, z_yan_top - lf_h - 140.0, 2);
    append_y_nuki(_members, cols, x_il, -lf_tail, total_y + lf_tail, lf_w, lf_h, z_jin_top - lf_h - 160.0, 2);
    append_y_nuki(_members, cols, x_ir, -lf_tail, total_y + lf_tail, lf_w, lf_h, z_jin_top - lf_h - 160.0, 2);

    // 2. Stepped *Tailiang* (`抬梁`) beam pyramid on *Tuofeng* (`驼峰`) camel's-hump bearing cushions (`stages = 3..7`).
    const double bw = 0.84 * d.column_size;
    const double tuo_bot = 1.05 * bw;
    const double tuo_top = 0.82 * bw;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        // Transverse *rufu* aisle tie-beams (`stage = 3`) butting cleanly between outer *yan-zhu* and inner *jin-zhu*.
        const double rufu_h = 0.82 * d.beam_depth;
        const double z_rufu_c = z_yan_top - 0.5 * rufu_h;
        _members.push_back(make_straight_member(
            Point(0.5 * col_yan, yc, z_rufu_c),
            Point(x_il - 0.5 * d.column_size, yc, z_rufu_c),
            0.80 * bw, rufu_h, Z, {}, "wagoya_beam", 3
        ));
        _members.push_back(make_straight_member(
            Point(x_ir + 0.5 * d.column_size, yc, z_rufu_c),
            Point(total_w - 0.5 * col_yan, yc, z_rufu_c),
            0.80 * bw, rufu_h, Z, {}, "wagoya_beam", 3
        ));

        // Tier-1 main *sichuan-fu* beam (`stage = 3`) spanning the tall inner *jin-zhu* columns.
        const Point l1_a(x_il - 0.5 * d.column_size - 180.0, yc, 0.5 * (z_liang1_bot + z_liang1_top));
        const Point l1_b(x_ir + 0.5 * d.column_size + 180.0, yc, 0.5 * (z_liang1_bot + z_liang1_top));
        _members.push_back(make_straight_member(
            l1_a,
            l1_b,
            bw,
            d.beam_depth,
            Z,
            make_hijiki_tip_cuts(l1_a, l1_b, X, z_liang1_bot, d.beam_depth, 160.0),
            "wagoya_beam",
            3
        ));

        // Tier-2 *tuofeng* blocks (`stage = 4`) + *pingliang* upper beam (`stage = 5`).
        _blocks.push_back(make_masu_block(x_p2_l, yc, z_liang1_top, z_liang2_bot, tuo_bot, tuo_top, 4));
        _blocks.push_back(make_masu_block(x_p2_r, yc, z_liang1_top, z_liang2_bot, tuo_bot, tuo_top, 4));

        const Point l2_a(x_p2_l - 0.5 * pur_d - 150.0, yc, 0.5 * (z_liang2_bot + z_liang2_top));
        const Point l2_b(x_p2_r + 0.5 * pur_d + 150.0, yc, 0.5 * (z_liang2_bot + z_liang2_top));
        _members.push_back(make_straight_member(
            l2_a,
            l2_b,
            0.90 * bw,
            z_liang2_top - z_liang2_bot,
            Z,
            make_hijiki_tip_cuts(l2_a, l2_b, X, z_liang2_bot, z_liang2_top - z_liang2_bot, 140.0),
            "wagoya_beam",
            5
        ));

        // Tier-3 central *tuofeng* cushion (`stage = 6`) + *zhuru-zhu* dwarf ridge post (`stage = 7`) + *chashou* inverted-V struts (`stage = 7`).
        const double z_tuo3_top = z_liang2_top + 130.0;
        _blocks.push_back(make_masu_block(x_mid, yc, z_liang2_top, z_tuo3_top, tuo_bot, tuo_top, 6));
        const double zp_w = 0.62 * d.column_size;
        _members.push_back(make_straight_member(
            Point(x_mid, yc, z_tuo3_top), Point(x_mid, yc, z_ji_bot), zp_w, zp_w, X, {}, "wagoya_post", 7
        ));

        const Plane above_l2 = Plane::from_point_normal(Point(x_mid, yc, z_liang2_top), Z);
        const Plane below_ji = Plane::from_point_normal(Point(x_mid, yc, z_ji_bot), -Z);
        const Plane left_zp = Plane::from_point_normal(Point(x_mid - 0.5 * zp_w, yc, 0.0), -X);
        const Plane right_zp = Plane::from_point_normal(Point(x_mid + 0.5 * zp_w, yc, 0.0), X);
        const Plane inner_p2_l = Plane::from_point_normal(Point(x_p2_l + 0.5 * pur_d + 4.0, yc, 0.0), X);
        const Plane inner_p2_r = Plane::from_point_normal(Point(x_p2_r - 0.5 * pur_d - 4.0, yc, 0.0), -X);
        if (z_ji_bot - z_liang2_top > 360.0) {
            _members.push_back(make_trimmed_bar_xz(
                Point(x_p2_l + 0.5 * pur_d + 70.0, yc, z_liang2_top),
                Point(x_mid - 0.5 * zp_w, yc, z_ji_bot - 60.0),
                0.55 * bw,
                120.0,
                {above_l2, below_ji, left_zp, inner_p2_l},
                "strut",
                7,
                {Y, -Y}
            ));
            _members.push_back(make_trimmed_bar_xz(
                Point(x_mid + 0.5 * zp_w, yc, z_ji_bot - 60.0),
                Point(x_p2_r - 0.5 * pur_d - 70.0, yc, z_liang2_top),
                0.55 * bw,
                120.0,
                {above_l2, below_ji, right_zp, inner_p2_r},
                "strut",
                7,
                {Y, -Y}
            ));
        }
    }

    // 3. Stepped *tuan / lin* purlins (`stage = 8`) + three-segment concave *Juzhe* (`举折`) *chuan* rafters (`stage = 9`)!
    // Concave-upward property (`p1 < p2 < p3`): cutting purlin `k` by the shallower outer segment plane guarantees `0.000 mm3` clash with both adjacent rafter tiers!
    const Plane below_l1 = plane_keep_below_xz(0.0, z_sof_0, p1);
    const Plane below_r1 = plane_keep_below_xz(total_w, z_sof_0, -p1);
    const Plane below_l2 = plane_keep_below_xz(x_il, z_sof_1, p2);
    const Plane below_r2 = plane_keep_below_xz(x_ir, z_sof_1, -p2);
    const Plane below_l3 = plane_keep_below_xz(x_mid, z_apex, p3);
    const Plane below_r3 = plane_keep_below_xz(x_mid, z_apex, -p3);

    _members.push_back(make_beveled_purlin(0.0, y0, y1, col_yan, z_yan_top, z_sof_0, p1, {below_l1}, "keta", 8));
    _members.push_back(make_beveled_purlin(total_w, y0, y1, col_yan, z_yan_top, z_sof_0, p1, {below_r1}, "keta", 8));
    _members.push_back(make_beveled_purlin(x_il, y0, y1, pur_d, z_liang1_top, z_sof_1, p1, {below_l1}, "wagoya_purlin", 8));
    _members.push_back(make_beveled_purlin(x_ir, y0, y1, pur_d, z_liang1_top, z_sof_1, p1, {below_r1}, "wagoya_purlin", 8));
    _members.push_back(make_beveled_purlin(x_p2_l, y0, y1, pur_d, z_liang2_top, z_sof_2, p2, {below_l2}, "wagoya_purlin", 8));
    _members.push_back(make_beveled_purlin(x_p2_r, y0, y1, pur_d, z_liang2_top, z_sof_2, p2, {below_r2}, "wagoya_purlin", 8));
    _members.push_back(make_beveled_purlin(
        x_mid, y0, y1, pur_d, z_ji_bot, z_apex, p3, {below_l3, below_r3}, "wagoya_purlin", 8
    ));

    // Flying-eave fascia (*liaoyan-fang* / *kayaoi*) supporting the outer eaves tips.
    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = total_w + d.eaves_overhang;
    _members.push_back(make_beveled_purlin(
        x_eave_l + 115.0,
        y0,
        y1,
        105.0,
        (z_sof_0 + p1 * (x_eave_l + 115.0)) - 120.0,
        z_sof_0 + p1 * (x_eave_l + 115.0),
        p1,
        {below_l1},
        "kayaoi",
        8
    ));
    _members.push_back(make_beveled_purlin(
        x_eave_r - 115.0,
        y0,
        y1,
        105.0,
        (z_sof_0 - p1 * (x_eave_r - 115.0 - total_w)) - 120.0,
        z_sof_0 - p1 * (x_eave_r - 115.0 - total_w),
        p1,
        {below_r1},
        "kayaoi",
        8
    ));

    const double raf_w = 82.0;
    const double raf_d = 115.0;
    const double gap_j = 12.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        // Left 3-segment concave *Juzhe* rafters (`eaves -> jin-zhu -> pingliang -> ridge`).
        _members.push_back(make_sloped_rafter_xz(
            x_eave_l, x_il - gap_j, yr, raf_w, raf_d, 0.0, z_sof_0, p1, "rafter", 9
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_il + gap_j, x_p2_l - gap_j, yr, raf_w, raf_d, x_il, z_sof_1, p2, "rafter", 9
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_p2_l + gap_j, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p3, "rafter", 9
        ));

        // Right 3-segment concave *Juzhe* rafters.
        _members.push_back(make_sloped_rafter_xz(
            x_mid, x_p2_r - gap_j, yr, raf_w, raf_d, x_mid, z_apex, -p3, "rafter", 9
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_p2_r + gap_j, x_ir - gap_j, yr, raf_w, raf_d, x_ir, z_sof_1, -p2, "rafter", 9
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_ir + gap_j, x_eave_r, yr, raf_w, raf_d, total_w, z_sof_0, -p1, "rafter", 9
        ));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const KakezukuriStageFrame& d, double offset_x)
    : WoodSession("kakezukuri_cliff_stage") {

    const int nx = std::max(2, d.bays_x);
    const int ny = std::max(2, d.bays_y);
    const int n_nuki = std::clamp(d.nuki_levels, 2, 5);
    const double total_x = nx * d.bay_x;
    const double total_y = ny * d.bay_y;

    const double soseki_h = 160.0;
    const double keta_d = 240.0;
    const double z_keta_bot = nx * d.slope_drop_per_bay + d.upslope_height;
    const double z_keta_top = z_keta_bot + keta_d;
    const double ago = 50.0;
    const double z_bari_seat = z_keta_top - ago;
    const double z_bari_top = z_bari_seat + d.beam_depth;
    const double plank_t = 48.0;

    // 1. Stepped cliff-slope *soseki* plinths (`stage = 0`) + tall graduated *tsuka-bashira* stilt pillars (`stage = 1`).
    std::vector<PostRef> stilts;
    for (int ix = 0; ix <= nx; ++ix) {
        const double cx = ix * d.bay_x;
        const double z_ground = (nx - ix) * d.slope_drop_per_bay;
        const double z_foot = z_ground + soseki_h;
        for (int iy = 0; iy <= ny; ++iy) {
            const double cy = iy * d.bay_y;
            BlockSpec plinth;
            const double bs = 1.85 * d.column_size;
            const double ts = 1.40 * d.column_size;
            plinth.bottom = Polyline::rectangle(Point(cx - 0.5 * bs, cy - 0.5 * bs, z_ground), X, Y, bs, bs);
            plinth.top = Polyline::rectangle(Point(cx - 0.5 * ts, cy - 0.5 * ts, z_foot), X, Y, ts, ts);
            plinth.family = "soseki";
            plinth.stage = 0;
            _blocks.push_back(plinth);

            const size_t idx_s = _members.size();
            _members.push_back(make_straight_member(
                Point(cx, cy, z_foot), Point(cx, cy, z_keta_bot), d.column_size, d.column_size, X, {}, "hashira", 1
            ));
            stilts.push_back(PostRef{idx_s, cx, cy, d.column_size, d.column_size, z_foot, z_keta_bot});
        }
    }

    // 2. Multi-storey grid-penetrating *nuki* (`貫`) spatial scaffold (`stages = 2, 3`) lacing the cliff-side stilt forest!
    const double nw = 0.26 * d.column_size;
    const double nh = 0.72 * d.column_size;
    const double n_tail = 0.95 * d.column_size;
    const double z_lowest = soseki_h + 520.0;
    const double z_highest = z_keta_bot - 2.0 * nh - 260.0;
    const int total_horizons = std::max(n_nuki, nx + 1);

    for (int h = 0; h < total_horizons; ++h) {
        const double frac = total_horizons > 1
                                ? static_cast<double>(h) / static_cast<double>(total_horizons - 1)
                                : 0.5;
        const double zx = z_lowest + frac * (z_highest - z_lowest);
        const double zy = zx + nh + 26.0;

        // Find leftmost column row `ix_min` where columns already exist below `zx`.
        int ix_min = nx + 1;
        for (int ix = 0; ix <= nx; ++ix) {
            const double z_foot = (nx - ix) * d.slope_drop_per_bay + soseki_h;
            if (zx >= z_foot + 40.0) {
                ix_min = std::min(ix_min, ix);
            }
        }
        if (ix_min <= nx - 1) {
            for (int iy = 0; iy <= ny; ++iy) {
                append_x_nuki(
                    _members,
                    stilts,
                    ix_min * d.bay_x - n_tail,
                    total_x + n_tail,
                    iy * d.bay_y,
                    nw,
                    nh,
                    zx,
                    2
                );
            }
        }
        for (int ix = 0; ix <= nx; ++ix) {
            const double z_foot = (nx - ix) * d.slope_drop_per_bay + soseki_h;
            if (zy >= z_foot + 40.0) {
                append_y_nuki(
                    _members,
                    stilts,
                    ix * d.bay_x,
                    -n_tail,
                    total_y + n_tail,
                    nw,
                    nh,
                    zy,
                    3
                );
            }
        }
    }

    // 3. Longitudinal *keta* stage girders (`stage = 4`) + cantilevered transverse *butai-bari* stage beams (`stage = 5`).
    const double bari_w = 0.88 * d.column_size;
    const double y_stage_0 = -450.0;
    const double y_stage_1 = total_y + 450.0;
    std::vector<size_t> keta_indices;
    for (int ix = 0; ix <= nx; ++ix) {
        const double cx = ix * d.bay_x;
        keta_indices.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(cx, y_stage_0, z_keta_bot + 0.5 * keta_d),
            Point(cx, y_stage_1, z_keta_bot + 0.5 * keta_d),
            d.column_size,
            keta_d,
            Z,
            {},
            "keta",
            4
        ));
    }

    const double x_stage_0 = -350.0;
    const double x_stage_1 = total_x + d.stage_cantilever;
    const int n_bari = 2 * ny;
    for (int j = 0; j <= n_bari; ++j) {
        const double yb = total_y * 0.5 * static_cast<double>(j) / static_cast<double>(ny);
        for (int ix = 0; ix <= nx; ++ix) {
            const double cx = ix * d.bay_x;
            _members[keta_indices[static_cast<size_t>(ix)]].subtractions.push_back(make_axis_box_cutter(
                cx - 0.5 * d.column_size - 20.0,
                cx + 0.5 * d.column_size + 20.0,
                yb - 0.5 * bari_w,
                yb + 0.5 * bari_w,
                z_bari_seat,
                z_keta_top + 20.0
            ));
        }
        const Point pa(x_stage_0, yb, 0.5 * (z_bari_seat + z_bari_top));
        const Point pb(x_stage_1, yb, 0.5 * (z_bari_seat + z_bari_top));
        _members.push_back(make_straight_member(
            pa,
            pb,
            bari_w,
            d.beam_depth,
            Z,
            make_hijiki_tip_cuts(pa, pb, X, z_bari_seat, d.beam_depth, 220.0),
            "wagoya_beam",
            5
        ));
    }

    // 4. Spaced wooden *butai* stage floorboards (`stage = 6`) + *kōran* wooden cliff balustrade (`stages = 7, 8`).
    const double post_koran = 115.0;
    const double clear_x0 = x_stage_0 + 40.0;
    const double clear_x1 = x_stage_1 - post_koran - 30.0;
    const int n_planks = std::max(8, static_cast<int>(std::floor((clear_x1 - clear_x0) / 215.0)));
    const double p_gap = 16.0;
    const double plank_w = (clear_x1 - clear_x0 - (n_planks - 1) * p_gap) / static_cast<double>(n_planks);
    for (int p = 0; p < n_planks; ++p) {
        const double xp = clear_x0 + 0.5 * plank_w + p * (plank_w + p_gap);
        _members.push_back(make_straight_member(
            Point(xp, 0.5 * post_koran + 10.0, z_bari_top + 0.5 * plank_t),
            Point(xp, total_y - 0.5 * post_koran - 10.0, z_bari_top + 0.5 * plank_t),
            plank_w,
            plank_t,
            Z,
            {},
            "engawa_deck",
            6
        ));
    }

    // Perimeter *kōran* railing along the downslope cliff edge (`x_rail = x_stage_1 - 0.5 * post_koran - 10`) and two flanks (`y = 0, total_y`).
    const double x_rail = x_stage_1 - 0.5 * post_koran - 10.0;
    const double z_rail_top = z_bari_top + d.balustrade_height;
    const double rail_h = 85.0;
    for (int iy = 0; iy <= ny; ++iy) {
        _members.push_back(make_straight_member(
            Point(x_rail, iy * d.bay_y, z_bari_top),
            Point(x_rail, iy * d.bay_y, z_rail_top + 90.0),
            post_koran, post_koran, X, {}, "wagoya_post", 7
        ));
    }
    for (int ix = 0; ix <= nx; ++ix) {
        _members.push_back(make_straight_member(
            Point(ix * d.bay_x, 0.0, z_bari_top),
            Point(ix * d.bay_x, 0.0, z_rail_top + 90.0),
            post_koran, post_koran, X, {}, "wagoya_post", 7
        ));
        _members.push_back(make_straight_member(
            Point(ix * d.bay_x, total_y, z_bari_top),
            Point(ix * d.bay_x, total_y, z_rail_top + 90.0),
            post_koran, post_koran, X, {}, "wagoya_post", 7
        ));
    }

    // Horizontal *hirageta* & *kōran-hoko* rails trimmed cleanly between the *kōran* newel posts (`stages = 8, 9`).
    const std::array<double, 2> rail_zs = {z_bari_top + 0.48 * d.balustrade_height, z_rail_top - 0.5 * rail_h};
    for (size_t rz_i = 0; rz_i < rail_zs.size(); ++rz_i) {
        const double z_r = rail_zs[rz_i];
        const int st_r = 8 + static_cast<int>(rz_i);
        for (int iy = 0; iy < ny; ++iy) {
            _members.push_back(make_straight_member(
                Point(x_rail, iy * d.bay_y + 0.5 * post_koran, z_r),
                Point(x_rail, (iy + 1) * d.bay_y - 0.5 * post_koran, z_r),
                0.78 * post_koran, rail_h, Z, {}, "nuki", st_r
            ));
        }
        std::vector<double> side_xs;
        for (int ix = 0; ix <= nx; ++ix)
            side_xs.push_back(ix * d.bay_x);
        side_xs.push_back(x_rail);
        for (size_t s = 0; s + 1 < side_xs.size(); ++s) {
            const double xa = side_xs[s] + 0.5 * post_koran;
            const double xb = side_xs[s + 1] - 0.5 * post_koran;
            if (xb - xa <= 80.0)
                continue;
            _members.push_back(make_straight_member(
                Point(xa, 0.0, z_r), Point(xb, 0.0, z_r), 0.78 * post_koran, rail_h, Z, {}, "nuki", st_r
            ));
            _members.push_back(make_straight_member(
                Point(xa, total_y, z_r), Point(xb, total_y, z_r), 0.78 * post_koran, rail_h, Z, {}, "nuki", st_r
            ));
        }
    }

    shift_x(-x_stage_0 + offset_x);
    draw();
}

FrameGuide::FrameGuide(const CruciformSkeletonFrame& d, double offset_x)
    : WoodSession("cruciform_cluster_skeleton") {

    const int nx = std::max(1, d.bays_x);
    const int ny = std::max(1, d.bays_y);
    const int n_st = std::max(1, d.storeys);
    const double s = d.stem_size;
    const double cw = d.channel_width;
    const double off = 0.5 * cw + 0.5 * s;
    const double cluster_w = 2.0 * s + cw;
    const double total_x = nx * d.bay_x;
    const double total_y = ny * d.bay_y;

    const double z_plinth = 150.0;
    const double z_col_top = z_plinth + n_st * d.storey_height + 240.0;

    // 1. Plinths (`stage = 0`) + four-part cruciform `+` column clusters (`stage = 1`, Kolb 2024 B6.43 Fig. 41).
    for (int ix = 0; ix <= nx; ++ix) {
        for (int iy = 0; iy <= ny; ++iy) {
            const double cx = ix * d.bay_x;
            const double cy = iy * d.bay_y;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_plinth, 0.78 * cluster_w, 0));
            for (int sx = -1; sx <= 1; sx += 2) {
                for (int sy = -1; sy <= 1; sy += 2) {
                    _members.push_back(make_straight_member(
                        Point(cx + sx * off, cy + sy * off, z_plinth),
                        Point(cx + sx * off, cy + sy * off, z_col_top),
                        s,
                        s,
                        X,
                        {},
                        "column",
                        1
                    ));
                }
            }
        }
    }

    // 2. Per storey: central shear bearing blocks (`ways = {X, -X}`), continuous X-beams threading through X-channels (`ways = {X, -X}`),
    //    staggered continuous Y-beams threading through Y-channels (`ways = {Y, -Y}`), and secondary floor ribs (`Kolb` Fig. 41)!
    const double bx0 = -d.cantilever;
    const double bx1 = total_x + d.cantilever;
    const double by0 = -d.cantilever;
    const double by1 = total_y + d.cantilever;
    const double bd = d.beam_depth;
    const double block_h = 160.0;

    for (int lv = 0; lv < n_st; ++lv) {
        const int st_blk = 2 + 4 * lv;
        const int st_xb = 3 + 4 * lv;
        const int st_yb = 4 + 4 * lv;
        const int st_joist = 5 + 4 * lv;

        const double z_y1 = z_plinth + (lv + 1) * d.storey_height;
        const double z_y0 = z_y1 - bd;
        const double z_x1 = z_y0;
        const double z_x0 = z_x1 - bd;

        // Core bearing blocks inside each 4-stem column cluster right beneath the X-beam!
        for (int ix = 0; ix <= nx; ++ix) {
            for (int iy = 0; iy <= ny; ++iy) {
                const double cx = ix * d.bay_x;
                const double cy = iy * d.bay_y;
                MemberSpec blk = make_straight_member(
                    Point(cx - 0.5 * cw, cy, z_x0 - 0.5 * block_h),
                    Point(cx + 0.5 * cw, cy, z_x0 - 0.5 * block_h),
                    cw,
                    block_h,
                    Z,
                    {},
                    "hijiki",
                    st_blk
                );
                blk.ways = {X, -X};
                _members.push_back(blk);
            }
        }

        // Continuous X-beams threading through the X-channel `[cy - 0.5*cw, cy + 0.5*cw]`!
        for (int iy = 0; iy <= ny; ++iy) {
            const double cy = iy * d.bay_y;
            MemberSpec xb = make_straight_member(
                Point(bx0, cy, 0.5 * (z_x0 + z_x1)),
                Point(bx1, cy, 0.5 * (z_x0 + z_x1)),
                cw,
                bd,
                Z,
                {},
                "beam",
                st_xb
            );
            xb.ways = {X, -X};
            _members.push_back(xb);
        }

        // Continuous Y-beams threading through the Y-channel `[cx - 0.5*cw, cx + 0.5*cw]` directly atop the X-beams!
        for (int ix = 0; ix <= nx; ++ix) {
            const double cx = ix * d.bay_x;
            MemberSpec yb = make_straight_member(
                Point(cx, by0, 0.5 * (z_y0 + z_y1)),
                Point(cx, by1, 0.5 * (z_y0 + z_y1)),
                cw,
                bd,
                Z,
                {},
                "beam",
                st_yb
            );
            yb.ways = {Y, -Y};
            _members.push_back(yb);
        }

        // Secondary continuous Y-joists across each bay `[ix * bay_x, (ix + 1) * bay_x]` resting on top of the X-beams (exact match to Kolb Fig. 41!).
        const double clear_bay = d.bay_x - cluster_w;
        const int n_sub = std::max(2, static_cast<int>(std::round(d.bay_x / std::max(600.0, d.joist_spacing))));
        if (clear_bay > 600.0 && n_sub >= 2) {
            for (int ix = 0; ix < nx; ++ix) {
                for (int k = 1; k < n_sub; ++k) {
                    const double xj = ix * d.bay_x + d.bay_x * static_cast<double>(k) / static_cast<double>(n_sub);
                    if (xj < ix * d.bay_x + 0.5 * cluster_w + 80.0 ||
                        xj > (ix + 1) * d.bay_x - 0.5 * cluster_w - 80.0) {
                        continue;
                    }
                    _members.push_back(make_straight_member(
                        Point(xj, by0, 0.5 * (z_y0 + z_y1)),
                        Point(xj, by1, 0.5 * (z_y0 + z_y1)),
                        0.78 * cw,
                        bd,
                        Z,
                        {},
                        "joist",
                        st_joist
                    ));
                }
            }
        }
    }

    shift_x(-bx0 + offset_x);
    draw();
}

FrameGuide::FrameGuide(const ForkedColumnFrame& d, double offset_x)
    : WoodSession("forked_column_skeleton") {

    const int nx = std::max(1, d.bays_x);
    const int ny = std::max(1, d.bays_y);
    const int n_st = std::max(1, d.storeys);
    const double total_x = nx * d.bay_x;
    const double total_y = ny * d.bay_y;

    const double z_plinth = 150.0;
    const double joist_d = 210.0;
    const double z_col_top = z_plinth + n_st * d.storey_height + 180.0;
    const double off_y = 0.5 * d.beam_width + 0.5 * d.cheek_width;
    const double total_col_y = d.beam_width + 2.0 * d.cheek_width;

    // 1. Plinths (`stage = 0`) + twin continuous column cheeks (*Gabelstützen*, Kolb B6.42 & B6.47, `stage = 1`).
    for (int ix = 0; ix <= nx; ++ix) {
        for (int iy = 0; iy <= ny; ++iy) {
            const double cx = ix * d.bay_x;
            const double cy = iy * d.bay_y;
            _blocks.push_back(make_soseki_plinth(cx, cy, z_plinth, std::max(d.cheek_depth, total_col_y) * 0.85, 0));
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                _members.push_back(make_straight_member(
                    Point(cx, cy + sgn * off_y, z_plinth),
                    Point(cx, cy + sgn * off_y, z_col_top),
                    d.cheek_width,
                    d.cheek_depth,
                    X,
                    {},
                    "column",
                    1
                ));
            }
        }
    }

    // 2. Per storey: *Füllholz* infill bearing blocks (`ways = {X, -X}`), diagonal wind bracing,
    //    continuous primary girders threading through the column forks (`ways = {X, -X}`), and secondary floor joists!
    const double bx0 = -d.cantilever;
    const double bx1 = total_x + d.cantilever;

    for (int lv = 0; lv < n_st; ++lv) {
        const int st_infill = 2 + 4 * lv;
        const int st_brace = 3 + 4 * lv;
        const int st_beam = 4 + 4 * lv;
        const int st_joist = 5 + 4 * lv;

        const double z_floor_top = z_plinth + (lv + 1) * d.storey_height;
        const double z_beam_top = z_floor_top - joist_d;
        const double z_beam_bot = z_beam_top - d.beam_depth;
        const double z_prev_beam_top = (lv == 0) ? z_plinth : (z_plinth + lv * d.storey_height - joist_d);

        // Vertical *Füllholz* infill spacer blocks between the twin cheeks (`Kolb` Fig. 36) transferring girder loads in end-grain bearing!
        for (int ix = 0; ix <= nx; ++ix) {
            for (int iy = 0; iy <= ny; ++iy) {
                const double cx = ix * d.bay_x;
                const double cy = iy * d.bay_y;
                MemberSpec infill = make_straight_member(
                    Point(cx, cy, z_prev_beam_top),
                    Point(cx, cy, z_beam_bot),
                    d.beam_width,
                    0.86 * d.cheek_depth,
                    X,
                    {},
                    "post",
                    st_infill
                );
                infill.ways = {X, -X};
                _members.push_back(infill);
            }
        }

        // Diagonal timber wind-bracing struts (`Kolb` B6.20 Fig. 4 item 3.1) in the outer portal bays!
        const double z_brace_bot = (lv == 0) ? z_plinth : (z_plinth + lv * d.storey_height);
        const Plane bot_br = Plane::from_point_normal(Point(0.0, 0.0, z_brace_bot), Z);
        const Plane top_br = Plane::from_point_normal(Point(0.0, 0.0, z_beam_bot), -Z);
        for (double wy : {0.0, total_y}) {
            const double x_a = 0.5 * d.cheek_depth + 40.0;
            const double x_b = d.bay_x - 0.5 * d.cheek_depth - 40.0;
            const Plane left_br = Plane::from_point_normal(Point(0.5 * d.cheek_depth, wy, 0.0), X);
            const Plane right_br = Plane::from_point_normal(Point(d.bay_x - 0.5 * d.cheek_depth, wy, 0.0), -X);
            const bool odd = (lv % 2) == 1;
            MemberSpec br = make_trimmed_bar_xz(
                Point(odd ? x_b : x_a, wy, z_brace_bot),
                Point(odd ? x_a : x_b, wy, z_beam_bot),
                d.beam_width,
                150.0,
                {bot_br, top_br, left_br, right_br},
                "brace",
                st_brace,
                {Y, -Y}
            );
            _members.push_back(br);
        }
        for (double wx : {0.0, total_x}) {
            const double y_a = 0.5 * total_col_y + 20.0;
            const double y_b = d.bay_y - 0.5 * total_col_y - 20.0;
            const Plane front_br = Plane::from_point_normal(Point(wx, 0.5 * total_col_y, 0.0), Y);
            const Plane back_br = Plane::from_point_normal(Point(wx, d.bay_y - 0.5 * total_col_y, 0.0), -Y);
            const bool odd = (lv % 2) == 1;
            MemberSpec br = make_trimmed_bar_yz(
                Point(wx, odd ? y_b : y_a, z_brace_bot),
                Point(wx, odd ? y_a : y_b, z_beam_bot),
                0.75 * d.cheek_depth,
                140.0,
                {bot_br, top_br, front_br, back_br},
                "brace",
                st_brace,
                {X, -X}
            );
            _members.push_back(br);
        }

        // Continuous single-piece primary girders threading straight through the forked column cheeks!
        for (int iy = 0; iy <= ny; ++iy) {
            const double cy = iy * d.bay_y;
            MemberSpec g = make_straight_member(
                Point(bx0, cy, 0.5 * (z_beam_bot + z_beam_top)),
                Point(bx1, cy, 0.5 * (z_beam_bot + z_beam_top)),
                d.beam_width,
                d.beam_depth,
                Z,
                {},
                "beam",
                st_beam
            );
            g.ways = {X, -X};
            _members.push_back(g);
        }

        // Secondary longitudinal floor joists spanning along Y on top of the primary girders (clear of the projecting column cheeks!).
        const int n_j = std::max(2, static_cast<int>(std::round((bx1 - bx0 - 160.0) / std::max(500.0, d.joist_spacing))));
        for (int k = 0; k <= n_j; ++k) {
            const double xj = (bx0 + 80.0) + (bx1 - bx0 - 160.0) * static_cast<double>(k) / static_cast<double>(n_j);
            bool hits_col = false;
            for (int ix = 0; ix <= nx; ++ix) {
                if (std::abs(xj - ix * d.bay_x) < 0.5 * d.cheek_depth + 65.0)
                    hits_col = true;
            }
            if (hits_col)
                continue;
            _members.push_back(make_straight_member(
                Point(xj, -280.0, z_beam_top + 0.5 * joist_d),
                Point(xj, total_y + 280.0, z_beam_top + 0.5 * joist_d),
                110.0,
                joist_d,
                Z,
                {},
                "joist",
                st_joist
            ));
        }
    }

    shift_x(-bx0 + offset_x);
    draw();
}

// ═══════════════════════════════════════════════════════════════════════════
// Group 9: Takenaka Carpentry Tools Museum Masterworks (Kobe)
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// Subtle barrel-entasis (*dōbari* `胴張り`) Tempyō column (`5` stations, flat neck & base so mortises meet plumb cheeks).
MemberSpec make_entasis_column(
    double cx,
    double cy,
    double z_bot,
    double z_top,
    double base_d,
    double swell_ratio,
    int stage
) {
    const double h = z_top - z_bot;
    const std::array<double, 5> fracs = {0.0, 0.22, 0.44, 0.76, 1.0};
    const std::array<double, 5> scales = {1.00, 0.5 * (1.0 + swell_ratio), swell_ratio, 1.00, 0.96};
    std::vector<Polyline> secs;
    secs.reserve(fracs.size());
    for (size_t i = 0; i < fracs.size(); ++i) {
        const double w = base_d * scales[i];
        const double z = z_bot + h * fracs[i];
        secs.push_back(leg_section_xz(cx - 0.5 * w, cx + 0.5 * w, cy, w, z));
    }
    return make_variable_member(secs, {}, "hashira", stage);
}

/// Cambered Tempyō / Kamakura *kōryō* (`虹梁`) rainbow beam in XZ (`7` stations, level end seats + parabolic arch).
MemberSpec make_rainbow_beam_xz(
    double x0,
    double x1,
    double yc,
    double width,
    double z_seat,
    double end_depth,
    double mid_depth,
    double arch_rise,
    const std::vector<Plane>& cuts,
    int stage
) {
    const std::array<double, 7> fracs = {0.0, 0.12, 0.20, 0.50, 0.80, 0.88, 1.0};
    const std::array<double, 7> bot_s = {0.0, 0.32, 0.68, 1.00, 0.68, 0.32, 0.0};
    const std::array<double, 7> top_s = {0.0, 0.62, 1.00, 1.00, 1.00, 0.62, 0.0};
    const double peak_top = z_seat + arch_rise + mid_depth;
    const double end_top = z_seat + end_depth;
    std::vector<Polyline> secs;
    secs.reserve(fracs.size());
    for (size_t i = 0; i < fracs.size(); ++i) {
        const double x = x0 + (x1 - x0) * fracs[i];
        const double zb = z_seat + arch_rise * bot_s[i];
        const double zt = end_top + (peak_top - end_top) * top_s[i];
        secs.push_back(rafter_section_xz(x, yc, width, zb, zt));
    }
    return make_variable_member(secs, cuts, "koryo", stage);
}

/// Sloped rafter in YZ at `x = xr` from `y_a` to `y_b` (`y_a < y_b`) whose soffit lies on `z = z0 + dz_dy * (y - y0)`.
MemberSpec make_sloped_rafter_yz(
    double y_a,
    double y_b,
    double xr,
    double width,
    double depth,
    double y0,
    double z0,
    double dz_dy,
    const std::string& family,
    int stage,
    const std::vector<Plane>& extra_cuts = {}
) {
    const Vector u_tan = Vector(0.0, 1.0, dz_dy).normalized();
    const Vector n_up = Vector(0.0, -dz_dy, 1.0).normalized();
    const Point pa_bot(xr, y_a, z0 + dz_dy * (y_a - y0));
    const Point pb_bot(xr, y_b, z0 + dz_dy * (y_b - y0));
    const double ext = depth * std::abs(dz_dy) + 55.0;
    const Point p_start = pa_bot - u_tan * ext + n_up * (0.5 * depth);
    const Point p_end = pb_bot + u_tan * ext + n_up * (0.5 * depth);
    std::vector<Plane> cuts = {
        Plane::from_point_normal(Point(xr, y_a, 0.0), Y),
        Plane::from_point_normal(Point(xr, y_b, 0.0), -Y),
    };
    for (const Plane& ep : extra_cuts)
        cuts.push_back(ep);
    return make_straight_member(p_start, p_end, width, depth, n_up, cuts, family, stage);
}

/// Appends a four-sided compound-mitered Japanese pagoda hipped skirt roof (`4` corner *sumigi* `隅木` hip rafters + mitered *taruki* jack rafters)
/// rising from outer square `[-r_eave, +r_eave]^2` (`z_eave_sof`) inward at slope `p` to inner collar `[-r_stop, +r_stop]^2`.
void append_pagoda_hip_roof(
    std::vector<MemberSpec>& members,
    double r_eave,
    double r_stop,
    double z_eave_sof,
    double p,
    double raf_w,
    double raf_d,
    double sumigi_w,
    double sumigi_d,
    double spacing,
    int stage_sumigi,
    int stage_rafter
) {
    if (r_eave - r_stop <= 180.0)
        return;

    const double sqrt2 = std::sqrt(2.0);
    const double half_hip_xy = 0.5 * sumigi_w * sqrt2 + 5.0;
    const double dz_sumigi_clear = 0.5 * sumigi_w * p / sqrt2 + 3.0;

    // 1. Four diagonal *sumigi* (`隅木`) hip rafters along `(±1, ±1)` rising at `p / sqrt(2)`.
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            const Vector dir_xy = Vector(static_cast<double>(sx), static_cast<double>(sy), 0.0).normalized();
            const double p_diag = p / sqrt2;
            const Vector u_tan = Vector(dir_xy[0], dir_xy[1], -p_diag).normalized();
            const Vector n_up = Vector(dir_xy[0] * p_diag, dir_xy[1] * p_diag, 1.0).normalized();

            const double s_in = r_stop * sqrt2;
            const double s_out = (r_eave + 90.0) * sqrt2;
            const Point p_in(
                sx * r_stop,
                sy * r_stop,
                z_eave_sof + p * (r_eave - r_stop) + dz_sumigi_clear
            );
            const Point p_out(
                sx * (r_eave + 90.0),
                sy * (r_eave + 90.0),
                z_eave_sof - p * 90.0 + dz_sumigi_clear
            );
            const double ext = sumigi_d * p_diag + 60.0;
            const Plane keep_in = Plane::from_point_normal(Point(sx * r_stop, sy * r_stop, 0.0), dir_xy);
            const Plane keep_out =
                Plane::from_point_normal(Point(sx * (r_eave + 90.0), sy * (r_eave + 90.0), 0.0), -dir_xy);
            (void)s_in;
            (void)s_out;
            members.push_back(make_straight_member(
                p_in - u_tan * ext + n_up * (0.5 * sumigi_d),
                p_out + u_tan * ext + n_up * (0.5 * sumigi_d),
                sumigi_w,
                sumigi_d,
                n_up,
                {keep_in, keep_out},
                "sumigi",
                stage_sumigi
            ));
        }
    }

    // 2. Compound-mitered jack & common *taruki* rafters on all 4 slopes (`-X`, `+X`, `-Y`, `+Y`).
    const double max_u = r_eave - half_hip_xy - 0.5 * raf_w - 135.0;
    if (max_u <= 80.0)
        return;
    const int n_raf = std::max(2, static_cast<int>(std::round((2.0 * max_u) / std::max(200.0, spacing))));

    const Plane hip_nx_a = Plane::from_point_normal(Point(-half_hip_xy, 0.0, 0.0), Vector(-1.0, -1.0, 0.0).normalized());
    const Plane hip_nx_b = Plane::from_point_normal(Point(-half_hip_xy, 0.0, 0.0), Vector(-1.0, 1.0, 0.0).normalized());
    const Plane hip_px_a = Plane::from_point_normal(Point(half_hip_xy, 0.0, 0.0), Vector(1.0, -1.0, 0.0).normalized());
    const Plane hip_px_b = Plane::from_point_normal(Point(half_hip_xy, 0.0, 0.0), Vector(1.0, 1.0, 0.0).normalized());

    const Plane hip_ny_a = Plane::from_point_normal(Point(0.0, -half_hip_xy, 0.0), Vector(-1.0, -1.0, 0.0).normalized());
    const Plane hip_ny_b = Plane::from_point_normal(Point(0.0, -half_hip_xy, 0.0), Vector(1.0, -1.0, 0.0).normalized());
    const Plane hip_py_a = Plane::from_point_normal(Point(0.0, half_hip_xy, 0.0), Vector(-1.0, 1.0, 0.0).normalized());
    const Plane hip_py_b = Plane::from_point_normal(Point(0.0, half_hip_xy, 0.0), Vector(1.0, 1.0, 0.0).normalized());

    for (int i = 0; i <= n_raf; ++i) {
        const double u = -max_u + (2.0 * max_u) * static_cast<double>(i) / static_cast<double>(n_raf);

        // `-X` slope (`x` from `-r_eave` up to `-r_stop`, clipped by `hip_nx_a, hip_nx_b`).
        MemberSpec r_nx = make_sloped_rafter_xz(-r_eave, -r_stop, u, raf_w, raf_d, -r_eave, z_eave_sof, p, "rafter", stage_rafter);
        r_nx.cuts.push_back(hip_nx_a);
        r_nx.cuts.push_back(hip_nx_b);
        members.push_back(r_nx);

        // `+X` slope (`x` from `r_stop` down to `r_eave`, clipped by `hip_px_a, hip_px_b`).
        MemberSpec r_px = make_sloped_rafter_xz(r_stop, r_eave, u, raf_w, raf_d, r_eave, z_eave_sof, -p, "rafter", stage_rafter);
        r_px.cuts.push_back(hip_px_a);
        r_px.cuts.push_back(hip_px_b);
        members.push_back(r_px);

        // `-Y` slope (`y` from `-r_eave` up to `-r_stop`, clipped by `hip_ny_a, hip_ny_b`).
        members.push_back(make_sloped_rafter_yz(
            -r_eave, -r_stop, u, raf_w, raf_d, -r_eave, z_eave_sof, p, "rafter", stage_rafter, {hip_ny_a, hip_ny_b}
        ));

        // `+Y` slope (`y` from `r_stop` down to `r_eave`, clipped by `hip_py_a, hip_py_b`).
        members.push_back(make_sloped_rafter_yz(
            r_stop, r_eave, u, raf_w, raf_d, r_eave, z_eave_sof, -p, "rafter", stage_rafter, {hip_py_a, hip_py_b}
        ));
    }
}

} // namespace

FrameGuide::FrameGuide(const ToshodaijiKondoFrame& d, double offset_x)
    : WoodSession("toshodaiji_kondo_section") {

    const int n_bents = std::max(2, d.bents);
    const double D = d.column_size;
    const double col_g = 0.92 * D;
    const double x_gl = 0.0;
    const double x_ml = d.hisashi_span;
    const double x_mr = d.hisashi_span + d.moya_span;
    const double x_gr = 2.0 * d.hisashi_span + d.moya_span;
    const double x_mid = 0.5 * x_gr;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_soseki = 180.0;
    const double daiwa_h = 110.0;
    const double z_g_top = d.eaves_height - daiwa_h;
    const double z_m_top = d.eaves_height + 640.0;

    // 1. Stepped Nara *soseki* plinths (`stage = 0`) + barrel-entasis (*dōbari* `胴張り`) *gawa-bashira* & *moya-bashira* (`stage = 1`).
    std::vector<PostRef> posts;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        for (double cx : {x_gl, x_ml, x_mr, x_gr}) {
            const bool is_moya = (std::abs(cx - x_ml) < 1.0 || std::abs(cx - x_mr) < 1.0);
            const double cd = is_moya ? D : col_g;
            const double zt = is_moya ? z_m_top : z_g_top;
            _blocks.push_back(make_soseki_plinth(cx, yc, z_soseki, 1.08 * cd, 0));
            const size_t idx_c = _members.size();
            _members.push_back(make_entasis_column(cx, yc, z_soseki, zt, cd, 1.06, 1));
            posts.push_back(PostRef{idx_c, cx, yc, 1.08 * cd, 1.08 * cd, z_soseki, zt});
        }
    }

    // 2. Penetrating *uchinori-nuki* & *kashiranuki* (`stages = 2, 3`) + *daiwa* architraves (`stage = 4`).
    const double nw = 0.28 * D;
    const double nh = 0.66 * D;
    const double n_tail = 0.90 * D;
    const double z_uchi_y = z_g_top - 2.0 * nh - 420.0;
    const double z_kashi_y = z_g_top - nh - 45.0;
    for (double cx : {x_gl, x_gr}) {
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_kashi_y, 3);
    }
    for (double cx : {x_ml, x_mr}) {
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_uchi_y, 2);
        append_y_nuki(_members, posts, cx, -n_tail, total_y + n_tail, nw, nh, z_m_top - nh - 70.0, 3);
    }
    append_x_nuki(_members, posts, -n_tail, x_gr + n_tail, 0.0, nw, nh, z_uchi_y + nh + 24.0, 3);
    append_x_nuki(_members, posts, -n_tail, x_gr + n_tail, total_y, nw, nh, z_uchi_y + nh + 24.0, 3);

    // Continuous *daiwa* (`台輪`) architrave plates atop the outer colonnades (`stage = 4`).
    for (double cx : {x_gl, x_gr}) {
        _members.push_back(make_straight_member(
            Point(cx, y0 + 220.0, z_g_top + 0.5 * daiwa_h),
            Point(cx, y1 - 220.0, z_g_top + 0.5 * daiwa_h),
            1.06 * col_g, daiwa_h, Z, {}, "daiwa", 4
        ));
    }

    // 3. *Tsunagi-kōryō* (`繋虹梁`) aisle rainbow tie-beams (`stage = 4`) & *daikōryō* (`大虹梁`) main sanctuary rainbow beams (`stage = 5`).
    const double z_dk_end = 340.0;
    const double z_dk_mid = 400.0;
    const double z_dk_arch = 110.0;
    const double x_km_l = x_ml + 0.25 * d.moya_span;
    const double x_km_r = x_mr - 0.25 * d.moya_span;
    const double z_dk_shoulder_top = z_m_top + z_dk_arch + z_dk_mid;

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        // Left & right *tsunagi-kōryō* linking outer *gawa-bashira* to inner *moya-bashira*!
        const double z_tk = z_g_top - 360.0;
        _members.push_back(make_rainbow_beam_xz(
            x_gl + 0.54 * col_g, x_ml - 0.54 * D, yc, 0.76 * col_g, z_tk, 230.0, 270.0, 75.0, {}, 4
        ));
        _members.push_back(make_rainbow_beam_xz(
            x_mr + 0.54 * D, x_gr - 0.54 * col_g, yc, 0.76 * col_g, z_tk, 230.0, 270.0, 75.0, {}, 4
        ));

        // Central *daikōryō* (`大虹梁`) seated directly on the tall *moya-bashira* crowns!
        _members.push_back(make_rainbow_beam_xz(
            x_ml - 0.5 * D - 220.0,
            x_mr + 0.5 * D + 220.0,
            yc,
            0.88 * D,
            z_m_top,
            z_dk_end,
            z_dk_mid,
            z_dk_arch,
            {},
            5
        ));
    }

    // 4. Three-step *Wayō mitesaki* (`三手先`) bracket complex pierced by diagonal *odaruki* (`尾垂木`) tail rafters (`stages = 5..10`)!
    const double masu_h = 95.0;
    const double hij_h = 120.0;
    const double tier_dz = masu_h + hij_h;
    const double step_s = 340.0;
    const double arm_w = 0.36 * D;
    const double z_d0 = d.eaves_height;

    const double p_od = 0.27;
    const double od_d = 140.0;
    const double u_piv = 2.0 * step_s;
    const double z_piv = z_d0 + 2.0 * tier_dz + masu_h;
    const double z_piv_od = z_piv + p_od * (0.72 * arm_w) + 2.0;
    const double u_maru = 2.95 * step_s;
    const double z_od_at_maru = z_piv_od - p_od * (u_maru - u_piv) + od_d * std::sqrt(1.0 + p_od * p_od);

    for (double sgn_out : {-1.0, 1.0}) {
        const double x_col = (sgn_out < 0.0) ? x_gl : x_gr;
        for (int b = 0; b < n_bents; ++b) {
            const double yc = b * d.bay_spacing;

            // Step 1 (`degumi`, `stages = 5, 6`): `daito` on `daiwa` + cross-lapped X/Y `ohijiki`.
            _blocks.push_back(make_masu_block(x_col, yc, z_d0, z_d0 + masu_h, 0.92 * col_g, 1.08 * col_g, 5));
            const Point x1_a(x_col - step_s - 125.0, yc, z_d0 + masu_h + 0.5 * hij_h);
            const Point x1_b(x_col + step_s + 125.0, yc, z_d0 + masu_h + 0.5 * hij_h);
            const size_t i_x1 = _members.size();
            _members.push_back(make_straight_member(
                x1_a, x1_b, arm_w, hij_h, Z, make_hijiki_tip_cuts(x1_a, x1_b, X, z_d0 + masu_h, hij_h, 95.0), "hijiki", 6
            ));
            const Point y1_a(x_col, yc - step_s - 125.0, z_d0 + masu_h + 0.5 * hij_h);
            const Point y1_b(x_col, yc + step_s + 125.0, z_d0 + masu_h + 0.5 * hij_h);
            const size_t i_y1 = _members.size();
            _members.push_back(make_straight_member(
                y1_a, y1_b, arm_w, hij_h, Z, make_hijiki_tip_cuts(y1_a, y1_b, Y, z_d0 + masu_h, hij_h, 95.0), "hijiki", 6
            ));
            add_xy_cross_lap(
                _members[i_x1], yc, arm_w, z_d0 + masu_h, z_d0 + tier_dz,
                _members[i_y1], x_col, arm_w, z_d0 + masu_h, z_d0 + tier_dz,
                z_d0 + masu_h + 0.5 * hij_h, true
            );

            // Step 2 (`futatesaki`, `stages = 7, 8`): `makito` cushions + outward-stepping X/Y `hijiki`.
            const double z_t2 = z_d0 + tier_dz;
            for (double dx : {-step_s, 0.0, step_s}) {
                _blocks.push_back(make_masu_block(x_col + dx, yc, z_t2, z_t2 + masu_h, 1.15 * arm_w, 1.38 * arm_w, 7));
            }
            const double xa_2 = std::min(x_col + sgn_out * (2.0 * step_s + 125.0), x_col - sgn_out * (step_s + 125.0));
            const double xb_2 = std::max(x_col + sgn_out * (2.0 * step_s + 125.0), x_col - sgn_out * (step_s + 125.0));
            const Point p2_a(xa_2, yc, z_t2 + masu_h + 0.5 * hij_h);
            const Point p2_b(xb_2, yc, z_t2 + masu_h + 0.5 * hij_h);
            const size_t i_x2 = _members.size();
            _members.push_back(make_straight_member(
                p2_a, p2_b, arm_w, hij_h, Z, make_hijiki_tip_cuts(p2_a, p2_b, X, z_t2 + masu_h, hij_h, 95.0), "hijiki", 8
            ));
            const double x_s1_out = x_col + sgn_out * step_s;
            const Point py2_a(x_s1_out, yc - step_s - 140.0, z_t2 + masu_h + 0.5 * hij_h);
            const Point py2_b(x_s1_out, yc + step_s + 140.0, z_t2 + masu_h + 0.5 * hij_h);
            const size_t i_y2 = _members.size();
            _members.push_back(make_straight_member(
                py2_a, py2_b, arm_w, hij_h, Z, make_hijiki_tip_cuts(py2_a, py2_b, Y, z_t2 + masu_h, hij_h, 95.0), "hijiki", 8
            ));
            add_xy_cross_lap(
                _members[i_x2], yc, arm_w, z_t2 + masu_h, z_d0 + 2.0 * tier_dz,
                _members[i_y2], x_s1_out, arm_w, z_t2 + masu_h, z_d0 + 2.0 * tier_dz,
                z_t2 + masu_h + 0.5 * hij_h, true
            );

            // Step 3 (`mitesaki`, `stages = 9, 10`): `makito` fulcrum at `2 * step_s` + diagonal *odaruki* (`尾垂木`) tail rafter!
            const double x_piv = x_col + sgn_out * u_piv;
            _blocks.push_back(make_masu_block(
                x_piv, yc, z_d0 + 2.0 * tier_dz, z_piv, 1.15 * arm_w, 1.38 * arm_w, 9
            ));

            const double x_od_out = x_col + sgn_out * (u_maru + 160.0);
            const double x_od_in = x_col - sgn_out * (0.58 * d.hisashi_span);
            const double xa_od = std::min(x_od_out, x_od_in);
            const double xb_od = std::max(x_od_out, x_od_in);
            _members.push_back(make_sloped_rafter_xz(
                xa_od, xb_od, yc, 0.92 * arm_w, od_d, x_piv, z_piv_od, -sgn_out * p_od, "odaruki", 10
            ));
        }
    }

    // 5. Solid Tempyō *ita-kaerumata* (`板蟇股`) frog-leg struts + upper *nijū-kōryō* (`二重虹梁`) + ridge king-strut (`stages = 9..11`).
    const double p_roof = std::max(0.32, d.roof_pitch);
    const double p_ji = 0.24;
    const double p_hien = 0.14;
    const double z_maru_sof = z_od_at_maru + 150.0;
    const double z_hisashi_sof = z_maru_sof + p_ji * (d.hisashi_span + u_maru);
    const double z_apex = z_hisashi_sof + p_roof * (0.5 * d.moya_span);

    const double z_nk_seat = z_dk_shoulder_top + 280.0;
    const double z_nk_end = 250.0;
    const double z_nk_mid = 295.0;
    const double z_nk_arch = 70.0;
    const double z_nk_mid_top = z_nk_seat + z_nk_arch + z_nk_mid;
    const double pur_d = 185.0;
    const double z_munagi_bot = std::max(z_nk_mid_top + 240.0, z_apex - 1.15 * pur_d);

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        // Solid sculpted Tempyō *ita-kaerumata* (`板蟇股`) board struts on `daikōryō` shoulders (`stage = 9`).
        for (double xk : {x_km_l, x_km_r}) {
            std::vector<Polyline> km_secs = {
                leg_section_xz(xk - 240.0, xk + 240.0, yc, 0.56 * D, z_dk_shoulder_top),
                leg_section_xz(xk - 195.0, xk + 195.0, yc, 0.54 * D, z_dk_shoulder_top + 0.55 * (z_nk_seat - z_dk_shoulder_top)),
                leg_section_xz(xk - 135.0, xk + 135.0, yc, 0.52 * D, z_nk_seat),
            };
            _members.push_back(make_variable_member(km_secs, {}, "kaerumata", 9));
        }

        // Upper *nijū-kōryō* (`二重虹梁`, `stage = 10`).
        _members.push_back(make_rainbow_beam_xz(
            x_km_l - 280.0, x_km_r + 280.0, yc, 0.74 * D, z_nk_seat, z_nk_end, z_nk_mid, z_nk_arch, {}, 10
        ));

        // Central Tempyō *ita-kaerumata* king-strut (`stage = 11`) under *munagi*.
        std::vector<Polyline> top_km = {
            leg_section_xz(x_mid - 230.0, x_mid + 230.0, yc, 0.52 * D, z_nk_mid_top),
            leg_section_xz(x_mid - 140.0, x_mid + 140.0, yc, 0.48 * D, z_munagi_bot),
        };
        _members.push_back(make_variable_member(top_km, {}, "kaerumata", 11));
    }

    // 6. Eaves *marugeta*, *hisashi* & *moya* purlins (`stage = 12`) + two-tier *fukudaruki* (`ji-daruki` + `hien-daruki`) & upper *moya* rafters (`stages = 13..15`).
    const Plane below_ji_l = plane_keep_below_xz(-u_maru, z_maru_sof, p_ji);
    const Plane below_ji_r = plane_keep_below_xz(x_gr + u_maru, z_maru_sof, -p_ji);
    const Plane below_moya_l = plane_keep_below_xz(x_mid, z_apex, p_roof);
    const Plane below_moya_r = plane_keep_below_xz(x_mid, z_apex, -p_roof);

    // Outer *marugeta* (`丸桁`) resting on the projecting *odaruki* noses!
    const Plane above_od_l = plane_keep_above_xz(-u_piv, z_piv_od + od_d * std::sqrt(1.0 + p_od * p_od), p_od);
    const Plane above_od_r = plane_keep_above_xz(x_gr + u_piv, z_piv_od + od_d * std::sqrt(1.0 + p_od * p_od), -p_od);
    _members.push_back(make_wedged_purlin(
        -u_maru, y0, y1, 195.0, z_od_at_maru - 90.0, z_maru_sof + 60.0, {above_od_l, below_ji_l}, "keta", 12
    ));
    _members.push_back(make_wedged_purlin(
        x_gr + u_maru, y0, y1, 195.0, z_od_at_maru - 90.0, z_maru_sof + 60.0, {above_od_r, below_ji_r}, "keta", 12
    ));

    // Inner *moya* purlins (`x_ml`, `x_mr`) & *munagi* ridgepole (`x_mid`).
    _members.push_back(make_beveled_purlin(
        x_ml, y0, y1, pur_d, z_hisashi_sof - pur_d, z_hisashi_sof, p_ji, {below_ji_l, below_moya_l}, "wagoya_purlin", 12
    ));
    _members.push_back(make_beveled_purlin(
        x_mr, y0, y1, pur_d, z_hisashi_sof - pur_d, z_hisashi_sof, p_ji, {below_ji_r, below_moya_r}, "wagoya_purlin", 12
    ));
    _members.push_back(make_beveled_purlin(
        x_mid, y0, y1, 1.12 * pur_d, z_munagi_bot, z_apex, p_roof, {below_moya_l, below_moya_r}, "wagoya_purlin", 12
    ));

    const double raf_w = 82.0;
    const double raf_d = 108.0;
    const double dz_ji = raf_d * std::sqrt(1.0 + p_ji * p_ji);
    const double u_ji_out = u_maru + 0.52 * (d.eave_overhang - u_maru);
    const double u_kioi = u_ji_out - 95.0;
    const double z_kioi_bot = z_maru_sof - p_ji * (u_kioi - u_maru) + dz_ji;
    const double z_hien_kioi = z_kioi_bot + 78.0;

    const Plane above_ji_l = plane_keep_above_xz(-u_maru, z_maru_sof + dz_ji, p_ji);
    const Plane above_ji_r = plane_keep_above_xz(x_gr + u_maru, z_maru_sof + dz_ji, -p_ji);
    const Plane below_hien_l = plane_keep_below_xz(-u_kioi, z_hien_kioi, p_hien);
    const Plane below_hien_r = plane_keep_below_xz(x_gr + u_kioi, z_hien_kioi, -p_hien);

    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        // Lower *ji-daruki* rafters across *hisashi* & inner eaves (`stage = 13`).
        _members.push_back(make_sloped_rafter_xz(-u_ji_out, x_ml - 14.0, yr, raf_w, raf_d, -u_maru, z_maru_sof, p_ji, "rafter", 13));
        _members.push_back(make_sloped_rafter_xz(x_mr + 14.0, x_gr + u_ji_out, yr, raf_w, raf_d, x_gr + u_maru, z_maru_sof, -p_ji, "rafter", 13));

        // Upper *moya* sanctuary rafters (`stage = 13`).
        _members.push_back(make_sloped_rafter_xz(x_ml + 14.0, x_mid, yr, raf_w, 1.08 * raf_d, x_mid, z_apex, p_roof, "rafter", 13));
        _members.push_back(make_sloped_rafter_xz(x_mid, x_mr - 14.0, yr, raf_w, 1.08 * raf_d, x_mid, z_apex, -p_roof, "rafter", 13));
    }

    // *Kioi* fascia battens (`stage = 14`) + flying *hien-daruki* outer rafters (`stage = 15`)!
    _members.push_back(make_wedged_purlin(
        -u_kioi, y0, y1, 125.0, z_kioi_bot - 70.0, z_hien_kioi + 70.0, {above_ji_l, below_hien_l}, "kayaoi", 14
    ));
    _members.push_back(make_wedged_purlin(
        x_gr + u_kioi, y0, y1, 125.0, z_kioi_bot - 70.0, z_hien_kioi + 70.0, {above_ji_r, below_hien_r}, "kayaoi", 14
    ));

    const double u_hien_in = u_maru + 80.0;
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(
            -d.eave_overhang, -u_hien_in, yr, raf_w, 0.95 * raf_d, -u_kioi, z_hien_kioi, p_hien, "rafter", 15
        ));
        _members.push_back(make_sloped_rafter_xz(
            x_gr + u_hien_in, x_gr + d.eave_overhang, yr, raf_w, 0.95 * raf_d, x_gr + u_kioi, z_hien_kioi, -p_hien, "rafter", 15
        ));
    }

    shift_x(d.eave_overhang + offset_x);
    draw();
}

FrameGuide::FrameGuide(const DaibutsuyoFrame& d, double offset_x)
    : WoodSession("daibutsuyo_sashihijiki_hall") {

    const int n_bents = std::max(2, d.bents);
    const int n_st = std::clamp(d.sashi_tiers, 3, 6);
    const double D = d.column_size;
    const double p = std::max(0.28, d.roof_pitch);

    const double x_0 = 0.0;
    const double x_1 = d.aisle_span;
    const double x_2 = d.aisle_span + d.moya_span;
    const double x_3 = 2.0 * d.aisle_span + d.moya_span;
    const double x_mid = 0.5 * x_3;
    const double total_y = (n_bents - 1) * d.bay_spacing;
    const double y0 = -d.gable_overhang;
    const double y1 = total_y + d.gable_overhang;

    const double z_soseki = 200.0;
    const double h_arm = 130.0;
    const double h_blk = 95.0;
    const double dz_t = h_arm + h_blk;

    // Outer eaves purlin sits on top of the `n_st`-th *sashi-hijiki* tier at `u_eave_pur`!
    const double u_eave_pur = 0.5 * D + n_st * d.step_proj - 0.38 * d.step_proj;
    const double z_outer_col_top = d.column_height;
    const double z_sashi_base = z_outer_col_top - n_st * dz_t - 50.0;
    const double z_top_arm_top = z_sashi_base + (n_st - 1) * dz_t + h_arm;
    const double pur_d = 195.0;
    const double z_sof_eave_pur = z_top_arm_top + pur_d;
    const double z_sof_x0 = z_sof_eave_pur + p * u_eave_pur;
    const double z_sof_x1 = z_sof_x0 + p * d.aisle_span;
    const double z_apex = z_sof_x1 + p * (0.5 * d.moya_span);
    const double z_inner_col_top = z_sof_x1 - pur_d;

    // 1. Monumental *soseki* plinths (`stage = 0`) + full-height uninterrupted *Daibutsuyō* column trunks (`stage = 1`).
    std::vector<PostRef> cols;
    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        for (double cx : {x_0, x_1, x_2, x_3}) {
            const bool is_inner = (std::abs(cx - x_1) < 1.0 || std::abs(cx - x_2) < 1.0);
            const double zt = is_inner ? z_inner_col_top : z_outer_col_top;
            _blocks.push_back(make_soseki_plinth(cx, yc, z_soseki, 1.15 * D, 0));
            const size_t idx_c = _members.size();
            _members.push_back(make_straight_member(
                Point(cx, yc, z_soseki), Point(cx, yc, zt), D, D, X, {}, "hashira", 1
            ));
            cols.push_back(PostRef{idx_c, cx, yc, D, D, z_soseki, zt});
        }
    }

    // 2. Multi-horizon orthogonal *Daibutsuyō nuki* (`貫`) grid piercing all column intersections (`stages = 2, 3`).
    const double nw = 0.28 * D;
    const double nh = 0.68 * D;
    const double n_tail = 1.15 * D;
    const std::array<double, 3> nuki_fracs = {0.16, 0.46, 0.76};
    for (double f : nuki_fracs) {
        const double zy = z_soseki + f * (z_sashi_base - 2.0 * nh - 160.0 - z_soseki);
        const double zx = zy + nh + 26.0;
        for (double cx : {x_0, x_1, x_2, x_3}) {
            append_y_nuki(_members, cols, cx, -n_tail, total_y + n_tail, nw, nh, zy, 2);
        }
        for (int b = 0; b < n_bents; ++b) {
            append_x_nuki(_members, cols, -n_tail, x_3 + n_tail, b * d.bay_spacing, nw, nh, zx, 3);
        }
    }
    // Upper longitudinal *hishū-nuki* tying the tall inner *moya* columns high in the open hall!
    append_y_nuki(_members, cols, x_1, -n_tail, total_y + n_tail, nw, nh, z_inner_col_top - nh - 240.0, 2);
    append_y_nuki(_members, cols, x_2, -n_tail, total_y + n_tail, nw, nh, z_inner_col_top - nh - 240.0, 2);

    // 3. `n_st` stacked tiers of *sashi-hijiki* (`挿肘木`) mortised straight through the outer column trunks (`ways = {X, -X}`),
    //    interleaved with *makito* cushions and continuous longitudinal *tōri-hijiki* (`通し肘木`) tie-bars!
    const double w_arm = 0.34 * D;
    for (int t = 0; t < n_st; ++t) {
        const double za0 = z_sashi_base + t * dz_t;
        const double za1 = za0 + h_arm;
        const int st_arm = 4 + 2 * t;
        const int st_blk = 5 + 2 * t;

        for (double sgn_out : {-1.0, 1.0}) {
            const double x_col = (sgn_out < 0.0) ? x_0 : x_3;
            const double u_out = 0.5 * D + (t + 1) * d.step_proj;
            const double u_in = 0.5 * D + std::min((t + 1) * 0.52 * d.step_proj, 0.42 * d.aisle_span);

            for (int b = 0; b < n_bents; ++b) {
                const double yc = b * d.bay_spacing;
                // Cut rectangular through-mortise straight through the column shaft!
                for (const PostRef& pr : cols) {
                    if (std::abs(pr.cx - x_col) < 1.0 && std::abs(pr.cy - yc) < 1.0) {
                        _members[pr.member_idx].subtractions.push_back(make_axis_box_cutter(
                            x_col - 0.5 * D - 25.0,
                            x_col + 0.5 * D + 25.0,
                            yc - 0.5 * w_arm,
                            yc + 0.5 * w_arm,
                            za0,
                            za1
                        ));
                    }
                }

                const double xa = std::min(x_col + sgn_out * u_out, x_col - sgn_out * u_in);
                const double xb = std::max(x_col + sgn_out * u_out, x_col - sgn_out * u_in);
                const Point pa(xa, yc, 0.5 * (za0 + za1));
                const Point pb(xb, yc, 0.5 * (za0 + za1));
                MemberSpec sashi = make_straight_member(
                    pa,
                    pb,
                    w_arm,
                    h_arm,
                    Z,
                    make_hijiki_tip_cuts(pa, pb, X, za0, h_arm, 95.0),
                    "hijiki",
                    st_arm
                );
                sashi.ways = {X, -X};
                _members.push_back(sashi);

                // Bearing *makito* cushions between tier `t` and tier `t + 1` (`t < n_st - 1`).
                if (t + 1 < n_st) {
                    for (int k = 1; k <= t; ++k) {
                        const double x_mk = x_col + sgn_out * (0.5 * D + k * d.step_proj - 0.38 * d.step_proj);
                        _blocks.push_back(make_masu_block(x_mk, yc, za1, za1 + h_blk, 1.12 * w_arm, 1.32 * w_arm, st_blk));
                    }
                    const double x_in_mk = x_col - sgn_out * (u_in - 0.38 * d.step_proj);
                    if (std::abs(x_in_mk - x_col) > 0.5 * D + 90.0) {
                        _blocks.push_back(make_masu_block(x_in_mk, yc, za1, za1 + h_blk, 1.12 * w_arm, 1.32 * w_arm, st_blk));
                    }
                }
            }

            // Continuous longitudinal *tōri-hijiki* (`通し肘木`) running from `y0` to `y1` across the outer tip of tier `t` (`t < n_st - 1`)!
            if (t + 1 < n_st) {
                const double x_tori = x_col + sgn_out * (u_out - 0.38 * d.step_proj);
                _members.push_back(make_straight_member(
                    Point(x_tori, y0 + 180.0, za1 + 0.5 * h_blk),
                    Point(x_tori, y1 - 180.0, za1 + 0.5 * h_blk),
                    120.0,
                    h_blk,
                    Z,
                    {},
                    "hijiki",
                    st_blk
                ));
            }
        }
    }

    // 4. Stacked *Daibutsuyō kōryō* (`大虹梁` & `二重虹梁`) rainbow beams + *taiko-dzuka* (`大瓶束`) bottle struts in the open *moya* (`stages = st_moya..`)!
    const int st_moya = 4 + 2 * n_st;
    const double z_k1_seat = z_inner_col_top - 680.0;
    const double z_k1_end = 330.0;
    const double z_k1_mid = 390.0;
    const double z_k1_arch = 95.0;
    const double x_td_l = x_1 + 0.25 * d.moya_span;
    const double x_td_r = x_2 - 0.25 * d.moya_span;
    const double z_k1_td_top = z_k1_seat + z_k1_arch + z_k1_mid;
    const double z_k2_seat = z_k1_td_top + 380.0;
    const double z_k2_mid_top = z_k2_seat + 70.0 + 280.0;
    const double z_munagi_bot = std::max(z_k2_mid_top + 220.0, z_apex - 1.15 * pur_d);

    for (int b = 0; b < n_bents; ++b) {
        const double yc = b * d.bay_spacing;
        _members.push_back(make_rainbow_beam_xz(
            x_1 + 0.5 * D + 4.0, x_2 - 0.5 * D - 4.0, yc, 0.84 * D, z_k1_seat, z_k1_end, z_k1_mid, z_k1_arch, {}, st_moya
        ));

        for (double xt : {x_td_l, x_td_r}) {
            std::vector<Polyline> td_secs = {
                leg_section_xz(xt - 135.0, xt + 135.0, yc, 270.0, z_k1_td_top + 4.0),
                leg_section_xz(xt - 155.0, xt + 155.0, yc, 310.0, 0.5 * (z_k1_td_top + z_k2_seat)),
                leg_section_xz(xt - 125.0, xt + 125.0, yc, 250.0, z_k2_seat),
            };
            _members.push_back(make_variable_member(td_secs, {}, "kaerumata", st_moya + 1));
        }

        _members.push_back(make_rainbow_beam_xz(
            x_td_l - 260.0, x_td_r + 260.0, yc, 0.72 * D, z_k2_seat, 235.0, 280.0, 70.0, {}, st_moya + 2
        ));

        std::vector<Polyline> king_secs = {
            leg_section_xz(x_mid - 140.0, x_mid + 140.0, yc, 280.0, z_k2_mid_top + 4.0),
            leg_section_xz(x_mid - 160.0, x_mid + 160.0, yc, 320.0, 0.5 * (z_k2_mid_top + z_munagi_bot)),
            leg_section_xz(x_mid - 125.0, x_mid + 125.0, yc, 250.0, z_munagi_bot),
        };
        _members.push_back(make_variable_member(king_secs, {}, "kaerumata", st_moya + 3));
    }

    // 5. Eaves *gawa-geta*, column-top & intermediate purlins (`stage = st_moya + 4`) + continuous exposed *taruki* rafters (`stage = st_moya + 5`)!
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);
    const int st_pur = st_moya + 4;

    _members.push_back(make_beveled_purlin(-u_eave_pur, y0, y1, pur_d, z_top_arm_top, z_sof_eave_pur, p, {below_raf_l}, "keta", st_pur));
    _members.push_back(make_beveled_purlin(x_3 + u_eave_pur, y0, y1, pur_d, z_top_arm_top, z_sof_eave_pur, p, {below_raf_r}, "keta", st_pur));
    _members.push_back(make_beveled_purlin(x_0, y0, y1, 0.92 * D, z_outer_col_top, z_sof_x0, p, {below_raf_l}, "keta", st_pur));
    _members.push_back(make_beveled_purlin(x_3, y0, y1, 0.92 * D, z_outer_col_top, z_sof_x0, p, {below_raf_r}, "keta", st_pur));
    _members.push_back(make_beveled_purlin(x_1, y0, y1, 0.92 * D, z_inner_col_top, z_sof_x1, p, {below_raf_l}, "wagoya_purlin", st_pur));
    _members.push_back(make_beveled_purlin(x_2, y0, y1, 0.92 * D, z_inner_col_top, z_sof_x1, p, {below_raf_r}, "wagoya_purlin", st_pur));
    _members.push_back(make_beveled_purlin(x_mid, y0, y1, 1.12 * pur_d, z_munagi_bot, z_apex, p, {below_raf_l, below_raf_r}, "wagoya_purlin", st_pur));

    const double x_eave_l = -(u_eave_pur + 520.0);
    const double x_eave_r = x_3 + u_eave_pur + 520.0;
    const double raf_w = 86.0;
    const double raf_d = 128.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(2, static_cast<int>(std::round(span_y / std::max(220.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p, "rafter", st_pur + 1));
        _members.push_back(make_sloped_rafter_xz(x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_apex, -p, "rafter", st_pur + 1));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

FrameGuide::FrameGuide(const FiveStoreyPagodaFrame& d, double offset_x)
    : WoodSession("horyuji_shinbashira_pagoda") {

    const int n_tiers = std::clamp(d.tiers, 3, 5);
    const double p = std::max(0.32, d.roof_pitch);
    const double z_plinth = 160.0;
    const double z_shinso = 210.0;

    // Precompute diminishing core half-spans `hc[t]`, column widths `cw[t]`, and overhangs `ov[t]`.
    std::vector<double> hc(static_cast<size_t>(n_tiers), 0.0);
    std::vector<double> cw(static_cast<size_t>(n_tiers), 0.0);
    std::vector<double> ov(static_cast<size_t>(n_tiers), 0.0);
    for (int t = 0; t < n_tiers; ++t) {
        const double f = static_cast<double>(t) / static_cast<double>(n_tiers - 1);
        hc[static_cast<size_t>(t)] = 0.5 * d.base_core_span * (1.0 - (1.0 - d.top_diminution) * f);
        cw[static_cast<size_t>(t)] = d.column_size * (1.0 - 0.26 * f);
        ov[static_cast<size_t>(t)] = d.base_eave_overhang * (1.0 - 0.28 * f);
    }

    // 1. Sacred central *shinso* (`心礎`) foundation stone (`stage = 0`).
    _blocks.push_back(make_soseki_plinth(0.0, 0.0, z_shinso, 1.55 * d.shinbashira_size, 0));

    // Ground *soseki* plinths under the 12 ground-tier core columns (`3x3` bay perimeter!).
    const double hc0 = hc[0];
    const std::array<double, 4> g0_grid = {-hc0, -hc0 / 3.0, hc0 / 3.0, hc0};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            if (i > 0 && i < 3 && j > 0 && j < 3)
                continue;
            _blocks.push_back(make_soseki_plinth(g0_grid[static_cast<size_t>(i)], g0_grid[static_cast<size_t>(j)], z_plinth, cw[0], 0));
        }
    }

    int st_cur = 2;
    double max_half_extent = hc0 + ov[0] + 120.0;

    // 2. Optional Asuka-period ground-storey *mokoshi* (`裳階`) pentice skirt roof framing the base storey!
    if (d.mokoshi) {
        const double h_mok = hc0 + 760.0;
        const double mok_pw = 0.72 * cw[0];
        const double z_mok_top = z_plinth + 0.68 * d.tier_height;
        const double mok_plate_h = 125.0;
        const std::array<double, 4> m_grid = {-h_mok, -h_mok / 3.0, h_mok / 3.0, h_mok};
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                if (i > 0 && i < 3 && j > 0 && j < 3)
                    continue;
                _blocks.push_back(make_soseki_plinth(m_grid[static_cast<size_t>(i)], m_grid[static_cast<size_t>(j)], z_plinth, mok_pw, 0));
                _members.push_back(make_straight_member(
                    Point(m_grid[static_cast<size_t>(i)], m_grid[static_cast<size_t>(j)], z_plinth),
                    Point(m_grid[static_cast<size_t>(i)], m_grid[static_cast<size_t>(j)], z_mok_top),
                    mok_pw, mok_pw, X, {}, "hashira", st_cur
                ));
            }
        }

        // Four-sided half-lapped *mokoshi* eave plate ring (`stages = st_cur + 1, st_cur + 2`).
        std::vector<size_t> mx_i;
        std::vector<size_t> my_i;
        for (double sgn : {-1.0, 1.0}) {
            mx_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(-h_mok - 0.5 * mok_pw, sgn * h_mok, z_mok_top + 0.5 * mok_plate_h),
                Point(h_mok + 0.5 * mok_pw, sgn * h_mok, z_mok_top + 0.5 * mok_plate_h),
                mok_pw, mok_plate_h, Z, {}, "keta", st_cur + 1
            ));
        }
        for (double sgn : {-1.0, 1.0}) {
            my_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(sgn * h_mok, -h_mok - 0.5 * mok_pw, z_mok_top + 0.5 * mok_plate_h),
                Point(sgn * h_mok, h_mok + 0.5 * mok_pw, z_mok_top + 0.5 * mok_plate_h),
                mok_pw, mok_plate_h, Z, {}, "keta", st_cur + 2
            ));
        }
        for (size_t i = 0; i < 2; ++i) {
            for (size_t j = 0; j < 2; ++j) {
                add_xy_cross_lap(
                    _members[mx_i[i]], (i == 0 ? -1.0 : 1.0) * h_mok, mok_pw, z_mok_top, z_mok_top + mok_plate_h,
                    _members[my_i[j]], (j == 0 ? -1.0 : 1.0) * h_mok, mok_pw, z_mok_top, z_mok_top + mok_plate_h,
                    z_mok_top + 0.5 * mok_plate_h, true
                );
            }
        }

        const double r_mok_eave = h_mok + 540.0;
        const double r_mok_stop = hc0 + 0.5 * cw[0] + 22.0;
        const double z_mok_sof = z_mok_top + mok_plate_h + 4.0 - 0.36 * (r_mok_eave - (h_mok + 0.5 * mok_pw));
        append_pagoda_hip_roof(
            _members, r_mok_eave, r_mok_stop, z_mok_sof, 0.36, 68.0, 92.0, 95.0, 118.0, d.rafter_spacing, st_cur + 3, st_cur + 4
        );
        max_half_extent = std::max(max_half_extent, r_mok_eave + 120.0);
        st_cur += 5;
    }

    // 3. Stacked diminishing pagoda tiers (`t = 0 .. n_tiers - 1`) surrounding the untouched central *shinbashira* well!
    double z_tier_base = z_plinth;
    double z_top_apex = 0.0;

    for (int t = 0; t < n_tiers; ++t) {
        const double h_cur = hc[static_cast<size_t>(t)];
        const double c_cur = cw[static_cast<size_t>(t)];
        const double ov_cur = ov[static_cast<size_t>(t)];
        const double col_h = (t == 0 && d.mokoshi) ? (1.42 * d.tier_height) : (0.68 * d.tier_height);
        const double z_col_top = z_tier_base + col_h;
        const double da_h = 100.0;
        const double z_da_top = z_col_top + da_h;
        const double hij_h = 115.0;
        const double z_hij_top = z_da_top + hij_h;

        // 3a. 12 perimeter columns (`3x3` bay ring) standing on `z_tier_base`.
        const std::array<double, 4> u_grid = {-h_cur, -h_cur / 3.0, h_cur / 3.0, h_cur};
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                if (i > 0 && i < 3 && j > 0 && j < 3)
                    continue;
                _members.push_back(make_straight_member(
                    Point(u_grid[static_cast<size_t>(i)], u_grid[static_cast<size_t>(j)], z_tier_base),
                    Point(u_grid[static_cast<size_t>(i)], u_grid[static_cast<size_t>(j)], z_col_top),
                    c_cur, c_cur, X, {}, "hashira", st_cur
                ));
            }
        }

        // 3b. Half-lapped *daiwa* crown ring (`st_cur + 1, st_cur + 2`).
        std::vector<size_t> dx_i;
        std::vector<size_t> dy_i;
        for (double sgn : {-1.0, 1.0}) {
            dx_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(-h_cur - 0.5 * c_cur - 120.0, sgn * h_cur, z_col_top + 0.5 * da_h),
                Point(h_cur + 0.5 * c_cur + 120.0, sgn * h_cur, z_col_top + 0.5 * da_h),
                c_cur, da_h, Z, {}, "daiwa", st_cur + 1
            ));
        }
        for (double sgn : {-1.0, 1.0}) {
            dy_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(sgn * h_cur, -h_cur - 0.5 * c_cur - 120.0, z_col_top + 0.5 * da_h),
                Point(sgn * h_cur, h_cur + 0.5 * c_cur + 120.0, z_col_top + 0.5 * da_h),
                c_cur, da_h, Z, {}, "daiwa", st_cur + 2
            ));
        }
        for (size_t i = 0; i < 2; ++i) {
            for (size_t j = 0; j < 2; ++j) {
                add_xy_cross_lap(
                    _members[dx_i[i]], (i == 0 ? -1.0 : 1.0) * h_cur, c_cur, z_col_top, z_da_top,
                    _members[dy_i[j]], (j == 0 ? -1.0 : 1.0) * h_cur, c_cur, z_col_top, z_da_top,
                    0.5 * (z_col_top + z_da_top), true
                );
            }
        }

        // 3c. Cloud-profiled *kumohijiki* (`雲肘木`) cantilever arms + `#` structural well girders leaving the central *shinbashira* untouched!
        const double r_pur = h_cur + 0.50 * ov_cur;
        const double r_arm = r_pur + 120.0;
        const double arm_w = 0.48 * c_cur;
        const double h_next = (t + 1 < n_tiers) ? hc[static_cast<size_t>(t + 1)] : (0.5 * d.shinbashira_size + 240.0);

        std::vector<std::pair<size_t, double>> x_arms;
        std::vector<std::pair<size_t, double>> y_arms;

        // Full-length `#` tie-cantilever beams along `±h_cur` AND `±h_next` (forming an open square eye around `(0,0)`!).
        std::vector<double> beam_lines = {-h_cur, h_cur};
        if (std::abs(h_next - h_cur) > arm_w + 30.0) {
            beam_lines.push_back(-h_next);
            beam_lines.push_back(h_next);
        }
        for (double yl : beam_lines) {
            const Point pa(-r_arm, yl, 0.5 * (z_da_top + z_hij_top));
            const Point pb(r_arm, yl, 0.5 * (z_da_top + z_hij_top));
            x_arms.emplace_back(_members.size(), yl);
            _members.push_back(make_straight_member(
                pa, pb, arm_w, hij_h, Z, make_hijiki_tip_cuts(pa, pb, X, z_da_top, hij_h, 110.0), "hijiki", st_cur + 3
            ));
        }
        for (double xl : beam_lines) {
            const Point pa(xl, -r_arm, 0.5 * (z_da_top + z_hij_top));
            const Point pb(xl, r_arm, 0.5 * (z_da_top + z_hij_top));
            y_arms.emplace_back(_members.size(), xl);
            _members.push_back(make_straight_member(
                pa, pb, arm_w, hij_h, Z, make_hijiki_tip_cuts(pa, pb, Y, z_da_top, hij_h, 110.0), "hijiki", st_cur + 4
            ));
        }
        for (const std::pair<size_t, double>& xa : x_arms) {
            for (const std::pair<size_t, double>& ya : y_arms) {
                add_xy_cross_lap(
                    _members[xa.first], xa.second, arm_w, z_da_top, z_hij_top,
                    _members[ya.first], ya.second, arm_w, z_da_top, z_hij_top,
                    0.5 * (z_da_top + z_hij_top), true
                );
            }
        }

        // 3d. Four-sided half-lapped *marugeta* (`丸桁`) eaves purlin ring at `±r_pur` (`stages = st_cur + 5, st_cur + 6`).
        const double maru_w = 135.0;
        const double maru_h = 130.0;
        const double z_maru_top = z_hij_top + maru_h;
        std::vector<size_t> mrx_i;
        std::vector<size_t> mry_i;
        for (double sgn : {-1.0, 1.0}) {
            mrx_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(-r_pur - 0.5 * maru_w, sgn * r_pur, z_hij_top + 0.5 * maru_h),
                Point(r_pur + 0.5 * maru_w, sgn * r_pur, z_hij_top + 0.5 * maru_h),
                maru_w, maru_h, Z, {}, "keta", st_cur + 5
            ));
        }
        for (double sgn : {-1.0, 1.0}) {
            mry_i.push_back(_members.size());
            _members.push_back(make_straight_member(
                Point(sgn * r_pur, -r_pur - 0.5 * maru_w, z_hij_top + 0.5 * maru_h),
                Point(sgn * r_pur, r_pur + 0.5 * maru_w, z_hij_top + 0.5 * maru_h),
                maru_w, maru_h, Z, {}, "keta", st_cur + 6
            ));
        }
        for (size_t i = 0; i < 2; ++i) {
            for (size_t j = 0; j < 2; ++j) {
                add_xy_cross_lap(
                    _members[mrx_i[i]], (i == 0 ? -1.0 : 1.0) * r_pur, maru_w, z_hij_top, z_maru_top,
                    _members[mry_i[j]], (j == 0 ? -1.0 : 1.0) * r_pur, maru_w, z_hij_top, z_maru_top,
                    0.5 * (z_hij_top + z_maru_top), true
                );
            }
        }

        // 3e. Four-sided compound-mitered hipped pagoda roof (`sumigi` + `taruki`, `stages = st_cur + 7, st_cur + 8`).
        const double r_eave = h_cur + ov_cur;
        const double c_next = (t + 1 < n_tiers) ? cw[static_cast<size_t>(t + 1)] : 0.0;
        const double r_stop = (t + 1 < n_tiers)
                                  ? (h_next + 0.5 * c_next + 28.0)
                                  : (0.5 * d.shinbashira_size + 65.0);
        // Set `z_eave_sof` so at the outer edge of `marugeta` (`r_pur + 0.5 * maru_w`), the rafter soffit clears `z_maru_top`!
        const double z_eave_sof = z_maru_top + 4.0 - p * (r_eave - (r_pur + 0.5 * maru_w));
        const double raf_d = 98.0;
        append_pagoda_hip_roof(
            _members, r_eave, r_stop, z_eave_sof, p, 72.0, raf_d, 105.0, 128.0, d.rafter_spacing, st_cur + 7, st_cur + 8
        );

        const double z_inner_roof_top = z_eave_sof + p * (r_eave - r_stop) + raf_d * std::sqrt(1.0 + p * p);
        max_half_extent = std::max(max_half_extent, r_eave + 120.0);

        if (t + 1 < n_tiers) {
            // Short turret support posts (`stage = st_cur + 9`) at `(±h_next, ±h_next)` carrying next storey's `#` base ring (`st_cur + 10, 11`)!
            const double z_plat_bot = z_inner_roof_top + 70.0;
            const double plat_h = 125.0;
            for (double sx : {-1.0, 1.0}) {
                for (double sy : {-1.0, 1.0}) {
                    _members.push_back(make_straight_member(
                        Point(sx * h_next, sy * h_next, z_hij_top),
                        Point(sx * h_next, sy * h_next, z_plat_bot),
                        0.92 * c_next, 0.92 * c_next, X, {}, "wagoya_post", st_cur + 9
                    ));
                }
            }
            std::vector<size_t> px_i;
            std::vector<size_t> py_i;
            for (double sgn : {-1.0, 1.0}) {
                px_i.push_back(_members.size());
                _members.push_back(make_straight_member(
                    Point(-h_next - 0.5 * c_next - 80.0, sgn * h_next, z_plat_bot + 0.5 * plat_h),
                    Point(h_next + 0.5 * c_next + 80.0, sgn * h_next, z_plat_bot + 0.5 * plat_h),
                    c_next, plat_h, Z, {}, "sill", st_cur + 10
                ));
            }
            for (double sgn : {-1.0, 1.0}) {
                py_i.push_back(_members.size());
                _members.push_back(make_straight_member(
                    Point(sgn * h_next, -h_next - 0.5 * c_next - 80.0, z_plat_bot + 0.5 * plat_h),
                    Point(sgn * h_next, h_next + 0.5 * c_next + 80.0, z_plat_bot + 0.5 * plat_h),
                    c_next, plat_h, Z, {}, "sill", st_cur + 11
                ));
            }
            for (size_t i = 0; i < 2; ++i) {
                for (size_t j = 0; j < 2; ++j) {
                    add_xy_cross_lap(
                        _members[px_i[i]], (i == 0 ? -1.0 : 1.0) * h_next, c_next, z_plat_bot, z_plat_bot + plat_h,
                        _members[py_i[j]], (j == 0 ? -1.0 : 1.0) * h_next, c_next, z_plat_bot, z_plat_bot + plat_h,
                        z_plat_bot + 0.5 * plat_h, true
                    );
                }
            }
            z_tier_base = z_plat_bot + plat_h;
            st_cur += 12;
        } else {
            z_top_apex = z_inner_roof_top;
            st_cur += 9;
        }
    }

    // 4. Decoupled central *shinbashira* (`心柱`, `stage = 1`) rising untouched through all 5 tiers + *sōrin* (`相輪`) finial rings!
    const double z_shin_top = z_top_apex + 180.0;
    std::vector<Polyline> shin_secs = {
        leg_section_xz(-0.5 * d.shinbashira_size, 0.5 * d.shinbashira_size, 0.0, d.shinbashira_size, z_shinso),
        leg_section_xz(-0.42 * d.shinbashira_size, 0.42 * d.shinbashira_size, 0.0, 0.84 * d.shinbashira_size, 0.5 * (z_shinso + z_shin_top)),
        leg_section_xz(-0.30 * d.shinbashira_size, 0.30 * d.shinbashira_size, 0.0, 0.60 * d.shinbashira_size, z_shin_top),
    };
    _members.push_back(make_variable_member(shin_secs, {}, "shinbashira", 1));

    // *Roban* (`露盤`) dew-basin block + alternating *sōrin* shaft & 5 *kurin* finial rings crowning the *shinbashira*!
    double z_fin = z_shin_top;
    _blocks.push_back(make_masu_block(0.0, 0.0, z_fin, z_fin + 140.0, 0.95 * d.shinbashira_size, 1.15 * d.shinbashira_size, st_cur));
    z_fin += 140.0;
    for (int r = 0; r < 5; ++r) {
        const double ring_w = (0.92 - 0.10 * r) * d.shinbashira_size;
        _members.push_back(make_straight_member(
            Point(0.0, 0.0, z_fin), Point(0.0, 0.0, z_fin + 95.0), 0.32 * d.shinbashira_size, 0.32 * d.shinbashira_size, X, {}, "shinbashira", st_cur + 1 + 2 * r
        ));
        z_fin += 95.0;
        _blocks.push_back(make_masu_block(0.0, 0.0, z_fin, z_fin + 65.0, ring_w, 0.82 * ring_w, st_cur + 2 + 2 * r));
        z_fin += 65.0;
    }
    _members.push_back(make_straight_member(
        Point(0.0, 0.0, z_fin), Point(0.0, 0.0, z_fin + 380.0), 0.24 * d.shinbashira_size, 0.24 * d.shinbashira_size, X, {}, "shinbashira", st_cur + 11
    ));

    shift_x(max_half_extent + offset_x);
    draw();
}

FrameGuide::FrameGuide(const SukiyaTeahouseFrame& d, double offset_x)
    : WoodSession("saan_sukiya_teahouse") {

    const double pw = d.post_size;
    const double z_soseki = 120.0;
    const double sill_h = 105.0;
    const double z_sill_top = z_soseki + sill_h;
    const double x_toko = 0.62 * d.width_x;
    const double y_ro = 0.48 * d.length_y;

    // 1. Natural stone *soseki* pads (`stage = 0`) + half-lapped *dodai / ashigatame* sills (`stages = 1, 2`).
    for (double cx : {0.0, x_toko, d.width_x}) {
        for (double cy : {0.0, y_ro, d.length_y}) {
            _blocks.push_back(make_soseki_plinth(cx, cy, z_soseki, 1.35 * pw, 0));
        }
    }

    const std::array<double, 3> sy_lines = {0.0, y_ro, d.length_y};
    const std::array<double, 3> sx_lines = {0.0, x_toko, d.width_x};
    std::vector<size_t> sx_idx;
    std::vector<size_t> sy_idx;
    for (double yl : sy_lines) {
        sx_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(-0.5 * pw, yl, z_soseki + 0.5 * sill_h),
            Point(d.width_x + 0.5 * pw, yl, z_soseki + 0.5 * sill_h),
            pw, sill_h, Z, {}, "sill", 1
        ));
    }
    for (double xl : sx_lines) {
        sy_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(xl, -0.5 * pw, z_soseki + 0.5 * sill_h),
            Point(xl, d.length_y + 0.5 * pw, z_soseki + 0.5 * sill_h),
            pw, sill_h, Z, {}, "sill", 2
        ));
    }
    for (size_t i = 0; i < sx_idx.size(); ++i) {
        for (size_t j = 0; j < sy_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[sx_idx[i]], sy_lines[i], pw, z_soseki, z_sill_top,
                _members[sy_idx[j]], sx_lines[j], pw, z_soseki, z_sill_top,
                0.5 * (z_soseki + z_sill_top), true
            );
        }
    }

    // Spaced *tatami-doko* & *nakaita* (`中板`) floor planks (`stage = 2`) leaving an open sunken *ro* (`炉`) hearth square!
    const double plank_t = 34.0;
    const double ro_x0 = x_toko - 460.0;
    const double ro_x1 = x_toko - 40.0;
    const int n_pl = 9;
    const double clear_w = d.width_x - pw - 24.0;
    const double pl_gap = 14.0;
    const double pl_w = (clear_w - (n_pl - 1) * pl_gap) / static_cast<double>(n_pl);
    for (int i = 0; i < n_pl; ++i) {
        const double xp = (0.5 * pw + 12.0) + 0.5 * pl_w + i * (pl_w + pl_gap);
        if (xp + 0.5 * pl_w > ro_x0 && xp - 0.5 * pl_w < ro_x1) {
            // Split around the `420 x 420 mm` sunken *ro* hearth (`[y_ro + 40, y_ro + 460]`)!
            _members.push_back(make_straight_member(
                Point(xp, 0.5 * pw + 10.0, z_sill_top + 0.5 * plank_t),
                Point(xp, y_ro - 0.5 * pw - 10.0, z_sill_top + 0.5 * plank_t),
                pl_w, plank_t, Z, {}, "engawa_deck", 2
            ));
            _members.push_back(make_straight_member(
                Point(xp, y_ro + 460.0, z_sill_top + 0.5 * plank_t),
                Point(xp, d.length_y - 0.5 * pw - 10.0, z_sill_top + 0.5 * plank_t),
                pl_w, plank_t, Z, {}, "engawa_deck", 2
            ));
        } else {
            _members.push_back(make_straight_member(
                Point(xp, 0.5 * pw + 10.0, z_sill_top + 0.5 * plank_t),
                Point(xp, d.length_y - 0.5 * pw - 10.0, z_sill_top + 0.5 * plank_t),
                pl_w, plank_t, Z, {}, "engawa_deck", 2
            ));
        }
    }

    // 2. Slender perimeter *sukiya* posts, *tokobashira*, and the signature S-curved red-pine *nakabashira* (`中柱`, `stage = 3`)!
    const double plate_h = 105.0;
    const double z_plate_bot = d.eaves_height - plate_h;
    for (double cx : {0.0, x_toko, d.width_x}) {
        for (double cy : {0.0, y_ro, d.length_y}) {
            if (std::abs(cx - x_toko) < 1.0 && std::abs(cy - y_ro) < 1.0)
                continue; // Reserved for the S-curved *nakabashira*!
            _members.push_back(make_straight_member(
                Point(cx, cy, z_sill_top), Point(cx, cy, z_plate_bot), pw, pw, X, {}, "hashira", 3
            ));
        }
    }

    // S-curved natural red-pine *nakabashira* (`中柱`) at `(x_toko, y_ro)`!
    const double naka_w = 0.86 * pw;
    const std::array<double, 5> nz_f = {0.0, 0.28, 0.55, 0.80, 1.0};
    const std::array<double, 5> nx_sway = {0.0, -38.0, -14.0, 28.0, 0.0};
    std::vector<Polyline> naka_secs;
    for (size_t i = 0; i < nz_f.size(); ++i) {
        const double zn = z_sill_top + (z_plate_bot - z_sill_top) * nz_f[i];
        const double xn = x_toko + nx_sway[i];
        naka_secs.push_back(leg_section_xz(xn - 0.5 * naka_w, xn + 0.5 * naka_w, y_ro, naka_w, zn));
    }
    _members.push_back(make_variable_member(naka_secs, {}, "hashira", 3));

    // 3. Low *nijiriguchi* (`躙口`, `680 x 720 mm`) crawling entrance on `y = 0` + hanging *sodekabe* (`袖壁`) & exposed *take-komai* (`竹小舞`) wall-lath grids (`stages = 4, 5`)!
    const double niji_x1 = 0.5 * pw + 720.0;
    const double z_niji_top = z_sill_top + 760.0;
    _members.push_back(make_straight_member(
        Point(niji_x1 + 0.5 * (0.78 * pw), 0.0, z_sill_top),
        Point(niji_x1 + 0.5 * (0.78 * pw), 0.0, z_plate_bot),
        0.78 * pw, 0.78 * pw, X, {}, "hashira", 3
    ));
    _members.push_back(make_straight_member(
        Point(0.5 * pw, 0.0, z_niji_top), Point(niji_x1, 0.0, z_niji_top), 0.78 * pw, 65.0, Z, {}, "nuki", 4
    ));

    // Helper appending orthogonal `18 x 18 mm` *take-komai* (`竹小舞`) bamboo wall-lath lattice inside a clear wall rectangle!
    const double kw = 18.0;
    if (d.komai_grid) {
        // Hanging *sodekabe* (`袖壁`) partition between *nakabashira* (`x_toko + 40`) and East wall (`d.width_x - 0.5*pw`) at `y = y_ro` (`z` in `[z_sill_top + 1260, z_plate_bot]`)!
        const double sk_x0 = x_toko + 0.5 * pw + 25.0;
        const double sk_x1 = d.width_x - 0.5 * pw;
        const double sk_z0 = z_sill_top + 1220.0;
        _members.push_back(make_straight_member(
            Point(sk_x0, y_ro, sk_z0 - 22.0), Point(sk_x1, y_ro, sk_z0 - 22.0), 0.65 * pw, 44.0, Z, {}, "nuki", 4
        ));
        const int n_sk_v = std::max(3, static_cast<int>(std::floor((sk_x1 - sk_x0) / 145.0)));
        for (int i = 1; i < n_sk_v; ++i) {
            const double xk = sk_x0 + (sk_x1 - sk_x0) * static_cast<double>(i) / static_cast<double>(n_sk_v);
            MemberSpec vk = make_straight_member(
                Point(xk, y_ro - 0.5 * kw, sk_z0), Point(xk, y_ro - 0.5 * kw, z_plate_bot), kw, kw, X, {}, "komai", 4
            );
            vk.ways = {-Y, Y};
            _members.push_back(vk);
        }
        const int n_sk_h = 4;
        for (int k = 1; k <= n_sk_h; ++k) {
            const double zk = sk_z0 + (z_plate_bot - sk_z0) * static_cast<double>(k) / static_cast<double>(n_sk_h + 1);
            MemberSpec hk = make_straight_member(
                Point(sk_x0, y_ro + 0.5 * kw, zk), Point(sk_x1, y_ro + 0.5 * kw, zk), kw, kw, Z, {}, "komai", 5
            );
            hk.ways = {Y, -Y};
            _members.push_back(hk);
        }

        // Exposed *take-komai* bamboo grids in the back *tokonoma* wall (`y = d.length_y`, `[0.5*pw, x_toko - 0.5*pw]`) and East side wall (`x = d.width_x`, `[y_ro + 0.5*pw, d.length_y - 0.5*pw]`)!
        const double bx0 = 0.5 * pw;
        const double bx1 = x_toko - 0.5 * pw;
        const int n_bv = std::max(5, static_cast<int>(std::floor((bx1 - bx0) / 165.0)));
        for (int i = 1; i < n_bv; ++i) {
            const double xk = bx0 + (bx1 - bx0) * static_cast<double>(i) / static_cast<double>(n_bv);
            MemberSpec vk = make_straight_member(
                Point(xk, d.length_y - 0.5 * kw, z_sill_top), Point(xk, d.length_y - 0.5 * kw, z_plate_bot), kw, kw, X, {}, "komai", 4
            );
            vk.ways = {-Y, Y};
            _members.push_back(vk);
        }
        const int n_bh = 8;
        for (int k = 1; k <= n_bh; ++k) {
            const double zk = z_sill_top + (z_plate_bot - z_sill_top) * static_cast<double>(k) / static_cast<double>(n_bh + 1);
            MemberSpec hk = make_straight_member(
                Point(bx0, d.length_y + 0.5 * kw, zk), Point(bx1, d.length_y + 0.5 * kw, zk), kw, kw, Z, {}, "komai", 5
            );
            hk.ways = {Y, -Y};
            _members.push_back(hk);
        }

        // West wall *shitajimado* (`下地窓` reed-lattice window bay `[0.5*pw, y_ro - 0.5*pw]` at `x = 0`) & East rear bay (`x = d.width_x`)!
        for (int side = 0; side < 2; ++side) {
            const double xw = (side == 0) ? 0.0 : d.width_x;
            const double out_s = (side == 0) ? -1.0 : 1.0;
            const double ya = (side == 0) ? (0.5 * pw) : (y_ro + 0.5 * pw);
            const double yb = (side == 0) ? (y_ro - 0.5 * pw) : (d.length_y - 0.5 * pw);
            const double za = (side == 0) ? (z_sill_top + 680.0) : z_sill_top;
            if (side == 0) {
                _members.push_back(make_straight_member(
                    Point(xw, ya, za - 22.0), Point(xw, yb, za - 22.0), 0.68 * pw, 44.0, Z, {}, "nuki", 4
                ));
            }
            const int n_yv = std::max(4, static_cast<int>(std::floor((yb - ya) / 165.0)));
            for (int j = 1; j < n_yv; ++j) {
                const double yk = ya + (yb - ya) * static_cast<double>(j) / static_cast<double>(n_yv);
                MemberSpec vk = make_straight_member(
                    Point(xw - out_s * 0.5 * kw, yk, za), Point(xw - out_s * 0.5 * kw, yk, z_plate_bot), kw, kw, X, {}, "komai", 4
                );
                vk.ways = {Vector(-out_s, 0.0, 0.0), Vector(out_s, 0.0, 0.0)};
                _members.push_back(vk);
            }
            const int n_yh = (side == 0) ? 5 : 8;
            for (int k = 1; k <= n_yh; ++k) {
                const double zk = za + (z_plate_bot - za) * static_cast<double>(k) / static_cast<double>(n_yh + 1);
                MemberSpec hk = make_straight_member(
                    Point(xw + out_s * 0.5 * kw, ya, zk), Point(xw + out_s * 0.5 * kw, yb, zk), kw, kw, Z, {}, "komai", 5
                );
                hk.ways = {Vector(out_s, 0.0, 0.0), Vector(-out_s, 0.0, 0.0)};
                _members.push_back(hk);
            }
        }
    }

    // 4. Half-lapped top *mawari-buchi / keta* ring (`stages = 6, 7`) + three-zone *shin-gyō-sō* ceiling (`hiratenjō` & `ochitenjō` battens, `stage = 7`)!
    const double p = std::max(0.24, d.roof_pitch);
    const double x_mid = 0.5 * d.width_x;
    const double z_raf_eaves = d.eaves_height + 85.0;
    const double z_apex = z_raf_eaves + p * x_mid;
    const Plane below_raf_l = plane_keep_below_xz(x_mid, z_apex, p);
    const Plane below_raf_r = plane_keep_below_xz(x_mid, z_apex, -p);

    std::vector<size_t> kx_idx;
    std::vector<size_t> ky_idx;
    for (double yl : sy_lines) {
        kx_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(-0.5 * pw, yl, z_plate_bot + 0.5 * plate_h),
            Point(d.width_x + 0.5 * pw, yl, z_plate_bot + 0.5 * plate_h),
            pw, plate_h, Z, {}, "keta", 6
        ));
    }
    for (double xl : sx_lines) {
        ky_idx.push_back(_members.size());
        _members.push_back(make_straight_member(
            Point(xl, -0.5 * pw, z_plate_bot + 0.5 * plate_h),
            Point(xl, d.length_y + 0.5 * pw, z_plate_bot + 0.5 * plate_h),
            pw, plate_h, Z, {}, "keta", 7
        ));
    }
    for (size_t i = 0; i < kx_idx.size(); ++i) {
        for (size_t j = 0; j < ky_idx.size(); ++j) {
            add_xy_cross_lap(
                _members[kx_idx[i]], sy_lines[i], pw, z_plate_bot, d.eaves_height,
                _members[ky_idx[j]], sx_lines[j], pw, z_plate_bot, d.eaves_height,
                0.5 * (z_plate_bot + d.eaves_height), true
            );
        }
    }

    // *Hiratenjō* (`平天井`) slender *saobuchi* ceiling battens over the rear guest zone (`[y_ro + 0.5*pw, d.length_y - 0.5*pw]`, `[0.5*pw, x_toko - 0.5*pw]`),
    // and lower dropped *ochitenjō* (`落天井`) battens over the *temaeza* (`[x_toko + 0.5*pw, d.width_x - 0.5*pw]`), leaving the front *kakekomi-tenjō* (`掛込天井`) open to the rafters!
    for (int k = 1; k <= 4; ++k) {
        const double x_sao = 0.5 * pw + (x_toko - pw) * static_cast<double>(k) / 5.0;
        _members.push_back(make_straight_member(
            Point(x_sao, y_ro + 0.5 * pw + 4.0, z_plate_bot - 18.0),
            Point(x_sao, d.length_y - 0.5 * pw - 4.0, z_plate_bot - 18.0),
            34.0, 36.0, Z, {}, "joist", 7
        ));
    }
    for (int k = 1; k <= 3; ++k) {
        const double x_ochi = (x_toko + 0.5 * pw) + (d.width_x - x_toko - pw) * static_cast<double>(k) / 4.0;
        _members.push_back(make_straight_member(
            Point(x_ochi, 0.5 * pw + 4.0, z_plate_bot - 210.0),
            Point(x_ochi, y_ro - 0.5 * pw - 4.0, z_plate_bot - 210.0),
            34.0, 36.0, Z, {}, "joist", 7
        ));
    }

    // 5. Cambered natural pine *matsu-maruta* (`松丸太`) roof beam (`stage = 8`), *koyazuka / munazuka* struts (`stage = 9`), *nokigeta*, *moya* & *munagi* purlins (`stage = 10`), and delicate *keshō-daruki* rafters (`stage = 11`)!
    const double z_log_seat = d.eaves_height;
    const double log_end_h = 98.0;
    const double log_mid_h = 135.0;
    const double log_arch = 45.0;
    const double z_log_peak = z_log_seat + log_arch + log_mid_h;
    _members.push_back(make_rainbow_beam_xz(
        0.5 * pw + 4.0, d.width_x - 0.5 * pw - 4.0, y_ro, 1.22 * pw, z_log_seat, log_end_h, log_mid_h, log_arch, {}, 8
    ));

    const double pur_s = 105.0;
    const double z_muna_bot = std::max(z_log_peak + 80.0, z_apex - 1.12 * pur_s);
    for (double ym : {0.0, y_ro, d.length_y}) {
        const double zb_post = (std::abs(ym - y_ro) < 1.0) ? z_log_peak : d.eaves_height;
        if (z_muna_bot - zb_post > 50.0) {
            _members.push_back(make_straight_member(
                Point(x_mid, ym, zb_post), Point(x_mid, ym, z_muna_bot), 0.82 * pw, 0.82 * pw, X, {}, "wagoya_post", 9
            ));
        }
        for (double xp_s : {0.5 * x_mid, d.width_x - 0.5 * x_mid}) {
            const double z_sof_m = z_apex - p * std::abs(x_mid - xp_s);
            const double z_m_bot = z_sof_m - 90.0;
            if (z_m_bot - zb_post > 45.0) {
                _members.push_back(make_straight_member(
                    Point(xp_s, ym, zb_post), Point(xp_s, ym, z_m_bot), 0.76 * pw, 0.76 * pw, X, {}, "wagoya_post", 9
                ));
            }
        }
    }

    const double y0 = -d.gable_overhang;
    const double y1 = d.length_y + d.gable_overhang;
    _members.push_back(make_beveled_purlin(0.0, y0, y1, pw, d.eaves_height, z_raf_eaves, p, {below_raf_l}, "keta", 10));
    _members.push_back(make_beveled_purlin(d.width_x, y0, y1, pw, d.eaves_height, z_raf_eaves, p, {below_raf_r}, "keta", 10));
    _members.push_back(make_beveled_purlin(
        x_mid, y0, y1, pur_s, z_muna_bot, z_apex, p, {below_raf_l, below_raf_r}, "wagoya_purlin", 10
    ));
    for (double xp_s : {0.5 * x_mid, d.width_x - 0.5 * x_mid}) {
        const double z_sof_m = z_apex - p * std::abs(x_mid - xp_s);
        const Plane b_cut = (xp_s < x_mid) ? below_raf_l : below_raf_r;
        _members.push_back(make_beveled_purlin(xp_s, y0, y1, 0.90 * pur_s, z_sof_m - 90.0, z_sof_m, p, {b_cut}, "wagoya_purlin", 10));
    }

    const double x_eave_l = -d.eaves_overhang;
    const double x_eave_r = d.width_x + d.eaves_overhang;
    const double raf_w = 52.0;
    const double raf_d = 68.0;
    const double span_y = y1 - y0 - raf_w;
    const int n_raf = std::max(3, static_cast<int>(std::round(span_y / std::max(180.0, d.rafter_spacing))));
    for (int i = 0; i <= n_raf; ++i) {
        const double yr = (y0 + 0.5 * raf_w) + span_y * static_cast<double>(i) / static_cast<double>(n_raf);
        _members.push_back(make_sloped_rafter_xz(x_eave_l, x_mid, yr, raf_w, raf_d, x_mid, z_apex, p, "rafter", 11));
        _members.push_back(make_sloped_rafter_xz(x_mid, x_eave_r, yr, raf_w, raf_d, x_mid, z_apex, -p, "rafter", 11));
    }

    shift_x(-x_eave_l + offset_x);
    draw();
}

} // namespace wood_frame
