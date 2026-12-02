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

} // namespace wood_frame
