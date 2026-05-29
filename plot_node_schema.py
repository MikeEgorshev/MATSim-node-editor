#!/usr/bin/env python3
"""
Engineering schema drawing of one corridor intersection — one per BRT variant.

Right-hand-drive lane layout: incoming lanes occupy the RIGHT side of each
approach (positive perpendicular = the right hand of an arriving driver),
outgoing lanes the LEFT side.

Top-down road drawing — asphalt approaches, painted lane markings, coloured
BRT stripes, directional arrows, traffic signal head, side table with all
link IDs / lanes / capacity, and the variant-specific signal-phasing
diagram below.

Usage:
  python tools/plot_node_schema.py 178                  # median + curbside
  python tools/plot_node_schema.py --variant median 178
  python tools/plot_node_schema.py --all                # both variants × 18 nodes
"""

import math, sys, json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.textpath import TextPath
from matplotlib.transforms import Affine2D
from matplotlib.font_manager import FontProperties
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
NETWORK_BY_VARIANT = {
    "median":   ROOT / "scenarios" / "rayimbek_visum_median"   / "network_with_pt.xml",
    "curbside": ROOT / "scenarios" / "rayimbek_visum_curbside" / "network_with_pt.xml",
}
NAMES_JSON = Path(__file__).resolve().parent / "node_street_names.json"
OUT_ROOT = ROOT / "Visualization" / "visum_audit" / "node_schemas_v2"
OUT_ROOT.mkdir(parents=True, exist_ok=True)

# Turn-arc colour palette
C_TURN_OK   = "#2da44e"   # all link-pairs allowed
C_TURN_PART = "#f4a526"   # mixed (some allowed, some blocked)
C_TURN_NO   = "#d73a49"   # all link-pairs blocked

NODE_NAMES = {}
if NAMES_JSON.exists():
    try:
        NODE_NAMES = json.loads(NAMES_JSON.read_text(encoding="utf-8"))
    except Exception as e:
        print(f"WARN: could not load {NAMES_JSON.name}: {e}")

# ── Tuning ───────────────────────────────────────────────────────────────────
CYCLE = 90
CORRIDOR_GREEN_END = 60
BRT_GREEN_END_CURB = 45
ANGLE_THRESHOLD_DEG = 50
BUCKET_DEG = 22.5
LANE_W   = 3.4
LEG_LEN  = 36
JUNCT_R  = 6.5

# Colours
C_BG       = "#eef1f5"
C_PAPER    = "#ffffff"
C_ASPHALT  = "#404549"
C_ASPH_ALT = "#4a5055"
C_LINE_Y   = "#f6c10a"
C_LANE     = "#ffffff"
C_JUNC     = "#1d2126"
C_TEXT     = "#101418"
C_BRT_M    = "#d62828"
C_BRT_C    = "#e07800"
C_CROSS    = "#3a86b8"
C_GREEN    = "#2ecc71"
C_RED      = "#c0392b"
C_DNL      = "#b03a2e"

# ─── Load network (per variant, cached) ──────────────────────────────────────

NETWORK_CACHE = {}   # variant -> (nodes, links, in_of, out_of)

def load_network(variant):
    if variant in NETWORK_CACHE:
        return NETWORK_CACHE[variant]
    net_path = NETWORK_BY_VARIANT[variant]
    print(f"Loading network for variant '{variant}' from {net_path.name}...")
    tree_v = ET.parse(net_path).getroot()
    nodes_v = {n.get("id"): (float(n.get("x")), float(n.get("y")))
               for n in tree_v.find("nodes")}
    links_v, in_of_v, out_of_v = {}, {}, {}
    for L in tree_v.find("links"):
        lid = L.get("id")
        modes = set((L.get("modes") or "").split(","))
        dnl = set()
        attrs = L.find("attributes")
        if attrs is not None:
            for a in attrs.findall("attribute"):
                if a.get("name") == "disallowedNextLinks" and a.text:
                    try:
                        j = json.loads(a.text)
                        for lists in j.values():
                            for lst in lists:
                                for x in lst: dnl.add(str(x))
                    except Exception:
                        pass
        rec = dict(id=lid, frm=L.get("from"), to=L.get("to"),
                   modes=modes, dnl=dnl,
                   lanes=int(round(float(L.get("permlanes") or 1.0))),
                   cap=float(L.get("capacity") or 0))
        links_v[lid] = rec
        in_of_v.setdefault(L.get("to"), []).append(lid)
        out_of_v.setdefault(L.get("from"), []).append(lid)
    print(f"  {len(nodes_v):,} nodes, {len(links_v):,} links")
    NETWORK_CACHE[variant] = (nodes_v, links_v, in_of_v, out_of_v)
    return NETWORK_CACHE[variant]


# Global handles set by render(); helpers below read them.
nodes, links, in_of, out_of = {}, {}, {}, {}


def cls(lid):
    if lid.startswith("brt_m_"): return "brt_m"
    if lid.startswith("brt_c_"): return "brt_c"
    if "car" not in links[lid]["modes"] and "pt" not in links[lid]["modes"]:
        return "walk"
    fx, fy = nodes.get(links[lid]["frm"], (0, 0))
    tx, ty = nodes.get(links[lid]["to"], (0, 0))
    a = abs(math.degrees(math.atan2(ty - fy, tx - fx)) % 180)
    if a < ANGLE_THRESHOLD_DEG or a > (180 - ANGLE_THRESHOLD_DEG):
        return "corridor"
    return "cross"


def bearing_in(lid, nid_s):
    fx, fy = nodes[links[lid]["frm"]]
    nx, ny = nodes[nid_s]
    return math.degrees(math.atan2(fy - ny, fx - nx))


def bearing_out(lid, nid_s):
    tx, ty = nodes[links[lid]["to"]]
    nx, ny = nodes[nid_s]
    return math.degrees(math.atan2(ty - ny, tx - nx))


def snap(a, step=BUCKET_DEG):
    return round(a / step) * step % 360


def build_legs(nid_s):
    """Group a node's in/out links into legs keyed by snapped bearing."""
    legs = {}
    for lid in in_of.get(nid_s, []):
        b = snap(bearing_in(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["in"].append(lid)
    for lid in out_of.get(nid_s, []):
        b = snap(bearing_out(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["out"].append(lid)
    return dict(sorted(legs.items()))


def _ang_local(dst_ang_deg, fwd_w, per_w):
    """Turn angle of a destination leg in the driver's local frame.

    0 = straight, +π/2 = full left, -π/2 = full right.
    """
    dx = math.cos(math.radians(dst_ang_deg))
    dy = math.sin(math.radians(dst_ang_deg))
    return math.atan2(dx * per_w[0] + dy * per_w[1],
                      dx * fwd_w[0] + dy * fwd_w[1])


def _driver_frame(leg_ang_deg):
    """(fwd, perp) unit vectors for a driver arriving on this leg."""
    a = math.radians(leg_ang_deg)
    ux, uy = math.cos(a), math.sin(a)
    return np.array([-ux, -uy]), np.array([uy, -ux])


def allowed_exits_for(in_lid, leg_ang_deg, legs):
    """Sorted [(ang_local, dst_ang)] this in-link may turn to (DNL-aware).

    An out-leg counts as reachable when it has at least one car/cross out-link
    not present in this in-link's disallowedNextLinks set. Left turns first.
    """
    fwd_w, per_w = _driver_frame(leg_ang_deg)
    in_dnl = links[in_lid]["dnl"]
    out = []
    for dst_ang in legs:
        if dst_ang == leg_ang_deg:
            continue
        if any(cls(o) in ("corridor", "cross") and o not in in_dnl
               and "car" in links[o]["modes"]
               for o in legs[dst_ang]["out"]):
            out.append((_ang_local(dst_ang, fwd_w, per_w), dst_ang))
    out.sort(key=lambda t: -t[0])
    return out


def default_lane_assignment_for_node(nid_s):
    """Seed {in_link_id: [[exit_link_ids per lane], ...]} via the auto heuristic.

    Requires module globals (nodes/links/in_of/out_of) to be set — call
    load_network() or assign render_tuple() first.
    """
    legs = build_legs(nid_s)
    result = {}
    for in_lid in in_of.get(nid_s, []):
        if cls(in_lid) not in ("corridor", "cross"):
            continue
        if "car" not in links[in_lid]["modes"]:   # lane turns are car-only
            continue
        leg_ang = snap(bearing_in(in_lid, nid_s))
        allowed = allowed_exits_for(in_lid, leg_ang, legs)
        nlanes = max(links[in_lid]["lanes"], 1)
        in_dnl = links[in_lid]["dnl"]
        lane_legs = _distribute_turns_to_lanes(nlanes, allowed)
        per_lane = []
        for turns in lane_legs:
            exits = []
            for _ang_loc, dst_ang in turns:
                for o in legs[dst_ang]["out"]:
                    if (cls(o) in ("corridor", "cross") and o not in in_dnl
                            and "car" in links[o]["modes"]):
                        exits.append(o)
            per_lane.append(exits)
        result[in_lid] = per_lane
    return result


# ─── Draw one leg (asphalt + lanes + arrows + stop line) ──────────────────────

def paint_road_marking_arrow(ax, base_world, fwd_world, perp_world,
                              exit_angle_rad, color="white", lw=1.4,
                              shaft_len=3.2, head_len=0.7, zorder=8,
                              head_scale=8):
    """Draw a road-marking style turn arrow on a lane.

    base_world : (x, y)  world position of the arrow tail (near stop line)
    fwd_world  : unit vec in world coords pointing FROM tail to head
                 (i.e. the driver's forward direction along the lane)
    perp_world : unit vec in world coords pointing 90° CCW from fwd_world
                 (i.e. the driver's LEFT side)
    exit_angle_rad : 0 = straight ahead, +π/2 = full left turn,
                     -π/2 = full right turn, ±π = U-turn (skipped here)
    """
    base = np.asarray(base_world, dtype=float)
    fwd  = np.asarray(fwd_world,  dtype=float)
    per  = np.asarray(perp_world, dtype=float)

    # End of straight shaft
    shaft_end = base + fwd * shaft_len
    # Direction the head points (combined fwd & perp) — magnitude 1
    head_dir_local = np.array([math.cos(exit_angle_rad),
                               math.sin(exit_angle_rad)])
    head_dir_world = fwd * head_dir_local[0] + per * head_dir_local[1]
    head_tip = shaft_end + head_dir_world * head_len

    # Straight shaft
    ax.plot([base[0], shaft_end[0]], [base[1], shaft_end[1]],
            color=color, lw=lw, solid_capstyle="round", zorder=zorder)
    # Head: an arrow from shaft_end to tip
    ax.annotate("", xy=head_tip, xytext=shaft_end,
                arrowprops=dict(arrowstyle="-|>", color=color, lw=lw,
                                mutation_scale=head_scale),
                zorder=zorder + 1)


def _distribute_turns_to_lanes(num_lanes, exits_left_to_right):
    """Map allowed exits to specific lanes the way real road paint does.

    exits_left_to_right : list of (ang_local, dst_ang) sorted with the
                          leftmost turn first (largest ang_local), rightmost
                          turn last.
    Returns a list of length num_lanes; element i is the list of exits
    assigned to lane i (lane 0 = leftmost from the driver's perspective,
    i.e. closest to the centreline).
    """
    K = len(exits_left_to_right)
    if K == 0 or num_lanes <= 0:
        return [[] for _ in range(max(num_lanes, 0))]
    if num_lanes == 1:
        # Single lane gets ALL turns (stacked along forward)
        return [list(exits_left_to_right)]

    if num_lanes >= K:
        # Each exit pinned to one lane proportionally; extra middle lanes
        # repeat the closest "straight" exit.
        # Distinct turn lanes first:
        slots = [None] * num_lanes
        # Pin leftmost turn → leftmost lane, rightmost turn → rightmost lane
        slots[0] = 0
        slots[-1] = K - 1
        # If 3+ turns, pin "centre" turn to centre lane
        if K >= 3:
            mid_turn = K // 2
            mid_lane = num_lanes // 2
            slots[mid_lane] = mid_turn
        # Fill remaining slots with nearest already-assigned turn
        for i in range(num_lanes):
            if slots[i] is None:
                # Find closest assigned lane
                left_j = None; right_j = None
                for j in range(i - 1, -1, -1):
                    if slots[j] is not None:
                        left_j = j; break
                for j in range(i + 1, num_lanes):
                    if slots[j] is not None:
                        right_j = j; break
                if left_j is not None and right_j is not None:
                    # Pick whichever is closer
                    if (i - left_j) <= (right_j - i):
                        slots[i] = slots[left_j]
                    else:
                        slots[i] = slots[right_j]
                elif left_j is not None:
                    slots[i] = slots[left_j]
                else:
                    slots[i] = slots[right_j]
        return [[exits_left_to_right[slots[i]]] for i in range(num_lanes)]
    else:
        # Fewer lanes than turns — every lane has to share. Distribute the
        # K turns into num_lanes contiguous chunks left-to-right.
        out = []
        for i in range(num_lanes):
            start = i * K // num_lanes
            end   = (i + 1) * K // num_lanes
            chunk = list(exits_left_to_right[start:end])
            if not chunk:
                chunk = [exits_left_to_right[min(start, K - 1)]]
            out.append(chunk)
        return out


def paint_lane_turn_markers(ax, JR, legs, link_positions, variant,
                            lane_assign=None):
    """Paint road-marking turn arrows on each inbound CAR lane.

    If lane_assign maps an in-link to explicit per-lane exit-link lists, the
    arrows follow it (one arrow per distinct destination leg the lane serves).
    Otherwise turns are auto-distributed across lanes via the DNL-aware
    heuristic: leftmost lane gets the leftmost permitted turn, rightmost lane
    the rightmost, middle lanes inherit the most-straight turn. Forbidden exits
    are deliberately NOT painted (matches real road-paint convention).
    """
    out_leg_of = {o: ang for ang in legs for o in legs[ang]["out"]}

    for lid, pos in link_positions.items():
        if pos["dir"] != "in":
            continue
        if cls(lid) not in ("corridor", "cross"):
            continue

        leg_ang_deg = pos["leg_angle"]
        a = math.radians(leg_ang_deg)
        ux, uy = math.cos(a), math.sin(a)
        rot = np.array([[ux, -uy], [uy, ux]])

        # Driver's forward = -leg-outward. Driver's LEFT = rotate fwd +90° CCW.
        fwd_w = np.array([-ux, -uy])
        per_w = np.array([ uy, -ux])

        lane_perps = pos["lane_perps"]
        # lane_perps[0] is smallest perp = CENTRELINE side = driver's LEFTMOST lane

        if lane_assign and lid in lane_assign:
            per_lane_exits = lane_assign[lid]
            lane_assignments = []
            for li in range(len(lane_perps)):
                exits = per_lane_exits[li] if li < len(per_lane_exits) else []
                seen, turns = set(), []
                for e in exits:
                    dst_ang = out_leg_of.get(e)
                    if dst_ang is None or dst_ang == leg_ang_deg or dst_ang in seen:
                        continue
                    seen.add(dst_ang)
                    turns.append((_ang_local(dst_ang, fwd_w, per_w), dst_ang))
                lane_assignments.append(turns)
        else:
            allowed = allowed_exits_for(lid, leg_ang_deg, legs)
            if not allowed:
                continue
            lane_assignments = _distribute_turns_to_lanes(len(lane_perps), allowed)

        for lane_i, lane_perp in enumerate(lane_perps):
            turns_here = (lane_assignments[lane_i]
                          if lane_i < len(lane_assignments) else [])
            for ti, (ang_local, dst_ang) in enumerate(turns_here):
                base_local = np.array([JR + 3.0 + ti * 4.0, lane_perp])
                base_w = base_local @ rot.T
                paint_road_marking_arrow(
                    ax, base_w, fwd_w, per_w, ang_local,
                    color="white", lw=1.5,
                    shaft_len=1.7, head_len=0.9, head_scale=10,
                )


def draw_central_node_chip(ax, nid_label, JR):
    """Just the node-id chip at junction centre (no arcs)."""
    ax.add_patch(plt.Circle((0, 0), JR * 0.28, fc="white", ec=C_TEXT,
                             lw=1.0, zorder=18))
    ax.text(0, 0, str(nid_label), color=C_TEXT,
            fontsize=max(9, min(13, int(JR * 0.55))),
            fontweight="bold", ha="center", va="center", zorder=19)


def compute_junct_radius(legs, base_r=JUNCT_R, safety=1.08):
    """Find minimal junction radius so adjacent leg slabs don't overlap.

    For two legs at angles θ1, θ2 with half-widths h1, h2 (= half of
    total_lanes × LANE_W), the inner edge of one slab stays clear of the
    other when:
            R >= (h1 + h2) / Δθ        (small-angle approx, Δθ in rad)
    We take the max across all adjacent leg pairs, multiplied by a safety
    margin. Returns max(base_r, R_required).
    """
    if not legs:
        return base_r
    angles = sorted(legs.keys())
    half_w = {}
    for a in angles:
        in_l = sum(d["lanes"] for d in legs[a]["in"])
        out_l = sum(d["lanes"] for d in legs[a]["out"])
        half_w[a] = (in_l + out_l) * LANE_W / 2.0
    req = base_r
    n = len(angles)
    for i in range(n):
        j = (i + 1) % n
        dlt = (angles[j] - angles[i]) % 360
        if dlt > 180:
            dlt = 360 - dlt
        d_rad = max(math.radians(dlt), 0.05)   # avoid div/0 on parallel legs
        r_pair = (half_w[angles[i]] + half_w[angles[j]]) / d_rad
        if r_pair > req:
            req = r_pair
    return req * safety


_LANE_FP = FontProperties(family="monospace", weight="bold")


def _lane_label(ax, text, cx, cy, angle_deg, lane_w, height_frac=0.8,
                max_len=None, zorder=9):
    """Draw `text` as a vector path centred at (cx, cy) in world coords.

    Scaled UNIFORMLY (proportional) so its glyph height ≈ lane_w * height_frac,
    rotated to run along the leg. White fill with a dark outline keeps it
    legible over asphalt, BRT strips and lane markings alike.
    """
    tp = TextPath((0, 0), text, size=10, prop=_LANE_FP)
    bb = tp.get_extents()
    if bb.width <= 0 or bb.height <= 0:
        return
    s = (lane_w * height_frac) / bb.height          # uniform scale
    if max_len and bb.width * s > max_len:          # don't overrun the leg
        s = max_len / bb.width
    deg = angle_deg % 360
    if 90 < deg < 270:
        deg -= 180
    t = (Affine2D()
         .translate(-(bb.x0 + bb.width / 2.0), -(bb.y0 + bb.height / 2.0))
         .scale(s).rotate_deg(deg).translate(cx, cy)) + ax.transData
    ax.add_patch(mpatches.PathPatch(tp, transform=t, fc="#ffffff",
                                    ec="#11141a", lw=0.8, joinstyle="round",
                                    zorder=zorder))


def draw_leg(ax, angle_deg, in_items, out_items, label_idx, leg_labels,
              variant, junct_r=None, link_positions=None):
    """Draw one approach of the intersection.

    in_items / out_items: list of dicts {lid, cls, lanes, cap}
    angle_deg: direction the leg sticks out from the centre
    label_idx: counter for the side table
    leg_labels: list to append (entry_idx, lid, cls, dir, lanes, cap) for table
    variant: 'median' or 'curbside' — controls BRT lane position relative to
             centre line (median = BRT adjacent to yellow line; curbside =
             BRT adjacent to curb)
    """
    a = math.radians(angle_deg)
    ux, uy = math.cos(a), math.sin(a)
    px, py = -uy, ux

    in_lanes  = sum(d["lanes"] for d in in_items)
    out_lanes = sum(d["lanes"] for d in out_items)
    total_l   = in_lanes + out_lanes
    if total_l == 0:
        return
    half = total_l * LANE_W / 2

    rot = np.array([[ux, -uy], [uy, ux]])
    JR = junct_r if junct_r is not None else JUNCT_R

    # Asphalt slab
    slab = np.array([[JR, -half],
                     [JR, +half],
                     [JR + LEG_LEN, +half],
                     [JR + LEG_LEN, -half]])
    pts = slab @ rot.T
    ax.add_patch(plt.Polygon(pts, closed=True, fc=C_ASPHALT,
                              ec="none", zorder=2))

    # Order lanes — BRT position depends on variant.
    # Out direction fills from curb (perp -half) → middle (yellow line):
    #   median   → cars at curb, BRT next to yellow line  (sort: cars first)
    #   curbside → BRT at curb,  cars next to yellow line (sort: BRT first)
    # In direction fills from middle (yellow line) → curb (perp +half):
    #   median   → BRT next to yellow line, cars at curb  (sort: BRT first)
    #   curbside → cars next to yellow line, BRT at curb  (sort: cars first)
    def make_key(brt_first):
        return lambda d: {"corridor": 1 if brt_first else 0,
                          "brt_m":   0 if brt_first else 1,
                          "brt_c":   0 if brt_first else 1,
                          "cross":   1 if brt_first else 0,
                          "walk":    3}.get(d["cls"], 9)
    out_sorted = sorted(out_items, key=make_key(brt_first=(variant == "curbside")))
    in_sorted  = sorted(in_items,  key=make_key(brt_first=(variant == "median")))

    # ─── RIGHT-HAND DRIVE LAYOUT ────────────────────────────────────────────
    # Perpendicular axis (px,py) is the LEFT perp of leg unit (ux,uy).
    # An OUTBOUND driver moves in +(ux,uy); their right is -(px,py) → NEGATIVE perp.
    # An INBOUND  driver moves in -(ux,uy); their right is +(px,py) → POSITIVE perp.
    # → Outbound lanes occupy perp ∈ [-half, -half + out_total*LANE_W]   (= driver's right)
    # → Inbound  lanes occupy perp ∈ [+half - in_total*LANE_W,  +half]   (= driver's right)
    # Yellow centre line is at perp = -half + out_total*LANE_W.
    order_pass = ((out_sorted, "out"), (in_sorted, "in"))

    # Draw BRT lanes as coloured strips; car lanes stay as asphalt
    cur = -half
    for direction_list, dir_tag in order_pass:
        for item in direction_list:
            lw_lane = item["lanes"] * LANE_W
            if item["cls"] in ("brt_m", "brt_c"):
                col = C_BRT_M if item["cls"] == "brt_m" else C_BRT_C
                strip = np.array([[JR, cur],
                                  [JR, cur + lw_lane],
                                  [JR + LEG_LEN, cur + lw_lane],
                                  [JR + LEG_LEN, cur]])
                p = strip @ rot.T
                ax.add_patch(plt.Polygon(p, closed=True, fc=col, ec="none",
                                          alpha=0.95, zorder=3))
                ax.add_patch(plt.Polygon(p, closed=True, fc="none",
                                          ec="white", lw=0.8, zorder=4))
            cur += lw_lane

    # ─── Lane separators ─────────────────────────────────────────────────
    # Within a link  → white DASHED line (allowed lane change)
    # Between links of the same travel direction → white SOLID line
    #                                              (no lane change, e.g.
    #                                               car ↔ BRT separation)
    # Yellow centre line between out- and in-side handled below.
    cur = -half
    prev_was_link = False
    prev_dir = None
    for direction_list, dir_tag in order_pass:
        for item in direction_list:
            # Solid white separator between this link and the previous one
            # if they share the same travel direction (in-in or out-out).
            if prev_was_link and prev_dir == dir_tag:
                y_bnd = cur
                seg = np.array([[JR + 0.5, y_bnd],
                                [JR + LEG_LEN - 0.5, y_bnd]])
                pw = seg @ rot.T
                ax.plot(pw[:, 0], pw[:, 1], color=C_LANE, lw=1.2,
                        zorder=4, solid_capstyle="butt")

            # Dashed separators WITHIN this link
            for li in range(item["lanes"]):
                if li == 0:
                    continue
                y_sep = cur + li * LANE_W
                seg = np.array([[JR + 1.5, y_sep],
                                [JR + LEG_LEN - 1.5, y_sep]])
                pw = seg @ rot.T
                ax.plot(pw[:, 0], pw[:, 1], color=C_LANE, lw=1.1,
                        ls=(0, (3.5, 3.0)), zorder=4)
            cur += item["lanes"] * LANE_W
            prev_was_link = True
            prev_dir = dir_tag
        # End of one direction group: reset so the next dir's first link is
        # bounded by the YELLOW centre line, not a white solid one.
        prev_was_link = False

    # Yellow centre line between outbound (driver-right of OUT) and inbound
    if in_lanes > 0 and out_lanes > 0:
        mid = -half + out_lanes * LANE_W
        for off in (-0.35, +0.35):
            line = np.array([[JR + 0.5, mid + off],
                             [JR + LEG_LEN - 0.5, mid + off]])
            lw = line @ rot.T
            ax.plot(lw[:, 0], lw[:, 1], color=C_LINE_Y, lw=1.0, zorder=4)

    # Lane direction arrows.
    # OUT-lanes: keep full-length arrow (driver leaves junction).
    # IN-lanes: short arrow only at the FAR end of the lane, so the area
    #           near the stop line stays clear for road-marking turn arrows
    #           painted later by paint_lane_turn_markers().
    cur = -half
    for direction_list, dir_tag in order_pass:
        for item in direction_list:
            for li in range(item["lanes"]):
                y_l = cur + (li + 0.5) * LANE_W
                if dir_tag == "in":
                    # Short marker at the far end, just to show approach direction
                    f = np.array([JR + LEG_LEN - 4,  y_l])
                    t = np.array([JR + LEG_LEN - 12, y_l])
                else:
                    f = np.array([JR + 3,              y_l])
                    t = np.array([JR + LEG_LEN - 7,    y_l])
                fw = f @ rot.T; tw = t @ rot.T
                ax.annotate("", xy=tw, xytext=fw,
                            arrowprops=dict(arrowstyle="-|>",
                                            color="white", lw=1.4,
                                            mutation_scale=11),
                            zorder=6)
            cur += item["lanes"] * LANE_W

    # Stop line on inbound side — inbound lives at perp ∈ [+half - in_total*LANE_W, +half]
    if in_lanes > 0:
        sl = np.array([[JR + 0.5, half - in_lanes * LANE_W],
                       [JR + 0.5, half]])
        slw = sl @ rot.T
        ax.plot(slw[:, 0], slw[:, 1], color="white", lw=2.4, zorder=5)

    # Outer numeric tags
    cur = -half
    for direction_list, dir_tag in order_pass:
        for item in direction_list:
            y_centre = cur + item["lanes"] * LANE_W / 2
            tag_local = np.array([JR + LEG_LEN + 2, y_centre])
            tag_w = tag_local @ rot.T
            label_idx[0] += 1
            n = label_idx[0]
            ax.add_patch(plt.Circle(tag_w, 1.5, fc=C_PAPER, ec=C_TEXT,
                                     lw=0.9, zorder=10))
            ax.text(tag_w[0], tag_w[1], str(n), color=C_TEXT, fontsize=7,
                    fontweight="bold", ha="center", va="center", zorder=11)
            # Label every lane along its centre with the link id (in-lanes also
            # get the editor lane number, 1 = centreline side) so the drawing
            # maps 1:1 to the per-lane editor panel. Text height ≈ lane width.
            for li in range(item["lanes"]):
                lane_perp = cur + (li + 0.5) * LANE_W
                lp_w = np.array([JR + LEG_LEN * 0.5, lane_perp]) @ rot.T
                txt = (f"{item['lid']}·{li + 1}" if dir_tag == "in"
                       else item["lid"])
                _lane_label(ax, txt, lp_w[0], lp_w[1], angle_deg, LANE_W,
                            max_len=LEG_LEN * 0.9)
            leg_labels.append({
                "n": n,
                "lid": item["lid"],
                "cls": item["cls"],
                "dir": dir_tag.upper(),
                "lanes": item["lanes"],
                "cap": int(item["cap"]),
                "dnl": len(links[item["lid"]]["dnl"]),
            })
            # Export per-lane perp positions for the turn-marker pass.
            # lane_perps[0] = leftmost lane in driver's frame (centreline side),
            # lane_perps[-1] = rightmost lane (curb side). True for IN-side under
            # RHD layout because draw_leg fills perp in ascending order.
            if link_positions is not None:
                lane_perps = [cur + (li + 0.5) * LANE_W
                              for li in range(item["lanes"])]
                link_positions[item["lid"]] = {
                    "leg_angle":   angle_deg,
                    "perp_centre": y_centre,
                    "lane_perps":  lane_perps,
                    "dir":         dir_tag,
                    "lanes":       item["lanes"],
                }
            cur += item["lanes"] * LANE_W

    # Cardinal direction label
    far = np.array([JR + LEG_LEN + 9, 0]) @ rot.T
    keys = [(0, "E"), (22.5, "ENE"), (45, "NE"), (67.5, "NNE"),
            (90, "N"), (112.5, "NNW"), (135, "NW"), (157.5, "WNW"),
            (180, "W"), (202.5, "WSW"), (225, "SW"), (247.5, "SSW"),
            (270, "S"), (292.5, "SSE"), (315, "SE"), (337.5, "ESE")]
    nearest = min(keys, key=lambda k: min(abs(k[0]-angle_deg),
                                          abs(k[0]-angle_deg-360),
                                          abs(k[0]-angle_deg+360)))
    ax.text(far[0], far[1], nearest[1], color=C_TEXT, fontsize=14,
            fontweight="bold", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.3", fc="#fffbe6",
                      ec=C_TEXT, lw=0.8))


def _draw_phase_diagram(ax_ph, incnt, variant):
    """Signal-phase strip (90 s cycle) shown under the junction drawing."""
    ax_ph.set_facecolor(C_BG)
    ax_ph.set_xticks([]); ax_ph.set_yticks([])
    for s in ax_ph.spines.values():
        s.set_edgecolor("#aaa"); s.set_linewidth(0.6)
    ax_ph.set_title(
        f"ФАЗИРОВКА СВЕТОФОРА (цикл 90 c)   —   вариант {variant.upper()}",
        color=C_TEXT, fontsize=11, fontweight="bold", pad=4,
    )

    has_corr  = incnt["corridor"] > 0
    has_brt_m = incnt["brt_m"] > 0
    has_brt_c = incnt["brt_c"] > 0
    has_cross = incnt["cross"] > 0
    groups = []
    if has_corr:               groups.append(("Corridor car", C_ASPHALT))
    if has_brt_m or has_brt_c: groups.append(("BRT",
                                              C_BRT_M if variant == "median" else C_BRT_C))
    if has_cross:              groups.append(("Cross-street", C_CROSS))

    brt_end = CORRIDOR_GREEN_END if variant == "median" else BRT_GREEN_END_CURB
    block_w = 130
    x0 = 0
    for yi, (gname, gcol) in enumerate(groups):
        y = len(groups) - 1 - yi
        ax_ph.add_patch(plt.Rectangle((x0, y - 0.35), block_w, 0.7,
                                       fc="#ead7d7", ec=C_TEXT, lw=0.5))
        if gname == "Corridor car":
            g0, g1 = 0, CORRIDOR_GREEN_END
        elif gname == "BRT":
            g0, g1 = 0, brt_end
        else:
            g0, g1 = CORRIDOR_GREEN_END, CYCLE
        ax_ph.add_patch(plt.Rectangle((x0 + g0*block_w/CYCLE, y - 0.35),
                                       (g1 - g0)*block_w/CYCLE, 0.7,
                                       fc=gcol, ec=C_TEXT, lw=0.4, alpha=0.9))
        ax_ph.text(x0 + (g0 + (g1-g0)/2)*block_w/CYCLE, y, f"{g1-g0} s",
                   ha="center", va="center", color="white",
                   fontsize=11, fontweight="bold")
        ax_ph.text(x0 - 2, y, gname, ha="right", va="center",
                   fontsize=10, color=C_TEXT, fontweight="bold")
    for t in range(0, CYCLE + 1, 10):
        xt = t*block_w/CYCLE
        ax_ph.plot([xt, xt], [-0.5, -0.65], color=C_TEXT, lw=0.5)
        ax_ph.text(xt, -0.9, str(t), ha="center", fontsize=8, color=C_TEXT)

    ax_ph.set_xlim(-22, block_w + 4)
    ax_ph.set_ylim(-1.4, len(groups) + 0.6)


# ─── Render a single node ────────────────────────────────────────────────────

def render(nid, variant="median", net=None, out_path=None, lane_assign=None,
           show_phase=True):
    """Render schema for one node under one BRT variant.

    net: optional pre-loaded (nodes, links, in_of, out_of) tuple — e.g. an
         edited, not-yet-saved network from matsim_net.Network.render_tuple().
         When omitted the variant's on-disk network is loaded.
    out_path: optional explicit PNG destination (overrides the default).
    lane_assign: optional {in_link_id: [[exit_link_ids per lane], ...]} — when
         given, lane turn arrows follow it instead of the auto heuristic.
    show_phase: when False the bottom signal-phase diagram is dropped and the
         junction drawing is enlarged to fill the space (used by the editor,
         where lane-name legibility matters more than the phase strip).
    """
    global nodes, links, in_of, out_of
    nodes, links, in_of, out_of = net if net is not None else load_network(variant)
    nid_s = str(nid)
    if nid_s not in nodes:
        print(f"  SKIP {nid} ({variant}): not in network"); return None
    cx_real, cy_real = nodes[nid_s]
    in_lids = in_of.get(nid_s, [])
    out_lids = out_of.get(nid_s, [])

    # Group into legs by snapped bearing
    legs = {}
    for lid in in_lids:
        b = snap(bearing_in(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["in"].append(lid)
    for lid in out_lids:
        b = snap(bearing_out(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["out"].append(lid)
    legs = dict(sorted(legs.items()))

    # ─── Figure ────────────────────────────────────────────────────────────────
    if show_phase:
        fig = plt.figure(figsize=(18, 11), facecolor=C_BG)
        gs = fig.add_gridspec(2, 2, width_ratios=[3.0, 1.5],
                              height_ratios=[3.0, 1.0],
                              left=0.03, right=0.98, top=0.93, bottom=0.06,
                              hspace=0.18, wspace=0.10)
        ax     = fig.add_subplot(gs[0, 0])
        ax_tbl = fig.add_subplot(gs[0, 1])
        ax_ph  = fig.add_subplot(gs[1, :])
    else:
        # Editor layout: no phase strip, junction drawing enlarged for legibility
        fig = plt.figure(figsize=(22, 14), facecolor=C_BG)
        gs = fig.add_gridspec(1, 2, width_ratios=[3.4, 1.1],
                              left=0.02, right=0.985, top=0.93, bottom=0.03,
                              wspace=0.08)
        ax     = fig.add_subplot(gs[0, 0])
        ax_tbl = fig.add_subplot(gs[0, 1])
        ax_ph  = None

    # Auto-grow the central junction so wide legs don't overlap
    # (one big asphalt slab can be 20+ m wide perpendicular to leg axis).
    legs_for_calc = {a: c for a, c in legs.items()
                     if (c["in"] or c["out"])}
    legs_with_lane_dict = {
        a: {"in":  [dict(lanes=links[l]["lanes"]) for l in c["in"]],
            "out": [dict(lanes=links[l]["lanes"]) for l in c["out"]]}
        for a, c in legs_for_calc.items()
    }
    JR = compute_junct_radius(legs_with_lane_dict)

    ax.set_facecolor(C_BG)
    ax.set_aspect("equal")
    R = JR + LEG_LEN + 18
    ax.set_xlim(-R, R); ax.set_ylim(-R, R)
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_edgecolor("#aaa"); s.set_linewidth(0.8)

    # Light grid
    grid_step = 10
    rng_max = int(math.ceil(R / grid_step) * grid_step)
    for v in range(-rng_max, rng_max + 1, grid_step):
        ax.axhline(v, color="#dbe1e8", lw=0.4, zorder=0)
        ax.axvline(v, color="#dbe1e8", lw=0.4, zorder=0)

    # ─── Junction circle: light backdrop for turn arcs ─────
    ax.add_patch(plt.Circle((0, 0), JR * 0.85,
                             fc="#f8f4ec", ec=C_JUNC,
                             lw=1.1, zorder=11))

    # ─── Draw each leg ─────
    label_idx = [0]
    leg_labels = []
    link_positions = {}
    for ang_deg, content in legs.items():
        in_items = [dict(lid=l, cls=cls(l), lanes=links[l]["lanes"],
                         cap=links[l]["cap"]) for l in content["in"]]
        out_items = [dict(lid=l, cls=cls(l), lanes=links[l]["lanes"],
                          cap=links[l]["cap"]) for l in content["out"]]
        draw_leg(ax, ang_deg, in_items, out_items, label_idx, leg_labels,
                 variant, junct_r=JR, link_positions=link_positions)

    # ─── Per-lane road-marking turn arrows (replaces central arcs) ─────
    paint_lane_turn_markers(ax, JR, legs, link_positions, variant, lane_assign)
    draw_central_node_chip(ax, nid, JR)

    # ─── Traffic light icon (NE of junction) ─────
    tlx, tly = JR * 0.85 + 3, JR * 0.85 + 3
    ax.add_patch(plt.Rectangle((tlx - 1.1, tly - 2.6), 2.2, 5.2,
                                fc="#1a1a1a", ec="white", lw=0.9, zorder=20))
    ax.add_patch(plt.Circle((tlx, tly + 1.5), 0.7,
                             fc=C_RED, ec="white", lw=0.4, zorder=21))
    ax.add_patch(plt.Circle((tlx, tly),       0.7,
                             fc="#888",  ec="white", lw=0.4, zorder=21))
    ax.add_patch(plt.Circle((tlx, tly - 1.5), 0.7,
                             fc=C_GREEN, ec="white", lw=0.4, zorder=21))

    # ─── Compass rose ────
    cx_c, cy_c = -R + 9, R - 9
    ax.add_patch(plt.Circle((cx_c, cy_c), 6, fc=C_PAPER, ec=C_TEXT,
                             lw=0.9, zorder=10))
    for ang, lbl in [(90, "N"), (0, "E"), (270, "S"), (180, "W")]:
        rx = cx_c + 5 * math.cos(math.radians(ang))
        ry = cy_c + 5 * math.sin(math.radians(ang))
        ax.text(rx, ry, lbl, fontsize=8, fontweight="bold", color=C_TEXT,
                ha="center", va="center", zorder=11)
    ax.annotate("", xy=(cx_c, cy_c + 4), xytext=(cx_c, cy_c),
                arrowprops=dict(arrowstyle="-|>", color=C_TEXT, lw=1.5,
                                mutation_scale=12), zorder=11)

    # ─── Road-paint marker legend (below compass) ────
    leg_y0 = cy_c - 12
    ax.text(cx_c, leg_y0 + 2, "Стрелки на полосах = разреш. направления",
            ha="center", fontsize=6.5, color=C_TEXT, fontweight="bold",
            zorder=11)
    legend_items = [("straight", "прямо"),
                    ("left",     "налево"),
                    ("right",    "направо")]
    for i, (kind, lbl) in enumerate(legend_items):
        y = leg_y0 - 1 - i * 3.0
        # mini road-paint arrow as legend swatch
        base_x = cx_c - 5
        if kind == "straight":
            angle_local = 0
        elif kind == "left":
            angle_local = math.radians(60)
        else:
            angle_local = math.radians(-60)
        paint_road_marking_arrow(
            ax, (base_x, y), np.array([1.0, 0.0]), np.array([0.0, 1.0]),
            angle_local, color=C_TEXT, lw=1.4,
            shaft_len=1.6, head_len=0.9, zorder=11)
        ax.text(cx_c + 1, y, lbl, fontsize=6.5, color=C_TEXT,
                va="center", ha="left", zorder=11)
    ax.text(cx_c, leg_y0 - 12, "U-разворот не показан",
            ha="center", fontsize=6, color="#888", zorder=11)

    # ─── Scale bar (10 m) ─────
    sx, sy = R - 18, -R + 5
    ax.plot([sx, sx + 10], [sy, sy], color=C_TEXT, lw=2)
    for xv in (sx, sx + 10):
        ax.plot([xv, xv], [sy - 0.5, sy + 0.5], color=C_TEXT, lw=2)
    ax.text(sx + 5, sy + 1.5, "10 m", ha="center", fontsize=8, color=C_TEXT)

    # ─── Title ────
    incnt = {"corridor": 0, "brt_m": 0, "brt_c": 0, "cross": 0, "walk": 0}
    for l in in_lids: incnt[cls(l)] += 1
    dnl_tot = sum(len(links[l]["dnl"]) for l in in_lids)
    variant_title = ("MEDIAN BRT (центральная выделенная)"
                     if variant == "median"
                     else "CURBSIDE BRT (общая полоса у бордюра)")
    street_name = NODE_NAMES.get(str(nid), "").strip()
    if street_name:
        title_line1 = f"{street_name}    (узел {nid})"
    else:
        title_line1 = f"СХЕМА УЗЛА  {nid}"
    ax.set_title(
        f"{title_line1}\nВАРИАНТ: {variant_title}     "
        f"UTM-43N ({cx_real/1000:.3f},  {cy_real/1000:.3f}) km",
        color=C_TEXT, fontsize=12, fontweight="bold", pad=10,
    )
    ax.text(0, R - 2,
            f"in={len(in_lids)} / out={len(out_lids)}   |   "
            f"corridor={incnt['corridor']}, brt={incnt['brt_m']+incnt['brt_c']}, "
            f"cross={incnt['cross']}, walk={incnt['walk']}   |   "
            f"DNL={dnl_tot} запретов",
            color=C_TEXT, fontsize=9.5, ha="center", va="top",
            bbox=dict(boxstyle="round,pad=0.3", fc="#fffbe6", ec=C_TEXT,
                      lw=0.6, alpha=0.95))

    # ─── Side table ────
    ax_tbl.set_facecolor(C_PAPER)
    ax_tbl.set_xticks([]); ax_tbl.set_yticks([])
    for s in ax_tbl.spines.values():
        s.set_edgecolor(C_TEXT); s.set_linewidth(0.8)
    ax_tbl.set_xlim(0, 1); ax_tbl.set_ylim(0, 1)

    ax_tbl.text(0.5, 0.97, "ПОДКЛЮЧЕНИЯ УЗЛА",
                ha="center", va="top", fontsize=11, fontweight="bold",
                color=C_TEXT, transform=ax_tbl.transAxes)

    headers = ["#", "Link ID", "Dir", "Класс", "Lanes", "Cap"]
    cols_x  = [0.04, 0.16, 0.42, 0.55, 0.78, 0.90]
    head_y  = 0.92
    for hx, h in zip(cols_x, headers):
        ax_tbl.text(hx, head_y, h, ha="left", va="top",
                    fontsize=8.5, fontweight="bold", color=C_TEXT,
                    transform=ax_tbl.transAxes)
    ax_tbl.plot([0.02, 0.98], [head_y - 0.025, head_y - 0.025],
                color=C_TEXT, lw=0.7, transform=ax_tbl.transAxes)

    # Class label and colour
    cls_pretty = {"corridor": ("corridor", C_ASPHALT),
                  "brt_m":    ("BRT median", C_BRT_M),
                  "brt_c":    ("BRT curb",   C_BRT_C),
                  "cross":    ("cross-str",  C_CROSS),
                  "walk":     ("walk",       "#888")}
    n_rows = len(leg_labels)
    row_h = min(0.04, (head_y - 0.05) / max(n_rows, 1))
    for ri, row in enumerate(leg_labels):
        y = head_y - 0.04 - ri * row_h
        if y < 0.04: break
        bg = "#f6f7f9" if ri % 2 == 0 else "#ffffff"
        ax_tbl.add_patch(plt.Rectangle((0.02, y - row_h*0.85), 0.96, row_h*0.85,
                                        transform=ax_tbl.transAxes,
                                        fc=bg, ec="none", zorder=1))
        cname, col = cls_pretty[row["cls"]]
        cells = [str(row["n"]), row["lid"], row["dir"], cname,
                 str(row["lanes"]), str(row["cap"])]
        for hx, cell in zip(cols_x, cells):
            colr = col if hx == cols_x[3] else C_TEXT
            ax_tbl.text(hx, y - row_h*0.45, cell, ha="left", va="center",
                        fontsize=7.8, color=colr,
                        fontweight=("bold" if hx == cols_x[3] else "normal"),
                        transform=ax_tbl.transAxes, zorder=2)
        if row["dnl"]:
            ax_tbl.text(0.97, y - row_h*0.45,
                        f"DNL:{row['dnl']}", ha="right", va="center",
                        fontsize=7, color=C_DNL,
                        fontweight="bold",
                        transform=ax_tbl.transAxes, zorder=2)

    # Legend at bottom
    leg_y = 0.04
    for li, (cl, (name, col)) in enumerate(cls_pretty.items()):
        ly = leg_y - (li // 3) * 0.025
        lx = 0.04 + (li % 3) * 0.32
        ax_tbl.add_patch(plt.Rectangle((lx, ly - 0.005), 0.025, 0.015,
                                        transform=ax_tbl.transAxes,
                                        fc=col, ec="none"))
        ax_tbl.text(lx + 0.03, ly + 0.002, name,
                    transform=ax_tbl.transAxes,
                    fontsize=7, color=C_TEXT, va="center")

    # ─── Phase diagram (bottom) — skipped in the enlarged editor layout ─────
    if ax_ph is not None:
        _draw_phase_diagram(ax_ph, incnt, variant)

    if out_path is None:
        out_dir = OUT_ROOT / variant
        out_dir.mkdir(parents=True, exist_ok=True)
        out_path = out_dir / f"{nid:04d}_schema_{variant}.png"
    else:
        out_path = Path(out_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=240, bbox_inches="tight", facecolor=C_BG)
    plt.close(fig)
    return out_path


if __name__ == "__main__":
    CORRIDOR_NODES = [178, 179, 4247, 180, 182, 2628, 186, 2776, 2113, 2115,
                      190, 192, 193, 991, 1890, 2091, 2090, 197]
    args = sys.argv[1:]
    variants = ["median", "curbside"]
    if "--variant" in args:
        i = args.index("--variant")
        variants = [args[i + 1]]
        args = args[:i] + args[i + 2:]
    if not args:
        nids = [178]
    elif args[0] == "--all":
        nids = CORRIDOR_NODES
    else:
        nids = [int(x) for x in args]
    for variant in variants:
        for nid in nids:
            p = render(nid, variant)
            if p: print(f"  saved {variant}/{p.name}")
    print(f"\nDone -> {OUT_ROOT}")
