#!/usr/bin/env python3
"""
Junction-interior trace diagram for one corridor node.

For every inbound CAR lane the script computes its assigned exit (via the
same lane-distribution heuristic as plot_node_schema.py) and draws a
smooth Bezier path from the lane's stop-line point to the matching
out-lane on the destination leg. The result shows my interpretation of
how vehicles thread through the junction.

Style: focused close-up of the junction; asphalt slabs for context, no
side table, no signal phasing. Paths are colour-coded by turn type:
  - blue   = straight ahead
  - green  = left turn
  - orange = right turn

Usage:
  python tools/plot_node_trace.py 178            # default median variant
  python tools/plot_node_trace.py --variant curbside 178 193
  python tools/plot_node_trace.py --all
"""

import math
import sys
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.lines import Line2D
import numpy as np

# Re-use as much as possible from plot_node_schema.py
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_node_schema as pns

ROOT = Path(__file__).resolve().parents[1]
OUT_ROOT = ROOT / "Visualization" / "visum_audit" / "node_schemas_v2" / "traces"
OUT_ROOT.mkdir(parents=True, exist_ok=True)

# Style
C_BG       = "#eef1f5"
C_ASPHALT  = "#404549"
C_LINE_Y   = "#f6c10a"
C_LANE     = "#ffffff"
C_JUNC     = "#1d2126"
C_TEXT     = "#101418"
C_BRT_M    = "#d62828"
C_BRT_C    = "#e07800"
C_STRAIGHT = "#118ab2"
C_LEFT     = "#2da44e"
C_RIGHT    = "#e07800"
C_UTURN    = "#9b59b6"

LANE_W   = pns.LANE_W
LEG_LEN  = pns.LEG_LEN


def classify_turn(ang_local):
    if abs(ang_local) < math.radians(22.5):
        return "straight"
    if ang_local > math.radians(135):
        return "uturn"
    if ang_local < -math.radians(135):
        return "uturn"
    if ang_local > 0:
        return "left"
    return "right"


def turn_color(kind):
    return {"straight": C_STRAIGHT, "left": C_LEFT,
            "right": C_RIGHT, "uturn": C_UTURN}[kind]


_CARDINALS = [(0, "E"), (22.5, "ENE"), (45, "NE"), (67.5, "NNE"),
              (90, "N"), (112.5, "NNW"), (135, "NW"), (157.5, "WNW"),
              (180, "W"), (202.5, "WSW"), (225, "SW"), (247.5, "SSW"),
              (270, "S"), (292.5, "SSE"), (315, "SE"), (337.5, "ESE")]


def _cardinal(angle_deg):
    a = angle_deg % 360
    return min(_CARDINALS,
               key=lambda k: min(abs(k[0] - a), 360 - abs(k[0] - a)))[1]


def _draw_trace_summary(ax_sum, rows):
    """Side panel: per in-link, each lane's destination directions."""
    ax_sum.set_facecolor("#ffffff")
    ax_sum.set_xticks([]); ax_sum.set_yticks([])
    ax_sum.set_xlim(0, 1); ax_sum.set_ylim(0, 1)
    for s in ax_sum.spines.values():
        s.set_edgecolor("#bbb"); s.set_linewidth(0.8)
    ax_sum.text(0.5, 0.985, "НАЗНАЧЕНИЯ ПОЛОС  (вход → выход)",
                ha="center", va="top", fontsize=11, fontweight="bold",
                color=C_TEXT, transform=ax_sum.transAxes)
    if not rows:
        ax_sum.text(0.5, 0.5, "нет car-заходов", ha="center", va="center",
                    color="#888", transform=ax_sum.transAxes)
        return
    total = sum(1 + len(r["lanes"]) for r in rows)
    dy = min(0.034, 0.90 / max(total, 1))
    y = 0.94
    for r in rows:
        ax_sum.text(0.03, y, f"из {r['lid']} · заход {r['dir']}",
                    ha="left", va="top", fontsize=9.5, fontweight="bold",
                    color="#1f6feb", transform=ax_sum.transAxes)
        y -= dy
        n = len(r["lanes"])
        for li, turns in enumerate(r["lanes"]):
            lab = ("осевая" if li == 0 else "бордюр" if li == n - 1
                   else f"{li + 1}")
            if turns:
                seg = "  ".join(_cardinal(dst) for _k, dst in turns)
                col = turn_color(turns[0][0])
            else:
                seg, col = "—", "#888"
            ax_sum.text(0.07, y, f"пол.{li + 1} ({lab})  →  {seg}",
                        ha="left", va="top", fontsize=9, color=col,
                        fontfamily="monospace", transform=ax_sum.transAxes)
            y -= dy
        y -= dy * 0.35


def assign_destination_lane(dst_lane_perps_out, lane_position_in_src):
    """Choose which OUT-lane on the destination leg this turn lands on.

    Lane position is preserved relative to the road centreline (the natural
    rule when no markings say otherwise): leftmost in → leftmost out, rightmost
    in → rightmost out, middle → middle.

    Note the perp orderings differ between sides: in-link lane_perps run
    LEFT→RIGHT in the driver frame, but out-link lane_perps run RIGHT→LEFT.
    So the source index (left→right) maps to the REVERSED destination index.
      src lane i of N  →  out lane (M-1) - round(i*(M-1)/(N-1))
    """
    M = len(dst_lane_perps_out)
    if M == 0:
        return None
    if M == 1:
        return dst_lane_perps_out[0]
    src_i, src_n = lane_position_in_src
    if src_n == 1:
        return dst_lane_perps_out[M // 2]
    idx = round(src_i * (M - 1) / (src_n - 1))
    idx = max(0, min(idx, M - 1))
    return dst_lane_perps_out[M - 1 - idx]


def render_trace(nid, variant="median", net=None, out_path=None,
                 lane_assign=None, summary=False):
    """Draw lane-to-lane turn threads through one junction.

    net: optional pre-loaded (nodes, links, in_of, out_of) tuple (e.g. an
         edited, not-yet-saved network from matsim_net.Network.render_tuple()).
    out_path: optional explicit PNG destination.
    lane_assign: optional {in_link_id: [[exit_link_ids per lane], ...]} — when
         given, each lane's threads follow it instead of the auto heuristic.
    summary: when True the figure is laid out wide (smaller square drawing) with
         a side panel summarising each lane's destinations (used by the editor).
    """
    nid_s = str(nid)
    nodes_v, links_v, in_of, out_of = (net if net is not None
                                       else pns.load_network(variant))
    # Inject globals so we can re-use pns.cls() etc.
    pns.nodes  = nodes_v
    pns.links  = links_v
    pns.in_of  = in_of
    pns.out_of = out_of

    if nid_s not in nodes_v:
        print(f"  SKIP {nid} ({variant}): not in network")
        return None

    cx_real, cy_real = nodes_v[nid_s]
    in_lids = in_of.get(nid_s, [])
    out_lids = out_of.get(nid_s, [])

    # Build legs (snap bearings, same as schema)
    legs = {}
    for lid in in_lids:
        b = pns.snap(pns.bearing_in(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["in"].append(lid)
    for lid in out_lids:
        b = pns.snap(pns.bearing_out(lid, nid_s))
        legs.setdefault(b, {"in": [], "out": []})["out"].append(lid)
    legs = dict(sorted(legs.items()))
    if not legs:
        print(f"  SKIP {nid}: no legs"); return None

    # Auto junction radius
    legs_for_calc = {a: {"in":  [dict(lanes=links_v[l]["lanes"]) for l in c["in"]],
                          "out": [dict(lanes=links_v[l]["lanes"]) for l in c["out"]]}
                     for a, c in legs.items()}
    JR = pns.compute_junct_radius(legs_for_calc)

    # ─── Figure: just the junction interior, focused ────────────────────────
    if summary:
        fig = plt.figure(figsize=(15, 8.2), facecolor=C_BG)
        gs = fig.add_gridspec(1, 2, width_ratios=[1.5, 1.0],
                              left=0.02, right=0.985, top=0.92, bottom=0.02,
                              wspace=0.05)
        ax = fig.add_subplot(gs[0, 0])
        ax_sum = fig.add_subplot(gs[0, 1])
    else:
        fig, ax = plt.subplots(figsize=(11, 11), facecolor=C_BG)
        ax_sum = None
    ax.set_facecolor(C_BG)
    ax.set_aspect("equal")
    R = JR + 14    # tight view: junction + small leg stubs only
    ax.set_xlim(-R, R); ax.set_ylim(-R, R)
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_edgecolor("#aaa"); s.set_linewidth(0.8)

    # Grid
    grid_step = 5
    rng = int(math.ceil(R / grid_step) * grid_step)
    for v in range(-rng, rng + 1, grid_step):
        ax.axhline(v, color="#dbe1e8", lw=0.3, zorder=0)
        ax.axvline(v, color="#dbe1e8", lw=0.3, zorder=0)

    # ─── Draw short leg stubs (asphalt only) so the entry/exit positions are visible
    leg_stub_len = 13  # short stub
    link_positions = {}
    leg_geom = {}     # angle -> dict(in_lanes, out_lanes, ux, uy, rot, half)
    for ang_deg, content in legs.items():
        a = math.radians(ang_deg)
        ux, uy = math.cos(a), math.sin(a)
        rot = np.array([[ux, -uy], [uy, ux]])
        in_items = sorted(
            [dict(lid=l, cls=pns.cls(l), lanes=links_v[l]["lanes"]) for l in content["in"]],
            key=lambda d: {"corridor": 1 if variant == "median" else 0,
                            "brt_m": 0 if variant == "median" else 1,
                            "brt_c": 0 if variant == "median" else 1,
                            "cross": 1 if variant == "median" else 0,
                            "walk": 3}.get(d["cls"], 9))
        out_items = sorted(
            [dict(lid=l, cls=pns.cls(l), lanes=links_v[l]["lanes"]) for l in content["out"]],
            key=lambda d: {"corridor": 1 if variant == "curbside" else 0,
                            "brt_m": 0 if variant == "curbside" else 1,
                            "brt_c": 0 if variant == "curbside" else 1,
                            "cross": 1 if variant == "curbside" else 0,
                            "walk": 3}.get(d["cls"], 9))

        in_lanes  = sum(d["lanes"] for d in in_items)
        out_lanes = sum(d["lanes"] for d in out_items)
        total = in_lanes + out_lanes
        if total == 0:
            continue
        half = total * LANE_W / 2.0

        # asphalt slab (short)
        slab = np.array([[JR, -half], [JR, +half],
                         [JR + leg_stub_len, +half], [JR + leg_stub_len, -half]])
        pts = slab @ rot.T
        ax.add_patch(plt.Polygon(pts, closed=True, fc=C_ASPHALT,
                                  ec="none", zorder=2))

        # ─── Place per-link lane positions and BRT strips, with lane markings ───
        def draw_link_group(items_list, dir_tag, cur_start):
            """Draws BRT strip per link, exports lane_perps, paints separators.
            Returns updated cur position."""
            cur_local = cur_start
            prev_in_group = False
            for item in items_list:
                # Solid white separator between same-direction adjacent links
                if prev_in_group:
                    seg = np.array([[JR + 0.5, cur_local],
                                    [JR + leg_stub_len - 0.5, cur_local]])
                    pw = seg @ rot.T
                    ax.plot(pw[:, 0], pw[:, 1], color=C_LANE, lw=1.2,
                            zorder=4, solid_capstyle="butt")

                lane_perps_x = [cur_local + (li + 0.5) * LANE_W
                                for li in range(item["lanes"])]
                link_positions[item["lid"]] = dict(
                    leg_angle=ang_deg, dir=dir_tag, lane_perps=lane_perps_x,
                    lanes=item["lanes"], rot=rot, half=half)

                # BRT strip background
                if item["cls"] in ("brt_m", "brt_c"):
                    col = C_BRT_M if item["cls"] == "brt_m" else C_BRT_C
                    strip = np.array([[JR, cur_local],
                                      [JR, cur_local + item["lanes"]*LANE_W],
                                      [JR + leg_stub_len, cur_local + item["lanes"]*LANE_W],
                                      [JR + leg_stub_len, cur_local]])
                    p = strip @ rot.T
                    ax.add_patch(plt.Polygon(p, closed=True, fc=col, ec="none",
                                              alpha=0.9, zorder=3))

                # Dashed white separators between lanes inside this link
                for li in range(1, item["lanes"]):
                    y_sep = cur_local + li * LANE_W
                    seg = np.array([[JR + 1.2, y_sep],
                                    [JR + leg_stub_len - 1.2, y_sep]])
                    pw = seg @ rot.T
                    ax.plot(pw[:, 0], pw[:, 1], color=C_LANE, lw=1.0,
                            ls=(0, (3.0, 2.5)), zorder=4)

                cur_local += item["lanes"] * LANE_W
                prev_in_group = True
            return cur_local

        cur = draw_link_group(out_items, "out", -half)

        # Yellow double centre line between OUT and IN sides
        if in_lanes > 0 and out_lanes > 0:
            mid = -half + out_lanes * LANE_W
            for off in (-0.35, +0.35):
                ln = np.array([[JR + 0.5, mid + off],
                                [JR + leg_stub_len - 0.5, mid + off]])
                lnw = ln @ rot.T
                ax.plot(lnw[:, 0], lnw[:, 1], color=C_LINE_Y, lw=0.9, zorder=4)

        cur = draw_link_group(in_items, "in", cur)

        leg_geom[ang_deg] = dict(ux=ux, uy=uy, rot=rot, half=half,
                                  in_lanes=in_lanes, out_lanes=out_lanes)

        # cardinal label
        far = np.array([JR + leg_stub_len + 5, 0]) @ rot.T
        keys = [(0, "E"), (22.5, "ENE"), (45, "NE"), (67.5, "NNE"),
                (90, "N"), (112.5, "NNW"), (135, "NW"), (157.5, "WNW"),
                (180, "W"), (202.5, "WSW"), (225, "SW"), (247.5, "SSW"),
                (270, "S"), (292.5, "SSE"), (315, "SE"), (337.5, "ESE")]
        nearest = min(keys, key=lambda k: min(abs(k[0]-ang_deg),
                                              abs(k[0]-ang_deg-360),
                                              abs(k[0]-ang_deg+360)))
        ax.text(far[0], far[1], nearest[1], color=C_TEXT, fontsize=11,
                fontweight="bold", ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.3", fc="#fffbe6",
                          ec=C_TEXT, lw=0.8))

    # ─── Junction backdrop (very faint) ────
    ax.add_patch(plt.Circle((0, 0), JR * 0.97, fc="#f4ede0",
                             ec="#888", lw=0.6, ls="--", zorder=1))

    # ─── For each in CAR link, distribute turns to lanes & draw bezier paths ──
    angles = sorted(legs.keys())
    out_leg_of = {o: ang for ang in legs for o in legs[ang]["out"]}
    path_count = 0
    trace_rows = []
    for lid, pos in link_positions.items():
        if pos["dir"] != "in" or pns.cls(lid) not in ("corridor", "cross"):
            continue
        if "car" not in links_v[lid]["modes"]:   # car turns only
            continue
        leg_ang_deg = pos["leg_angle"]
        a = math.radians(leg_ang_deg)
        ux, uy = math.cos(a), math.sin(a)
        rot = pos["rot"]
        fwd_w = np.array([-ux, -uy])
        per_w = np.array([ uy, -ux])

        in_dnl = links_v[lid]["dnl"]
        lane_perps = pos["lane_perps"]
        N = len(lane_perps)

        if lane_assign and lid in lane_assign:
            per_lane_exits = lane_assign[lid]
            assignments = []
            for li in range(N):
                exits = per_lane_exits[li] if li < len(per_lane_exits) else []
                seen, turns = set(), []
                for e in exits:
                    dst_ang = out_leg_of.get(e)
                    if dst_ang is None or dst_ang == leg_ang_deg or dst_ang in seen:
                        continue
                    seen.add(dst_ang)
                    dx = math.cos(math.radians(dst_ang)); dy = math.sin(math.radians(dst_ang))
                    al = math.atan2(dx*per_w[0] + dy*per_w[1],
                                    dx*fwd_w[0] + dy*fwd_w[1])
                    turns.append((al, dst_ang))
                assignments.append(turns)
        else:
            allowed = []
            for dst_ang in angles:
                if dst_ang == leg_ang_deg:
                    continue
                any_ok = any(
                    pns.cls(out_lid) in ("corridor", "cross") and out_lid not in in_dnl
                    and "car" in links_v[out_lid]["modes"]
                    for out_lid in legs[dst_ang]["out"])
                if not any_ok:
                    continue
                dx = math.cos(math.radians(dst_ang)); dy = math.sin(math.radians(dst_ang))
                ang_local = math.atan2(dx*per_w[0] + dy*per_w[1],
                                        dx*fwd_w[0] + dy*fwd_w[1])
                allowed.append((ang_local, dst_ang))
            if not allowed:
                continue
            allowed.sort(key=lambda t: -t[0])
            assignments = pns._distribute_turns_to_lanes(N, allowed)

        if summary:
            trace_rows.append({
                "lid": lid, "dir": _cardinal(leg_ang_deg),
                "lanes": [[(classify_turn(al), dst) for al, dst in assignments[li]]
                          for li in range(N)],
            })

        for lane_i, lane_perp in enumerate(lane_perps):
            turns = assignments[lane_i]
            for ang_local, dst_ang in turns:
                # Stop-line point in lane local, transformed to world
                start_local = np.array([JR, lane_perp])
                start_w = start_local @ rot.T

                # Find a matching OUT-lane on destination leg
                dst_geom = leg_geom.get(dst_ang)
                if dst_geom is None:
                    continue
                # Iterate destination OUT car-links, pick the one with same class
                src_cls = pns.cls(lid)
                dst_out_links = [l for l in legs[dst_ang]["out"]
                                 if pns.cls(l) in ("corridor", "cross")
                                 and l not in in_dnl]
                if not dst_out_links:
                    continue
                # Prefer same-class destination, fallback to anything allowed
                same_class = [l for l in dst_out_links if pns.cls(l) == src_cls]
                dst_link = (same_class or dst_out_links)[0]
                dst_pos = link_positions.get(dst_link)
                if dst_pos is None:
                    continue
                dst_lane_perp = assign_destination_lane(dst_pos["lane_perps"],
                                                        (lane_i, N))
                if dst_lane_perp is None:
                    continue
                end_local_dst = np.array([JR, dst_lane_perp])
                end_w = end_local_dst @ dst_pos["rot"].T

                # Bezier: control points along driver forward at start and
                # reverse-forward at end, tightness depending on turn sharpness.
                dst_rad = math.radians(dst_ang)
                fwd_start = -np.array([ux, uy])         # into junction
                fwd_end   =  np.array([math.cos(dst_rad), math.sin(dst_rad)])  # out of junction along dst leg
                chord = np.linalg.norm(end_w - start_w)
                tightness = 0.5 * chord
                ctl1 = start_w + fwd_start * tightness
                ctl2 = end_w   - fwd_end   * tightness

                # Cubic Bezier
                t = np.linspace(0, 1, 80)
                bx = ((1-t)**3 * start_w[0] + 3*(1-t)**2 * t * ctl1[0]
                      + 3*(1-t)*t**2 * ctl2[0] + t**3 * end_w[0])
                by = ((1-t)**3 * start_w[1] + 3*(1-t)**2 * t * ctl1[1]
                      + 3*(1-t)*t**2 * ctl2[1] + t**3 * end_w[1])

                kind = classify_turn(ang_local)
                col = turn_color(kind)
                ax.plot(bx, by, color=col, lw=1.6, alpha=0.85, zorder=10)
                # Arrowhead at the end
                ddx, ddy = bx[-1] - bx[-3], by[-1] - by[-3]
                ax.annotate("", xy=(bx[-1], by[-1]),
                            xytext=(bx[-1] - ddx*3, by[-1] - ddy*3),
                            arrowprops=dict(arrowstyle="-|>", color=col,
                                            lw=1.6, mutation_scale=9),
                            zorder=11)
                path_count += 1

    # ─── Centre node chip ────
    ax.add_patch(plt.Circle((0, 0), JR * 0.12, fc="white", ec=C_TEXT,
                             lw=0.9, zorder=20))
    ax.text(0, 0, str(nid), color=C_TEXT, fontsize=9,
            fontweight="bold", ha="center", va="center", zorder=21)

    # ─── Title ────
    street = pns.NODE_NAMES.get(nid_s, f"NODE {nid}")
    var_title = "MEDIAN BRT" if variant == "median" else "CURBSIDE BRT"
    ax.set_title(
        f"ТРАССИРОВКА УЗЛА  {nid}    {var_title}\n{street}\n"
        f"({path_count} car-маршрутов)",
        color=C_TEXT, fontsize=12, fontweight="bold", pad=12)

    # ─── Legend ────
    legend = [
        Line2D([0], [0], color=C_LEFT,     lw=2.5, label="левый поворот"),
        Line2D([0], [0], color=C_STRAIGHT, lw=2.5, label="прямо"),
        Line2D([0], [0], color=C_RIGHT,    lw=2.5, label="правый поворот"),
        mpatches.Patch(facecolor=C_BRT_M,  label="BRT median lane"),
        mpatches.Patch(facecolor=C_BRT_C,  label="BRT curbside lane"),
        mpatches.Patch(facecolor=C_ASPHALT, label="асфальт"),
    ]
    ax.legend(handles=legend, loc="lower center", ncol=3, fontsize=9,
              facecolor="white", edgecolor="#bbb", framealpha=0.96,
              bbox_to_anchor=(0.5, -0.08))

    if ax_sum is not None:
        _draw_trace_summary(ax_sum, trace_rows)

    if out_path is None:
        out_dir = OUT_ROOT / variant
        out_dir.mkdir(parents=True, exist_ok=True)
        out_path = out_dir / f"{nid:04d}_trace_{variant}.png"
    else:
        out_path = Path(out_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=220, bbox_inches="tight", facecolor=C_BG)
    plt.close(fig)
    return out_path


if __name__ == "__main__":
    CORRIDOR_NODES = [178, 179, 4247, 180, 182, 2628, 186, 2776, 2113, 2115,
                      190, 192, 193, 991, 1890, 2091, 2090, 197]
    args = sys.argv[1:]
    variants = ["median", "curbside"]
    if "--variant" in args:
        i = args.index("--variant"); variants = [args[i+1]]
        args = args[:i] + args[i+2:]
    if not args:
        nids = [178]
    elif args[0] == "--all":
        nids = CORRIDOR_NODES
    else:
        nids = [int(x) for x in args]
    for variant in variants:
        for nid in nids:
            p = render_trace(nid, variant)
            if p:
                print(f"  saved {variant}/{p.name}")
    print(f"\nDone -> {OUT_ROOT}")
