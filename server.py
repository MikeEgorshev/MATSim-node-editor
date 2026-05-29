#!/usr/bin/env python3
"""
MATSim corridor node editor — local web backend (stdlib only).

Holds one in-memory matsim_net.Network for the chosen BRT variant. The browser
edits links (permlanes / capacity) and turn restrictions (disallowedNextLinks)
on individual junctions, re-renders the engineering schema via
plot_node_schema.render(), and finally writes the edited network back to disk
(with a timestamped backup).

Run:
  python server.py --scenarios /path/to/MATSim_BRT_Raimbek/scenarios --variant median
  -> open http://127.0.0.1:8000

The --scenarios directory must contain the per-variant sub-folders
(rayimbek_visum_median / rayimbek_visum_curbside / rayimbek_visum), each with a
network_with_pt.xml. Those data files live in the modelling repo, not here.
"""

import argparse
import datetime
import json
import math
import shutil
import sys
import threading
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import matsim_net          # noqa: E402
import matsim_lanes        # noqa: E402
import plot_node_schema as pns   # noqa: E402
import plot_node_trace as pnt    # noqa: E402

INDEX_HTML = HERE / "index.html"

# Each variant maps to a sub-folder under the --scenarios dir (set in main()).
VARIANT_SUBDIR = {
    "median":   "rayimbek_visum_median",
    "curbside": "rayimbek_visum_curbside",
    "baseline": "rayimbek_visum",
}
NETWORK_BY_VARIANT = {}   # variant -> network_with_pt.xml Path; filled in main()


def variant_dir(variant):
    return NETWORK_BY_VARIANT[variant].parent


CARDINALS = [(0, "E"), (22.5, "ENE"), (45, "NE"), (67.5, "NNE"),
             (90, "N"), (112.5, "NNW"), (135, "NW"), (157.5, "WNW"),
             (180, "W"), (202.5, "WSW"), (225, "SW"), (247.5, "SSW"),
             (270, "S"), (292.5, "SSE"), (315, "SE"), (337.5, "ESE")]


def cardinal(angle_deg):
    a = angle_deg % 360
    return min(CARDINALS,
               key=lambda k: min(abs(k[0] - a), 360 - abs(k[0] - a)))[1]


CORRIDOR_NODES = [178, 179, 4247, 180, 182, 2628, 186, 2776, 2113, 2115,
                  190, 192, 193, 991, 1890, 2091, 2090, 197]

NAMES = {}
_names_path = HERE / "node_street_names.json"
if _names_path.exists():
    NAMES = json.loads(_names_path.read_text(encoding="utf-8"))


class Editor:
    """Mutable editor state, guarded by a lock (single network at a time)."""

    def __init__(self, variant):
        self.lock = threading.Lock()
        self.variant = None
        self.net = None
        self.lanes = None
        self.dirty = False
        self._rt = None
        self.load(variant)

    def load(self, variant):
        if variant not in NETWORK_BY_VARIANT:
            raise ValueError(f"unknown variant {variant!r}")
        path = NETWORK_BY_VARIANT[variant]
        print(f"Loading {variant} from {path} ...")
        self.net = matsim_net.Network(path)
        self.variant = variant
        self.net_path = path
        self.lanes_path = variant_dir(variant) / "lanes.xml"
        self.config_path = variant_dir(variant) / "config.xml"
        self.lanes = matsim_lanes.Lanes.read(self.lanes_path)
        self.dirty = False
        self._rt = None
        print(f"  {len(self.net.nodes):,} nodes, {len(self.net.link_el):,} links, "
              f"{len(self.lanes.turns)} lane assignments")

    # ── cached render tuple / shared geometry ────────────────────────────────

    def _rtuple(self):
        if self._rt is None:
            self._rt = self.net.render_tuple()
        return self._rt

    def _set_pns_globals(self):
        pns.nodes, pns.links, pns.in_of, pns.out_of = self._rtuple()

    def _seg_dir(self, lid, nid):
        """Cardinal of the link's far end as seen from this node (in or out)."""
        L = self.net.link_el[lid]
        other = L.get("from") if L.get("to") == nid else L.get("to")
        nx, ny = self.net.nodes[nid]
        ox, oy = self.net.nodes[other]
        return cardinal(math.degrees(math.atan2(oy - ny, ox - nx)))

    def node_lane_assign(self, nid):
        """{car in-link: [[exit ids per lane], ...]} — stored lanes else auto seed."""
        self._set_pns_globals()
        seed = pns.default_lane_assignment_for_node(str(nid))
        return {lid: (self.lanes.turns[lid] if lid in self.lanes else dft)
                for lid, dft in seed.items()}

    # ── reads ──────────────────────────────────────────────────────────────

    def corridor(self):
        present = [str(n) for n in CORRIDOR_NODES if str(n) in self.net.nodes]
        present.sort(key=lambda n: self.net.nodes[n][0])   # west -> east
        return {
            "variant": self.variant,
            "dirty": self.dirty,
            "variants": list(NETWORK_BY_VARIANT.keys()),
            "nodes": [{"id": n, "name": NAMES.get(n, ""),
                       "x": self.net.nodes[n][0], "y": self.net.nodes[n][1]}
                      for n in present],
        }

    def node_detail(self, nid):
        nid = str(nid)
        if nid not in self.net.nodes:
            return None
        in_lids = self.net.in_of.get(nid, [])
        out_lids = self.net.out_of.get(nid, [])
        in_links = [self.net.link_record(l) for l in in_lids]
        out_links = [self.net.link_record(l) for l in out_lids]
        for rec in in_links + out_links:
            rec["dir"] = self._seg_dir(rec["id"], nid)

        # car turn matrix: for each car in-link, each car out-link + allowed flag
        turns = []
        for il in in_links:
            if "car" not in il["modes"] or il["is_brt"]:
                continue
            forbidden = set(il["dnl_next"])
            for ol in out_links:
                if "car" not in ol["modes"] or ol["is_brt"]:
                    continue
                turns.append({
                    "in": il["id"], "out": ol["id"],
                    "allowed": ol["id"] not in forbidden,
                    "uturn": ol["to"] == il["from"],
                })
        # per-lane turn assignment: for each car in-link, its lanes + candidates
        assign = self.node_lane_assign(nid)
        car_out = [ol for ol in out_links
                   if "car" in ol["modes"] and not ol["is_brt"]]
        lane_links = []
        for il in in_links:
            if il["id"] not in assign:
                continue
            candidates = [{"id": ol["id"], "dir": ol["dir"],
                           "uturn": ol["to"] == il["from"]}
                          for ol in car_out]
            lane_links.append({
                "id": il["id"], "dir": il["dir"],
                "nlanes": max(int(round(il["permlanes"])), 1),
                "per_lane": assign[il["id"]],
                "candidates": candidates,
            })

        return {
            "id": nid, "name": NAMES.get(nid, ""),
            "x": self.net.nodes[nid][0], "y": self.net.nodes[nid][1],
            "variant": self.variant, "dirty": self.dirty,
            "in_links": in_links, "out_links": out_links,
            "turns": turns, "lane_links": lane_links,
        }

    # ── writes ─────────────────────────────────────────────────────────────

    def apply(self, nid, payload):
        changed = 0
        net_touched = False
        for lid, edits in (payload.get("links") or {}).items():
            if lid not in self.net.link_el:
                continue
            if "permlanes" in edits:
                self.net.set_attr(lid, "permlanes", edits["permlanes"])
                changed += 1; net_touched = True
            if "capacity" in edits:
                self.net.set_attr(lid, "capacity", edits["capacity"])
                changed += 1; net_touched = True
            if "freespeed" in edits:
                self.net.set_attr(lid, "freespeed", edits["freespeed"])
                changed += 1; net_touched = True
        for t in (payload.get("turns") or []):
            if t["in"] in self.net.link_el and t["out"] in self.net.link_el:
                self.net.toggle_next_link(t["in"], t["out"],
                                          mode="car", allowed=bool(t["allowed"]))
                changed += 1; net_touched = True
        for lid, per_lane in (payload.get("lanes") or {}).items():
            if lid in self.net.link_el:
                self.lanes.set_link(lid, per_lane); changed += 1
        if net_touched:
            self._rt = None            # network changed -> rebuild render tuple
        if changed:
            self.dirty = True
        return changed

    def render_png(self, nid):
        fig_path = HERE / ".render.png"
        lane_assign = self.node_lane_assign(nid)
        pns.render(int(nid), self.variant, net=self._rtuple(), out_path=fig_path,
                   lane_assign=lane_assign, show_phase=False)
        return fig_path.read_bytes()

    def render_trace_png(self, nid):
        fig_path = HERE / ".trace.png"
        lane_assign = self.node_lane_assign(nid)
        pnt.render_trace(int(nid), self.variant, net=self._rtuple(),
                         out_path=fig_path, lane_assign=lane_assign, summary=True)
        return fig_path.read_bytes()

    def _patch_config(self):
        """Ensure network.laneDefinitionsFile and qsim.useLanes are set."""
        tree = ET.parse(str(self.config_path))
        root = tree.getroot()

        def module(name):
            for m in root.findall("module"):
                if m.get("name") == name:
                    return m
            m = ET.SubElement(root, "module"); m.set("name", name)
            return m

        def ensure_param(mod, pname, pval):
            for p in mod.findall("param"):
                if p.get("name") == pname:
                    if p.get("value") != pval:
                        p.set("value", pval)
                        return f"{mod.get('name')}.{pname} -> {pval}"
                    return None
            p = ET.SubElement(mod, "param")
            p.set("name", pname); p.set("value", pval)
            return f"+{mod.get('name')}.{pname}={pval}"

        changes = [c for c in (
            ensure_param(module("network"), "laneDefinitionsFile", "lanes.xml"),
            ensure_param(module("qsim"), "useLanes", "true")) if c]
        if changes:
            stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
            shutil.copy2(str(self.config_path), f"{self.config_path}.bak-{stamp}")
            body = ET.tostring(root, encoding="unicode")
            head = ('<?xml version="1.0" ?>\n<!DOCTYPE config SYSTEM '
                    '"http://www.matsim.org/files/dtd/config_v2.dtd">\n')
            self.config_path.write_text(head + body, encoding="utf-8")
        return {"config": str(self.config_path), "changes": changes}

    def save(self):
        result = {}
        net_target = self.net.save(backup=True)
        nbaks = sorted(net_target.parent.glob(net_target.name + ".bak-*"))
        result["network"] = {"saved": str(net_target),
                             "backup": str(nbaks[-1]) if nbaks else None}
        if self.lanes.turns:
            lt, warns = self.lanes.save(self.net, self.lanes_path, backup=True)
            lbaks = sorted(lt.parent.glob(lt.name + ".bak-*"))
            result["lanes"] = {"saved": str(lt),
                               "backup": str(lbaks[-1]) if lbaks else None,
                               "links": len(self.lanes.turns), "warnings": warns}
            result["config"] = self._patch_config()
        self.dirty = False
        return result


EDITOR = None   # set in main()


class Handler(BaseHTTPRequestHandler):
    server_version = "MatsimNodeEditor/0.1"

    def log_message(self, fmt, *args):
        print("  ", self.address_string(), fmt % args)

    # ── helpers ──────────────────────────────────────────────────────────
    def _send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, data, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    # ── routes ───────────────────────────────────────────────────────────
    def do_GET(self):
        path = self.path.split("?", 1)[0]
        try:
            if path in ("/", "/index.html"):
                self._send_bytes(INDEX_HTML.read_bytes(),
                                 "text/html; charset=utf-8")
            elif path == "/api/corridor":
                with EDITOR.lock:
                    self._send_json(EDITOR.corridor())
            elif path.startswith("/api/node/"):
                nid = path[len("/api/node/"):]
                with EDITOR.lock:
                    detail = EDITOR.node_detail(nid)
                if detail is None:
                    self._send_json({"error": f"node {nid} not found"}, 404)
                else:
                    self._send_json(detail)
            elif path.startswith("/api/render/"):
                nid = path[len("/api/render/"):].removesuffix(".png")
                with EDITOR.lock:
                    data = EDITOR.render_png(nid)
                self._send_bytes(data, "image/png")
            elif path.startswith("/api/trace/"):
                nid = path[len("/api/trace/"):].removesuffix(".png")
                with EDITOR.lock:
                    data = EDITOR.render_trace_png(nid)
                self._send_bytes(data, "image/png")
            else:
                self._send_json({"error": "not found"}, 404)
        except Exception as e:   # surface errors to the browser console
            import traceback; traceback.print_exc()
            self._send_json({"error": str(e)}, 500)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            if path.startswith("/api/node/"):
                nid = path[len("/api/node/"):]
                payload = self._read_json()
                with EDITOR.lock:
                    changed = EDITOR.apply(nid, payload)
                self._send_json({"ok": True, "changed": changed,
                                 "dirty": EDITOR.dirty})
            elif path == "/api/variant":
                variant = self._read_json().get("variant")
                with EDITOR.lock:
                    EDITOR.load(variant)
                    self._send_json(EDITOR.corridor())
            elif path == "/api/save":
                with EDITOR.lock:
                    res = EDITOR.save()
                self._send_json({"ok": True, **res})
            else:
                self._send_json({"error": "not found"}, 404)
        except Exception as e:
            import traceback; traceback.print_exc()
            self._send_json({"error": str(e)}, 500)


def main():
    global EDITOR
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenarios", required=True, type=Path,
                    help="directory holding the per-variant scenario sub-folders")
    ap.add_argument("--variant", default="median",
                    choices=list(VARIANT_SUBDIR.keys()))
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()

    scen = args.scenarios.expanduser().resolve()
    for v, sub in VARIANT_SUBDIR.items():
        NETWORK_BY_VARIANT[v] = scen / sub / "network_with_pt.xml"
    missing = [str(p) for p in NETWORK_BY_VARIANT.values() if not p.exists()]
    if missing:
        ap.error("network file(s) not found:\n  " + "\n  ".join(missing))

    EDITOR = Editor(args.variant)
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"\nNode editor on http://{args.host}:{args.port}  "
          f"(variant: {args.variant})\nCtrl+C to stop.\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nstopping.")
        srv.shutdown()


if __name__ == "__main__":
    main()
