#!/usr/bin/env python3
"""
MATSim lanesDefinitions_v2.0 model for per-lane turn assignment.

Editor-facing model is intentionally simple:

    lanes.turns[in_link_id] = [ [exit_link_id, ...],   # physical lane 0 (leftmost / centreline side)
                                [exit_link_id, ...],   # physical lane 1
                                ... ]                  # one slot per physical lane

On write this is expanded to the canonical MATSim two-level structure
(verified against matsim-2025.0 test scenarios):

    <lanesToLinkAssignment linkIdRef="L">
      <lane id="L.ol">                 <!-- original lane, spans whole link -->
        <leadsTo><toLane refId="L.l0"/>...</leadsTo>
        <representedLanes number="N"/>
        <capacity vehiclesPerHour="<link cap>"/>
        <startsAt meterFromLinkEnd="<link length>"/>
        <alignment>0</alignment>
      </lane>
      <lane id="L.l0">                 <!-- one turn lane per physical lane -->
        <leadsTo><toLink refId="<exit>"/>...</leadsTo>
        <representedLanes number="1.0"/>
        <capacity vehiclesPerHour="<cap/N>"/>
        <startsAt meterFromLinkEnd="<pocket>"/>
        <alignment>...</alignment>
      </lane>
      ...
    </lanesToLinkAssignment>

Semantic guard: every exit must be a real outgoing link of the in-link's
toNode, otherwise QSim's LanesConsistencyChecker rejects the file.
"""

import math
import shutil
import datetime
import xml.etree.ElementTree as ET
from xml.sax.saxutils import quoteattr
from pathlib import Path

LANES_NS = "http://www.matsim.org/files/dtd"
HEADER = '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
ROOT_OPEN = ('<laneDefinitions xmlns="http://www.matsim.org/files/dtd" '
             'xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
             'xsi:schemaLocation="http://www.matsim.org/files/dtd '
             'http://www.matsim.org/files/dtd/laneDefinitions_v2.0.xsd">')
ROOT_CLOSE = "</laneDefinitions>"

DEFAULT_POCKET_M = 50.0


def _q(s):
    return quoteattr(str(s))


class Lanes:
    """Per-physical-lane turn assignment for selected links."""

    def __init__(self):
        # link id -> list (len = #lanes) of list[exit link id]; lane 0 = leftmost
        self.turns = {}

    # ─── read ────────────────────────────────────────────────────────────
    @classmethod
    def read(cls, path):
        self = cls()
        p = Path(path)
        if not p.exists():
            return self
        root = ET.parse(str(p)).getroot()

        def tag(el):
            return el.tag.split("}", 1)[-1]   # strip namespace

        for assign in root:
            if tag(assign) != "lanesToLinkAssignment":
                continue
            lid = assign.get("linkIdRef")
            turn_lanes = []   # (alignment, [exit ids], represented)
            for lane in assign:
                if tag(lane) != "lane":
                    continue
                exits, is_turn = [], False
                align, repr_n = 0, 1
                for child in lane:
                    t = tag(child)
                    if t == "leadsTo":
                        for lt in child:
                            if tag(lt) == "toLink":
                                exits.append(lt.get("refId")); is_turn = True
                    elif t == "alignment":
                        try: align = int((child.text or "0").strip())
                        except ValueError: align = 0
                    elif t == "representedLanes":
                        try: repr_n = int(round(float(child.get("number") or 1)))
                        except ValueError: repr_n = 1
                if is_turn:
                    turn_lanes.append((align, exits, max(repr_n, 1)))
            if turn_lanes:
                # higher alignment = further left -> physical lane 0 first
                turn_lanes.sort(key=lambda t: -t[0])
                slots = []
                for align, exits, repr_n in turn_lanes:
                    slots.extend([list(exits)] * repr_n)
                self.turns[lid] = slots
        return self

    # ─── edit ────────────────────────────────────────────────────────────
    def set_link(self, lid, per_lane_exits):
        """per_lane_exits: list (len=#lanes) of lists of exit link ids."""
        self.turns[lid] = [list(x) for x in per_lane_exits]

    def clear_link(self, lid):
        self.turns.pop(lid, None)

    def __contains__(self, lid):
        return lid in self.turns

    # ─── write ───────────────────────────────────────────────────────────
    def to_xml(self, net):
        """Serialize, using `net` (matsim_net.Network) for length/cap/exits."""
        out = [HEADER, ROOT_OPEN]
        warnings = []
        for lid in sorted(self.turns):
            per_lane = self.turns[lid]
            if not per_lane:
                continue
            rec = net.link_record(lid)
            to_node = rec["to"]
            valid = set(net.out_of.get(to_node, []))
            length = rec["length"] or DEFAULT_POCKET_M * 2
            cap = rec["capacity"] or 1800.0
            n = len(per_lane)

            # filter exits to physically-possible turns
            clean = [[e for e in lane if e in valid] for lane in per_lane]
            if any(len(lane) == 0 for lane in clean):
                warnings.append(f"{lid}: lane without a valid exit -> skipped")
                continue

            # .ol spans the whole link: startsAt must never exceed link length,
            # so round DOWN to 0.1 m (MATSim rejects a lane longer than its link).
            ol_start = math.floor(length * 10) / 10.0
            pocket = max(math.floor(min(DEFAULT_POCKET_M, length * 0.5) * 10) / 10.0,
                         0.1)
            if pocket >= ol_start:                 # pathologically short link
                pocket = round(ol_start * 0.5, 1) or 0.1
            lane_cap = round(cap / n, 1)

            out.append(f'\t<lanesToLinkAssignment linkIdRef={_q(lid)}>')
            # original lane
            out.append(f'\t\t<lane id={_q(lid + ".ol")}>')
            out.append('\t\t\t<leadsTo>')
            for i in range(n):
                out.append(f'\t\t\t\t<toLane refId={_q(f"{lid}.l{i}")}/>')
            out.append('\t\t\t</leadsTo>')
            out.append(f'\t\t\t<representedLanes number="{float(n)}"/>')
            out.append(f'\t\t\t<capacity vehiclesPerHour="{round(cap, 1)}"/>')
            out.append(f'\t\t\t<startsAt meterFromLinkEnd="{ol_start}"/>')
            out.append('\t\t\t<alignment>0</alignment>')
            out.append('\t\t</lane>')
            # turn lanes (lane 0 = leftmost -> highest alignment)
            for i in range(n):
                align = n - 1 - 2 * i
                out.append(f'\t\t<lane id={_q(f"{lid}.l{i}")}>')
                out.append('\t\t\t<leadsTo>')
                for e in clean[i]:
                    out.append(f'\t\t\t\t<toLink refId={_q(e)}/>')
                out.append('\t\t\t</leadsTo>')
                out.append('\t\t\t<representedLanes number="1.0"/>')
                out.append(f'\t\t\t<capacity vehiclesPerHour="{lane_cap}"/>')
                out.append(f'\t\t\t<startsAt meterFromLinkEnd="{pocket}"/>')
                out.append(f'\t\t\t<alignment>{align}</alignment>')
                out.append('\t\t</lane>')
            out.append('\t</lanesToLinkAssignment>')
        out.append(ROOT_CLOSE)
        return "\n".join(out) + "\n", warnings

    def save(self, net, path, backup=True):
        target = Path(path)
        if backup and target.exists():
            stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
            shutil.copy2(str(target), str(target) + f".bak-{stamp}")
        xml, warnings = self.to_xml(net)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(xml, encoding="utf-8")
        return target, warnings


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from matsim_net import Network
    net = Network("scenarios/rayimbek_visum_median/network_with_pt.xml")
    nid = "178"
    lanes = Lanes()
    for lid in net.in_of.get(nid, []):
        rec = net.link_record(lid)
        if "car" not in rec["modes"] or rec["is_brt"]:
            continue
        exits = [e for e in net.out_of.get(rec["to"], [])
                 if "car" in net.link_record(e)["modes"] and not e.startswith("brt_")]
        nlanes = max(int(round(rec["permlanes"])), 1)
        # trivial seed: every lane may take every exit
        lanes.set_link(lid, [list(exits) for _ in range(nlanes)])
    xml, warns = lanes.to_xml(net)
    print(xml)
    print("warnings:", warns)
    rt = Lanes();
    import io, tempfile, os
    tf = Path("tmp_lanes.xml"); tf.write_text(xml, encoding="utf-8")
    rt = Lanes.read(tf)
    print("round-trip links:", list(rt.turns.keys()))
    os.remove(tf)
