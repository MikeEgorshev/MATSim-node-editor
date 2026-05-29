#!/usr/bin/env python3
"""
Core in-memory model for a MATSim network_v2 file.

Reads / queries / edits / writes back the network XML with round-trip
fidelity: unchanged elements keep their original text verbatim (ElementTree
preserves attribute order and whitespace), only mutated links are touched.

Edits supported by the node editor MVP:
  - per-link permlanes and capacity         -> set_attr()
  - turn restrictions (disallowedNextLinks)  -> toggle_next_link()

The same model feeds plot_node_schema.render() via render_tuple() so the
editor can redraw a junction straight from the edited (not-yet-saved) state.
"""

import json
import shutil
import datetime
import xml.etree.ElementTree as ET
from pathlib import Path

DNL_ATTR = "disallowedNextLinks"
DNL_CLASS = "org.matsim.core.network.turnRestrictions.DisallowedNextLinks"

XML_DECL = '<?xml version="1.0" encoding="UTF-8"?>'
DOCTYPE = ('<!DOCTYPE network SYSTEM '
           '"http://www.matsim.org/files/dtd/network_v2.dtd">')


def _fmt(value, decimals):
    """Format a numeric link attribute the MATSim way (fixed decimals)."""
    return f"{float(value):.{decimals}f}"


class Network:
    """Editable view over a parsed network_v2 ElementTree."""

    def __init__(self, path):
        self.path = Path(path)
        self.tree = ET.parse(str(self.path))
        self.root = self.tree.getroot()

        self.nodes = {}          # id -> (x, y)
        self._node_el = {}       # id -> <node> element
        self.link_el = {}        # id -> <link> element
        self.in_of = {}          # node id -> [link id, ...]
        self.out_of = {}         # node id -> [link id, ...]

        for n in self.root.find("nodes"):
            nid = n.get("id")
            self.nodes[nid] = (float(n.get("x")), float(n.get("y")))
            self._node_el[nid] = n

        for L in self.root.find("links"):
            lid = L.get("id")
            self.link_el[lid] = L
            self.in_of.setdefault(L.get("to"), []).append(lid)
            self.out_of.setdefault(L.get("from"), []).append(lid)

    # ─── parsing helpers ──────────────────────────────────────────────────

    def _attrs_el(self, lid, create=False):
        """Return the <attributes> child of a link (optionally creating it)."""
        L = self.link_el[lid]
        a = L.find("attributes")
        if a is None and create:
            a = ET.SubElement(L, "attributes")
            a.text = "\n\t\t\t\t"
            a.tail = "\n\t\t"
            # keep the link's text indentation tidy for the new child block
            L.text = "\n\t\t\t"
        return a

    def get_dnl(self, lid):
        """Parsed disallowedNextLinks for a link: {mode: [[linkId, ...], ...]}."""
        a = self.link_el[lid].find("attributes")
        if a is None:
            return {}
        for attr in a.findall("attribute"):
            if attr.get("name") == DNL_ATTR and attr.text:
                try:
                    return json.loads(attr.text)
                except json.JSONDecodeError:
                    return {}
        return {}

    def _dnl_next_set(self, lid):
        """Flat set of all forbidden next-link ids across every mode."""
        out = set()
        for seqs in self.get_dnl(lid).values():
            for seq in seqs:
                out.update(str(x) for x in seq)
        return out

    def link_record(self, lid):
        """Plain dict view of a link, for the API / UI."""
        L = self.link_el[lid]
        return {
            "id": lid,
            "from": L.get("from"),
            "to": L.get("to"),
            "length": float(L.get("length") or 0),
            "freespeed": float(L.get("freespeed") or 0),
            "capacity": float(L.get("capacity") or 0),
            "permlanes": float(L.get("permlanes") or 1),
            "modes": [m for m in (L.get("modes") or "").split(",") if m],
            "oneway": L.get("oneway"),
            "is_brt": lid.startswith("brt_"),
            "dnl_next": sorted(self._dnl_next_set(lid)),
        }

    # ─── mutations ────────────────────────────────────────────────────────

    def set_attr(self, lid, key, value):
        """Set permlanes / capacity / freespeed on a link, formatted to match."""
        L = self.link_el[lid]
        decimals = {"permlanes": 3, "capacity": 3, "freespeed": 6,
                    "length": 3}.get(key)
        L.set(key, _fmt(value, decimals) if decimals is not None else str(value))

    def _write_dnl(self, lid, dnl):
        """Persist a DNL dict back to the link's <attributes> element.

        Removes the attribute (and an emptied <attributes>) when dnl is empty.
        """
        # Drop empty modes
        dnl = {m: seqs for m, seqs in dnl.items() if seqs}
        a = self.link_el[lid].find("attributes")

        if not dnl:
            if a is not None:
                for attr in list(a.findall("attribute")):
                    if attr.get("name") == DNL_ATTR:
                        a.remove(attr)
                if len(list(a)) == 0:
                    self.link_el[lid].remove(a)
            return

        a = self._attrs_el(lid, create=True)
        attr = None
        for cand in a.findall("attribute"):
            if cand.get("name") == DNL_ATTR:
                attr = cand
                break
        if attr is None:
            attr = ET.SubElement(a, "attribute")
            attr.set("name", DNL_ATTR)
            attr.set("class", DNL_CLASS)
            attr.tail = "\n\t\t\t"
        attr.text = json.dumps(dnl, separators=(",", ":"))

    def toggle_next_link(self, in_lid, out_lid, mode="car", allowed=True):
        """Allow or forbid the turn in_lid -> out_lid for a mode.

        Forbidding adds the single-step sequence [out_lid]; allowing strips any
        sequence that begins with out_lid. (The editor only manages one-step
        restrictions; longer multi-step sequences are left untouched.)
        """
        dnl = self.get_dnl(in_lid)
        seqs = dnl.get(mode, [])
        out_lid = str(out_lid)
        if allowed:
            seqs = [s for s in seqs if not (s and str(s[0]) == out_lid)]
        else:
            if not any(s and str(s[0]) == out_lid for s in seqs):
                seqs = seqs + [[out_lid]]
        if seqs:
            dnl[mode] = seqs
        else:
            dnl.pop(mode, None)
        self._write_dnl(in_lid, dnl)

    # ─── render bridge ────────────────────────────────────────────────────

    def render_tuple(self):
        """(nodes, links, in_of, out_of) in the shape plot_node_schema wants."""
        links = {}
        for lid, L in self.link_el.items():
            links[lid] = {
                "id": lid,
                "frm": L.get("from"),
                "to": L.get("to"),
                "modes": set(m for m in (L.get("modes") or "").split(",") if m),
                "dnl": self._dnl_next_set(lid),
                "lanes": int(round(float(L.get("permlanes") or 1.0))),
                "cap": float(L.get("capacity") or 0),
            }
        return self.nodes, links, self.in_of, self.out_of

    # ─── serialization ────────────────────────────────────────────────────

    def to_xml_string(self):
        body = ET.tostring(self.root, encoding="unicode")
        return f"{XML_DECL}\n{DOCTYPE}\n{body}"

    def save(self, path=None, backup=True):
        """Write the network back to disk, backing up the existing file first."""
        target = Path(path) if path else self.path
        if backup and target.exists():
            stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
            bak = target.with_suffix(target.suffix + f".bak-{stamp}")
            shutil.copy2(str(target), str(bak))
        target.write_text(self.to_xml_string(), encoding="utf-8")
        return target


if __name__ == "__main__":
    import sys
    p = sys.argv[1] if len(sys.argv) > 1 else (
        "scenarios/rayimbek_visum_median/network_with_pt.xml")
    net = Network(p)
    print(f"loaded {net.path.name}: {len(net.nodes):,} nodes, "
          f"{len(net.link_el):,} links")
    nid = sys.argv[2] if len(sys.argv) > 2 else "178"
    print(f"node {nid}: in={net.in_of.get(nid, [])[:6]} ... "
          f"out={net.out_of.get(nid, [])[:6]} ...")
    for lid in net.in_of.get(nid, [])[:3]:
        print("  ", net.link_record(lid))
