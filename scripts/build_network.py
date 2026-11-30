"""Rebuild the SUMO road network and the building layer from the OpenStreetMap extract.

Usage (from the repository root, with SUMO installed and SUMO_HOME set):
    python scripts/build_network.py                 # writes data/hitec.net.xml and data/buildings.poly.xml
    python scripts/build_network.py --out some_dir  # write somewhere else (e.g. to compare)

The network is left-hand traffic (India), has no guessed ramps, merges traffic-signal nodes within 100 m into one controller,
and keeps street names so routes can be inspected.
"""
import argparse, os, subprocess, sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data")


def tool(name):
    try:
        import sumolib
        return sumolib.checkBinary(name)
    except Exception:
        return name


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--osm", default=os.path.join(DATA, "kondapur_hitec.osm"))
    ap.add_argument("--out", default=DATA)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    net = os.path.join(a.out, "hitec.net.xml")
    subprocess.check_call([
        tool("netconvert"), "--osm-files", a.osm, "-o", net,
        "--lefthand", "true", "--geometry.remove", "--roundabouts.guess", "--junctions.join",
        "--tls.guess-signals", "--tls.join", "--tls.join-dist", "100", "--tls.layout", "incoming", "--tls.cycle.time", "120",
        "--remove-edges.isolated", "--keep-edges.by-vclass", "passenger,emergency",
        "--output.street-names", "true", "--no-warnings", "true"])
    raw = os.path.join(a.out, "_buildings_raw.poly.xml")
    subprocess.check_call([tool("polyconvert"), "--net-file", net, "--osm-files", a.osm,
                           "--type-file", os.path.join(DATA, "types.typ.xml"), "-o", raw, "--no-warnings", "true"])
    tree = ET.parse(raw); root = tree.getroot()
    for e in list(root):                       # keep only buildings (polyconvert also imports everything else as "unknown")
        if e.tag != "poly" or e.get("type") != "building":
            root.remove(e)
    tree.write(os.path.join(a.out, "buildings.poly.xml"))
    os.remove(raw)
    print("built", net, "and", os.path.join(a.out, "buildings.poly.xml"), "(%d buildings)" % len(root))


if __name__ == "__main__":
    sys.exit(main())
