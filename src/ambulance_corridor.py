"""
Emergency Green Corridor - SUMO proof of concept (Kondapur -> PACE Hospitals, Hyderabad)

Compares three ways to run the SAME ambulance trip on the SAME traffic (per random seed):
  baseline : adaptive (detector-based) signals, no help for the ambulance
  manual   : police switch signals by hand (assumed behaviour: officer reacts at 100 m, 5 s delay, present at 50% of junctions)
  preempt  : automatic corridor - requests green 300 m before each signal; every change is approved by an independent Safety Validator

Usage (run from the repository root; see README.md):
  python src/ambulance_corridor.py --gui --mode preempt --seed 4 --demand 3000   # watch one run in sumo-gui
  python src/ambulance_corridor.py --seeds 10 --demand 3000                      # headless comparison -> results/*.csv
"""
import os, sys, random, argparse, csv, statistics, subprocess, math
import xml.etree.ElementTree as ET

if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
import sumolib, traci

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                 # repository root
DATA = os.path.join(ROOT, "data")
RAW_NET = os.path.join(DATA, "hitec.net.xml")
PLAN = "adaptive"   # "adaptive" (actuated, detector-based), "blend" (fixed-time, half equal/half traffic-proportional) or "equal" (fixed, equal greens)
NET = os.path.join(DATA, "hitec_clean_adaptive.net.xml")   # generated on first run
OUT = os.path.join(ROOT, "results"); os.makedirs(OUT, exist_ok=True)

# ---- corridor definition (edge ids found on this network) ----
ORIGIN_EDGE = "105576153#5"    # Masjid Banda Main Road near Aparna Tech Zone, Kondapur (Google start)
DEST_EDGE   = "31521832#1"     # next to Pace Hospitals

# ---- scenario parameters ----
SIM_END       = 1500      # s, fixed horizon so cross-traffic is compared fairly
AMB_DEPART    = 400       # s, ambulance leaves after traffic has built up
DEMAND_VPH    = 3000      # background vehicles per hour in the corridor zone
DEMAND_WINDOW = 1000      # s over which background traffic is inserted
ZONE_RADIUS   = 350       # m around the corridor from which background trips start/end
MIX = [("moto", 0.62), ("car", 0.24), ("auto", 0.10), ("truck", 0.04)]   # Indian mixed traffic (ASSUMPTION: two-wheelers 55-65%, cars 20-25%, autos 8-10%, buses/trucks 3-5%)

# ---- pre-emption / safety validator parameters ----
TRIGGER_DIST  = 300       # m before the stop line when the request is made
MIN_GREEN     = 7         # s, never cut a green shorter than this
MIN_YELLOW    = 3         # s, a yellow of at least this length must precede any change
MAX_HOLD      = 45        # s, a pre-emption hold is capped (no lane red forever)
MANUAL_TRIGGER  = 100      # m, officer sees/hears the ambulance only when it is this close (ASSUMPTION)
MANUAL_DELAY    = 5        # s, officer reaction + switching delay (ASSUMPTION)
MANUAL_PRESENCE = 0.5      # chance that a given junction has an officer on duty (ASSUMPTION)
RELEASE_GREEN = 5         # s, after the ambulance passes, normal operation resumes quickly

VTYPES = """
<vType id="car"   vClass="passenger"  length="4.3" width="1.75" maxSpeed="15" accel="2.4" decel="4.5" minGap="1.8" minGapLat="0.5" sigma="0.6" color="190,190,190"/>
<vType id="moto"  vClass="motorcycle" length="2.0" width="0.75" maxSpeed="14" accel="3.5" decel="5.0" minGap="0.6" minGapLat="0.3" sigma="0.7" latAlignment="arbitrary" lcSublane="1.0" color="255,140,0"/>
<vType id="auto"  vClass="passenger"  length="2.7" width="1.35" maxSpeed="11" accel="2.0" decel="4.5" minGap="0.8" minGapLat="0.4" sigma="0.6" color="0,150,90"/>
<vType id="truck" vClass="truck"      length="7.5" width="2.4" maxSpeed="10" accel="1.4" decel="4.0" minGap="2.5" minGapLat="0.6" sigma="0.5" color="110,110,255"/>
<vType id="ambulance" vClass="emergency" length="5.5" width="2.0" maxSpeed="22" accel="3.0" decel="5.0" minGap="1.5" minGapLat="0.4" sigma="0.2" guiShape="emergency" color="255,0,0">
  <param key="has.bluelight.device" value="true"/>
  <param key="device.bluelight.reactiondist" value="%d"/>
</vType>
""" % 12   # reaction distance 12 m (default 25): models drivers who often fail to yield (ASSUMPTION)

def prepare_net():
    """netconvert's guessed signal programs have two problems: long all-red phases (joined junctions) and equal green
    time for every approach. Here the all-red phases are removed and each junction's green time (120 s cycle) is split
    half equally and half in proportion to the traffic each approach carries, with a 14 s minimum green.
    These are still PLACEHOLDER timings: replace them with timings observed on site."""
    if os.path.exists(NET): return
    raw = sumolib.net.readNet(RAW_NET, withInternal=False)
    tmp = os.path.join(OUT, "_calib.rou.xml")
    build_routes(raw, corridor_path_in(raw), 0, tmp)
    flow = {}
    for v in ET.parse(tmp).getroot().findall("vehicle"):
        if v.get("id") == "AMB": continue
        for e in v.find("route").get("edges").split(): flow[e] = flow.get(e, 0) + 1
    tree = ET.parse(RAW_NET); root = tree.getroot()
    for tl in root.findall("tlLogic"):
        for p in tl.findall("phase"):
            st = p.get("state")
            if not any(c in st for c in "GgyYuO") and float(p.get("duration")) >= 6: tl.remove(p)
        ph = tl.findall("phase")
        fixed = sum(float(p.get("duration")) for p in ph if "y" in p.get("state") or not any(c in p.get("state") for c in "Gg"))
        green = [p for p in ph if any(c in p.get("state") for c in "Gg") and "y" not in p.get("state")]
        if not green: continue
        try:
            conns = raw.getTLS(tl.get("id")).getConnections()
            link_edge = {li: inl.getEdge().getID() for (inl, outl, li) in conns}
        except Exception:
            link_edge = {}
        w = []
        for p in green:
            edges = {link_edge[i] for i, c in enumerate(p.get("state")) if c in "Gg" and i in link_edge}
            w.append(sum(flow.get(e, 0) for e in edges) + 1)
        budget = max(120 - fixed, 24); tot = float(sum(w)); n = len(w)
        share = [1.0 / n] * n if PLAN == "equal" else [0.5 / n + 0.5 * wi / tot for wi in w]   # equal, or half equal / half proportional to traffic
        dur = [budget * x for x in share]
        low = [i for i, d in enumerate(dur) if d < 14]           # never below a practical minimum green
        if low:
            rest = budget - 14 * len(low); hi = [i for i in range(n) if i not in low]; hs = sum(share[i] for i in hi) or 1
            dur = [14 if i in low else rest * share[i] / hs for i in range(n)]
        for p, d in zip(green, dur): p.set("duration", "%.0f" % d)
        if PLAN == "adaptive":                                   # detector-based: min green 10 s, max green 60 s, amber 3 s
            tl.set("type", "actuated")
            for p in green:
                p.set("minDur", "10"); p.set("maxDur", "60"); p.set("duration", "30")
            for p in ph:
                if p not in green: p.set("duration", "3" if "y" in p.get("state") else "2")
            for k, v in (("max-gap", "3.0"), ("detector-gap", "2.0"), ("passing-time", "1.9"), ("show-detectors", "false")):
                ET.SubElement(tl, "param", key=k, value=v)
    tree.write(NET)

def load_net():
    prepare_net()
    return sumolib.net.readNet(NET, withInternal=False)

def corridor_path_in(net):
    p, c = net.getShortestPath(net.getEdge(ORIGIN_EDGE), net.getEdge(DEST_EDGE), vClass="emergency")
    return p

def corridor_path(net):
    p, c = net.getShortestPath(net.getEdge(ORIGIN_EDGE), net.getEdge(DEST_EDGE), vClass="emergency")
    return p

def build_routes(net, path, seed, fname):
    rnd = random.Random(seed)
    corr = {e.getID() for e in path}
    mids = [((e.getShape()[0][0]+e.getShape()[-1][0])/2, (e.getShape()[0][1]+e.getShape()[-1][1])/2) for e in path]
    zone = []
    for e in net.getEdges():
        if not e.allows("passenger") or e.getLength() < 25: continue
        s = e.getShape(); mx, my = (s[0][0]+s[-1][0])/2, (s[0][1]+s[-1][1])/2
        if any(math.hypot(mx-a, my-b) <= ZONE_RADIUS for a, b in mids): zone.append(e)
    n = int(DEMAND_VPH * DEMAND_WINDOW / 3600)
    vehs = []; tries = 0
    while len(vehs) < n and tries < n * 30:
        tries += 1
        a, b = rnd.choice(zone), rnd.choice(zone)
        if a is b: continue
        p, c = net.getShortestPath(a, b, vClass="passenger")
        if not p or sum(e.getLength() for e in p) < 600: continue
        if not any(e.getID() in corr for e in p): continue      # must load the corridor
        t = rnd.uniform(0, DEMAND_WINDOW)
        r = rnd.random(); acc = 0; vt = "car"
        for k, w in MIX:
            acc += w
            if r <= acc: vt = k; break
        vehs.append((t, vt, [e.getID() for e in p]))
    vehs.sort()
    root = ET.Element("routes")
    root.append(ET.fromstring("<root>%s</root>" % VTYPES)[0]) if False else None
    for vt in ET.fromstring("<root>%s</root>" % VTYPES): root.append(vt)
    allv = [(t, "bg%d" % i, vt, r) for i, (t, vt, r) in enumerate(vehs)]
    allv.append((AMB_DEPART, "AMB", "ambulance", [e.getID() for e in path]))
    allv.append((AMB_DEPART - 20, "PROBE", "car", [e.getID() for e in path]))   # ordinary car on the same route: compared with Google Maps
    allv.sort(key=lambda x: x[0])
    for t, vid, vt, r in allv:
        v = ET.SubElement(root, "vehicle", id=vid, type=vt, depart="%.2f" % t, departLane="best", departSpeed="max")
        ET.SubElement(v, "route", edges=" ".join(r))
    ET.ElementTree(root).write(fname)
    return len(vehs)

class SafetyValidator:
    """Independent gate: every pre-emption action must pass these checks before it is executed."""
    def __init__(self): self.approved = 0; self.rejected = {}; self.violations = 0
    def reject(self, why, key=None):
        k = (why, key)
        if k not in getattr(self, "_seen", set()):
            self._seen = getattr(self, "_seen", set()) | {k}
            self.rejected[why] = self.rejected.get(why, 0) + 1
        return False
    def approve_switch_to_yellow(self, elapsed_in_phase, yellow_dur, key=None):
        if elapsed_in_phase < MIN_GREEN: return self.reject("min_green_not_elapsed", key)
        if yellow_dur < MIN_YELLOW:      return self.reject("yellow_too_short")
        self.approved += 1; return True
    def approve_hold(self, held_for, key=None):
        if held_for > MAX_HOLD: return self.reject("max_hold_exceeded", key)
        return True

class Preemptor:
    def __init__(self, trigger=None, presence=None, delay=0, seed=0):
        self.trigger = TRIGGER_DIST if trigger is None else trigger
        self.presence = presence; self.delay = delay; self.rnd = random.Random(seed * 7919 + 13)
        self.present = {}; self.first_seen = {}
        self.v = SafetyValidator()
        self.phase_start = {}      # tls -> (phase, time)
        self.hold_start = {}       # tls -> time hold began
        self.events = 0
        self.logic = {}
    def _logic(self, tls):
        if tls not in self.logic: self.logic[tls] = traci.trafficlight.getAllProgramLogics(tls)[0].phases
        return self.logic[tls]
    def _elapsed(self, tls, now):
        ph = traci.trafficlight.getPhase(tls)
        last = self.phase_start.get(tls)
        if last is None or last[0] != ph: self.phase_start[tls] = (ph, now); return 0
        return now - last[1]
    def step(self, now):
        if "AMB" not in traci.vehicle.getIDList(): return
        nxt = traci.vehicle.getNextTLS("AMB")
        active = set()
        for tls, link, dist, state in nxt:
            if dist > self.trigger: continue
            if self.presence is not None:                       # manual mode: is an officer at this junction, and have they reacted yet?
                if tls not in self.present: self.present[tls] = self.rnd.random() < self.presence
                if not self.present[tls]: continue
                self.first_seen.setdefault(tls, now)
                if now - self.first_seen[tls] < self.delay: continue
            active.add(tls)
            phases = self._logic(tls); n = len(phases)
            cur = traci.trafficlight.getPhase(tls)
            elapsed = self._elapsed(tls, now)
            if tls not in self.hold_start: self.hold_start[tls] = now; self.events += 1
            held = now - self.hold_start[tls]
            if not self.v.approve_hold(held, (tls, self.hold_start[tls])): continue
            if phases[cur].state[link] in "Gg" and "y" not in phases[cur].state:
                traci.trafficlight.setPhaseDuration(tls, 3)     # keep green until the ambulance clears
                continue
            target = next((i for i, p in enumerate(phases) if p.state[link] == "G" and "y" not in p.state), None)
            if target is None: continue
            st = phases[cur].state
            if "G" in st or "g" in st:                         # currently green for others -> go via yellow
                nxt_ph = phases[(cur + 1) % n]
                if "y" in nxt_ph.state and self.v.approve_switch_to_yellow(elapsed, nxt_ph.duration, (tls, self.hold_start[tls])):
                    traci.trafficlight.setPhase(tls, (cur + 1) % n)
            else:                                              # yellow / all-red clearing -> jump to target once it ends
                if traci.trafficlight.getNextSwitch(tls) - now <= 1.0:
                    traci.trafficlight.setPhase(tls, target)
        for tls in list(self.hold_start):                      # ambulance has passed -> release quickly
            if tls not in active:
                self.hold_start.pop(tls)
                try: traci.trafficlight.setPhaseDuration(tls, RELEASE_GREEN)
                except traci.TraCIException: pass


OSM_FILE = os.path.join(DATA, "kondapur_hitec.osm")
BUILDINGS = os.path.join(DATA, "buildings.poly.xml")
GUI_SETTINGS = os.path.join(DATA, "gui-settings.xml")
DEST_NAME = "pace"   # hospital the ambulance is heading to (matched against the OSM name)

def lonlat_to_xy(net, lon, lat):
    """lon/lat -> SUMO x/y. Uses sumolib when pyproj is installed, otherwise an built-in UTM conversion
    (so no extra pip install is needed)."""
    try:
        return net.convertLonLat2XY(lon, lat)
    except RuntimeError:
        import re
        loc = net.getLocationOffset(); zone = int(re.search(r"\+zone=(\d+)", net._location["projParameter"]).group(1))
        a = 6378137.0; f = 1 / 298.257223563; n = f / (2 - f); k0 = 0.9996
        A = a / (1 + n) * (1 + n**2 / 4 + n**4 / 64)
        al = [n / 2 - 2 * n**2 / 3 + 5 * n**3 / 16, 13 * n**2 / 48 - 3 * n**3 / 5, 61 * n**3 / 240]
        phi = math.radians(lat); dl = math.radians(lon) - math.radians(zone * 6 - 183)
        c = 2 * math.sqrt(n) / (1 + n)
        t = math.sinh(math.atanh(math.sin(phi)) - c * math.atanh(c * math.sin(phi)))
        xi = math.atan2(t, math.cos(dl)); eta = math.atanh(math.sin(dl) / math.sqrt(1 + t * t))
        E = 500000 + k0 * A * (eta + sum(al[j] * math.cos(2 * (j + 1) * xi) * math.sinh(2 * (j + 1) * eta) for j in range(3)))
        N = k0 * A * (xi + sum(al[j] * math.sin(2 * (j + 1) * xi) * math.cosh(2 * (j + 1) * eta) for j in range(3)))
        return E + loc[0], N + loc[1]

def disc(x, y, r, n=28):
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]

def hospitals_xy(net):
    """Hospitals from OSM as polygons in network coordinates: [(name, [(x,y),...]), ...]"""
    root = ET.parse(OSM_FILE).getroot()
    nodes = {n.get("id"): (float(n.get("lon")), float(n.get("lat"))) for n in root.findall("node")}
    out = []
    for w in root.findall("way"):
        t = {x.get("k"): x.get("v") for x in w.findall("tag")}
        if t.get("amenity") != "hospital" and t.get("healthcare") != "hospital": continue
        pts = [lonlat_to_xy(net, *nodes[r.get("ref")]) for r in w.findall("nd") if r.get("ref") in nodes]
        if len(pts) >= 3: out.append((t.get("name", "Hospital"), pts))
    return out

class Overlay:
    """Draws everything that makes the demo readable: route, start, hospitals, big signal lights, ambulance marker."""
    def __init__(self, net, path, k=1.0):
        self.k = k; self.net = net; self.sig = []; k_ = k   # (tlsId, linkIndex, polygonId)
        shape = [p for e in path for p in e.getShape()]
        traci.polygon.add("route", shape, (30, 110, 255, 150), False, "route", 6, 5 * k)       # blue corridor line
        sx, sy = path[0].getShape()[0]; ex, ey = path[-1].getShape()[-1]
        traci.polygon.add("start_disc", disc(sx, sy, 14 * k), (0, 170, 60, 255), True, "start", 8)
        traci.poi.add("start", sx, sy, (0, 170, 60, 255), "START: accident / pickup point", 9, "", 10, 10)
        for i, (name, pts) in enumerate(hospitals_xy(net)):
            dest = DEST_NAME in name.lower()
            traci.polygon.add("hosp%d" % i, pts, (220, 20, 20, 255) if dest else (240, 140, 140, 255), True, "hospital", 4)
            cx = sum(p[0] for p in pts) / len(pts); cy = sum(p[1] for p in pts) / len(pts)
            traci.poi.add("hospl%d" % i, cx, cy, (220, 20, 20, 255), ("DESTINATION: " + name.upper()) if dest else name, 9, "", 5, 5)
            if dest: traci.polygon.add("dest_ring", disc(cx, cy, 22 * k), (220, 20, 20, 90), True, "dest", 3)
        k = 0
        for a, b in zip(path, path[1:]):
            node = a.getToNode()
            if node.getType() != "traffic_light": continue
            idx = None; tl = None
            for cand in self.net.getTrafficLights():
                for (inl, outl, li) in cand.getConnections():
                    if inl.getEdge() is a and outl.getEdge() is b: tl, idx, lane = cand, li, inl; break
                if tl is not None: break
            if tl is None: continue
            k += 1; x, y = lane.getShape()[-1]; pid = "sig%d" % k
            traci.polygon.add(pid + "_bg", disc(x, y, 9 * k_), (25, 25, 25, 255), True, "signal", 9)
            traci.polygon.add(pid, disc(x, y, 6.5 * k_), (200, 0, 0, 255), True, "signal", 10)
            traci.poi.add("sigl%d" % k, x, y, (0, 0, 0, 255), "Signal %d" % k, 11, "", 3, 3)
            self.sig.append((tl.getID(), idx, pid))
        traci.polygon.add("amb_disc", disc(sx, sy, 11 * k), (255, 0, 0, 110), True, "ambulance", 12)
        traci.poi.add("amb_lbl", sx, sy, (255, 0, 0, 255), "AMBULANCE", 13, "", 3, 3)
        xs = [p[0] for p in shape]; ys = [p[1] for p in shape]
        self.box = (min(xs) - 250, min(ys) - 250, max(xs) + 250, max(ys) + 250)
    def step(self):
        for tls, idx, pid in self.sig:
            c = traci.trafficlight.getRedYellowGreenState(tls)[idx]
            col = (0, 210, 0, 255) if c in "Gg" else (255, 200, 0, 255) if c in "yY" else (230, 0, 0, 255)
            traci.polygon.setColor(pid, col)
        if "AMB" in traci.vehicle.getIDList():
            x, y = traci.vehicle.getPosition("AMB")
            traci.polygon.setShape("amb_disc", disc(x, y, 11 * self.k)); traci.poi.setPosition("amb_lbl", x, y)
        else:
            traci.polygon.setShape("amb_disc", disc(0, 0, 1)); traci.poi.setPosition("amb_lbl", -1e5, -1e5)

STUCK_AFTER = 20   # s the ambulance may wait inside a junction before it forces its way through (siren)
class Unstick:
    """Models an ambulance forcing its way through a junction conflict or merge after waiting, like a real siren.
    It only fires when the ambulance has been stationary for STUCK_AFTER s while NOT waiting at a signal and NOT
    held up by a vehicle directly ahead. Applied identically in BOTH modes, so it does not favour pre-emption."""
    def __init__(self): self.still = 0; self.forcing = False; self.count = 0; self.d0 = 0
    def _blocked_for_other_reasons(self):
        road = traci.vehicle.getRoadID("AMB")
        nt = traci.vehicle.getNextTLS("AMB")
        at_signal = bool(nt) and nt[0][2] < 40 and not road.startswith(":")
        ld = traci.vehicle.getLeader("AMB")
        close_leader = ld is not None and ld[1] < 8
        return at_signal or close_leader
    def step(self):
        if "AMB" not in traci.vehicle.getIDList(): return
        road = traci.vehicle.getRoadID("AMB"); sp = traci.vehicle.getSpeed("AMB")
        if not self.forcing:
            self.still = self.still + 1 if (sp < 0.2 and not self._blocked_for_other_reasons()) else 0
            if self.still >= STUCK_AFTER:
                traci.vehicle.setSpeedMode("AMB", 0); traci.vehicle.setSpeed("AMB", 6)
                self.forcing = True; self.count += 1; self.d0 = traci.vehicle.getDistance("AMB")
        else:
            moved = traci.vehicle.getDistance("AMB") - self.d0
            if (not road.startswith(":") and moved >= 15) or moved >= 40:
                traci.vehicle.setSpeed("AMB", -1); traci.vehicle.setSpeedMode("AMB", 7)
                self.forcing = False; self.still = 0

def run_one(mode, seed, gui, net, path, overview=False, shots=None):
    rfile = os.path.join(OUT, "routes_%s_d%d_seed%d.rou.xml" % (PLAN, DEMAND_VPH, seed))
    nbg = build_routes(net, path, seed, rfile)
    trip = os.path.join(OUT, "tripinfo_%s_d%d_%s_seed%d.xml" % (PLAN, DEMAND_VPH, mode, seed))
    binary = sumolib.checkBinary("sumo-gui" if gui else "sumo")
    cmd = [binary, "-n", NET, "-r", rfile, "--tripinfo-output", trip, "--seed", str(seed),
           "--no-step-log", "true", "--no-warnings", "true", "--time-to-teleport", "300",
           "--lateral-resolution", "0.8", "--end", str(SIM_END), "--waiting-time-memory", "300", "--error-log", os.path.join(OUT, "sumo_error.log")]
    if gui: cmd += ["--start", "true", "--delay", "40", "--quit-on-end", "true", "--additional-files", BUILDINGS, "--gui-settings-file", GUI_SETTINGS, "--window-size", "1400,900"]
    traci.start(cmd)
    pre = Preemptor() if mode == "preempt" else (Preemptor(MANUAL_TRIGGER, MANUAL_PRESENCE, MANUAL_DELAY, seed) if mode == "manual" else None)
    unst = Unstick(); amb_stop = {}
    ov = Overlay(net, path, 1.7 if overview else 1.0) if gui else None
    if gui:
        try: traci.gui.setSchema("View #0", "hyd-emergency")
        except Exception: pass
    if gui and overview:
        b = ov.box
        try: traci.gui.setBoundary("View #0", b[0], b[1], b[2], b[3])
        except Exception: pass
    tracked = False
    t = 0
    while t < SIM_END:
        traci.simulationStep(); t = traci.simulation.getTime()
        if gui:
            ov.step()
            if (not overview) and not tracked and "AMB" in traci.vehicle.getIDList():
                try: traci.gui.trackVehicle("View #0", "AMB"); traci.gui.setZoom("View #0", 650); tracked = True
                except Exception: pass
            if shots and int(t) in (AMB_DEPART + 15, AMB_DEPART + 110, AMB_DEPART + 190, AMB_DEPART + 280) and t == int(t):
                os.makedirs(shots, exist_ok=True); traci.gui.screenshot("View #0", os.path.join(shots, "%s_t%d.png" % (mode, t)))
        unst.step()
        if pre: pre.step(t)
        if "AMB" in traci.vehicle.getIDList() and traci.vehicle.getSpeed("AMB") < 0.5:
            nt = traci.vehicle.getNextTLS("AMB")
            if nt: amb_stop[nt[0][0][:14]] = amb_stop.get(nt[0][0][:14], 0) + 1
        if t > AMB_DEPART + 5 and "AMB" not in traci.vehicle.getIDList() and traci.simulation.getArrivedNumber() >= 0 \
           and not gui and "AMB" in getattr(run_one, "_seen", set()):
            pass
        run_one._seen = getattr(run_one, "_seen", set()) | ({"AMB"} if "AMB" in traci.vehicle.getIDList() else set())
    traci.close()
    row = parse_tripinfo(trip, mode, seed, nbg, pre); row["forced_merges"] = unst.count; row["amb_stopped_s_by_signal"] = ";".join("%s=%d" % kv for kv in sorted(amb_stop.items())); return row

def parse_tripinfo(fname, mode, seed, nbg, pre):
    amb = None; probe = None; others = []
    for ti in ET.parse(fname).getroot().findall("tripinfo"):
        d = dict(duration=float(ti.get("duration")), timeLoss=float(ti.get("timeLoss")), speed=float(ti.get("routeLength", 0)) / max(float(ti.get("duration")), 1) * 3.6,
                 waiting=float(ti.get("waitingTime")), stops=int(ti.get("waitingCount", 0)) if ti.get("waitingCount") else 0)
        if ti.get("id") == "AMB": amb = d
        elif ti.get("id") == "PROBE": probe = d
        else: others.append(d)
    row = dict(mode=mode, seed=seed, bg_inserted=nbg, bg_arrived=len(others),
               amb_travel_s=amb["duration"] if amb else float("nan"),
               amb_timeloss_s=amb["timeLoss"] if amb else float("nan"),
               amb_wait_s=amb["waiting"] if amb else float("nan"),
               bg_mean_timeloss_s=statistics.mean(o["timeLoss"] for o in others) if others else float("nan"),
               bg_mean_wait_s=statistics.mean(o["waiting"] for o in others) if others else float("nan"),
               probe_car_travel_s=probe["duration"] if probe else float("nan"),
               bg_mean_speed_kmh=statistics.mean(o["speed"] for o in others) if others else float("nan"),
               preempt_events=pre.events if pre else 0,
               validator_approved=pre.v.approved if pre else 0,
               validator_rejections=sum(pre.v.rejected.values()) if pre else 0)
    return row

def summarize(rows):
    def col(m, k): return [r[k] for r in rows if r["mode"] == m and r[k] == r[k]]
    print("\n==== RESULTS (mean over %d seeds) ====" % len({r["seed"] for r in rows}))
    for m in ("baseline", "manual", "preempt"):
        if not col(m, "amb_travel_s"): continue
        print("%-9s ambulance travel %.0f s | ambulance wait %.0f s | other vehicles: time loss %.1f s, wait %.1f s"
              % (m, statistics.mean(col(m, "amb_travel_s")), statistics.mean(col(m, "amb_wait_s")),
                 statistics.mean(col(m, "bg_mean_timeloss_s")), statistics.mean(col(m, "bg_mean_wait_s"))))
    b, p = col("baseline", "amb_travel_s"), col("preempt", "amb_travel_s")
    if b and p:
        sb, sp = statistics.mean(b), statistics.mean(p)
        print("Ambulance time saved: %.0f s (%.1f%%)" % (sb - sp, 100 * (sb - sp) / sb))
        cb, cp = statistics.mean(col("baseline", "bg_mean_timeloss_s")), statistics.mean(col("preempt", "bg_mean_timeloss_s"))
        print("Change in other vehicles' mean time loss: %+.1f s (%+.1f%%)" % (cp - cb, 100 * (cp - cb) / cb))
        print("Validator: approved=%d rejections=%d" % (sum(col("preempt", "validator_approved")), sum(col("preempt", "validator_rejections"))))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gui", action="store_true", help="open sumo-gui and follow the ambulance (one seed)")
    ap.add_argument("--mode", choices=["baseline", "manual", "preempt"], default="preempt", help="mode for --gui runs (manual = police switch signals by hand)")
    ap.add_argument("--modes", default="baseline,manual,preempt", help="comma list of modes for headless comparison, e.g. manual")
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--seed", type=int, default=1, help="GUI: which random seed (traffic pattern) to watch")
    ap.add_argument("--seed-start", type=int, default=1, help="first seed (lets you split a long run across several windows)")
    ap.add_argument("--plan", choices=["adaptive", "blend", "equal"], default="adaptive", help="baseline signals: adaptive = detector-based (like HTRIMS), blend/equal = fixed-time variants")
    ap.add_argument("--demand", type=int, default=None, help="background vehicles per hour in the corridor zone (calibrate to a peak speed of ~16-23 km/h)")
    ap.add_argument("--overview", action="store_true", help="GUI: show the whole corridor (route, hospital, signals) instead of following the ambulance")
    ap.add_argument("--shots", default=None, help="GUI: folder to save screenshots (useful for slides)")
    a = ap.parse_args()
    global PLAN, NET
    global DEMAND_VPH
    PLAN = a.plan; NET = os.path.join(DATA, "hitec_clean_%s.net.xml" % PLAN)
    if a.demand: DEMAND_VPH = a.demand
    net = load_net(); path = corridor_path(net)
    print("Corridor: %d edges, %.0f m" % (len(path), sum(e.getLength() for e in path)))
    if a.gui:
        run_one(a.mode, a.seed, True, net, path, a.overview, a.shots); return
    rows = []
    for s in range(a.seed_start, a.seed_start + a.seeds):
        for m in a.modes.split(","):
            r = run_one(m, s, False, net, path); rows.append(r)
            print("seed %d %-9s ambulance %.0f s | others' time loss %.1f s" % (s, m, r["amb_travel_s"], r["bg_mean_timeloss_s"]), flush=True)
            _suffix = ("" if a.modes == "baseline,manual,preempt" else "_" + a.modes.replace(",", "-")) + ("" if a.seed_start == 1 else "_from%d" % a.seed_start)
            with open(os.path.join(OUT, "results_%s_d%d%s.csv" % (PLAN, DEMAND_VPH, _suffix)), "w", newline="") as _f:
                _w = csv.DictWriter(_f, fieldnames=list(rows[0].keys())); _w.writeheader(); _w.writerows(rows)
    suffix = ("" if a.modes == "baseline,manual,preempt" else "_" + a.modes.replace(",", "-")) + ("" if a.seed_start == 1 else "_from%d" % a.seed_start)
    fname = os.path.join(OUT, "results_%s_d%d%s.csv" % (PLAN, DEMAND_VPH, suffix))
    with open(fname, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    summarize(rows)
    print("\nSaved", fname)

if __name__ == "__main__":
    main()
