# Emergency Green Corridor

**Automatic, just-in-time green signals for ambulances in Hyderabad, tested in a traffic simulation on a real route.**

When an ambulance is on its way, the signals ahead turn green for its direction *just before it arrives*, junction by junction, and a
safety check approves every change. This repository contains the simulation, the road network, the results, and everything needed to
reproduce them.

Built for the **TOI HYD Next Mobility Ideathon 2026** (problem area: *Faster Emergency Movement*), Round 2.

![Test route from Kondapur to PACE Hospitals](docs/route_map.png)

---

## Contents

1. [The problem](#the-problem)
2. [The idea](#the-idea)
3. [What is simulated and what is assumed](#what-is-simulated-and-what-is-assumed)
4. [Results](#results)
5. [Quick start](#quick-start)
6. [Repository layout](#repository-layout)
7. [How the simulation works](#how-the-simulation-works)
8. [Assumptions and limitations](#assumptions-and-limitations)
9. [Reproducing and rebuilding](#reproducing-and-rebuilding)
10. [Data, sources and attribution](#data-sources-and-attribution)
11. [Context and authors](#context-and-authors)

---

## The problem

- The ideathon brief gives the state average ambulance response time (EMRI data) as **10:23**, and **13:13** for Gachibowli (79 road-accident cases), one of the slowest high-volume areas.
- A Hyderabad Traffic Police study, reported by Telangana Today, found that police switch junction signals from automatic to manual mode when ambulances pass, and that many ambulances use sirens just to get through traffic (see [sources](#data-sources-and-attribution)).
- Manual switching is reactive and depends on an officer being at that junction at that moment.

## The idea

1. **Track** the ambulance (live GPS, or the 108 dispatch feed).
2. **Predict** when it will reach each junction on its route.
3. **Switch** that junction's signal to green for the ambulance's direction just before it arrives. Junction by junction, never all signals at once.
4. **Protect**: an independent safety validator approves every signal change.
5. **Release**: the junction returns to its normal program after the ambulance passes.

## What is simulated and what is assumed

| Part | Status |
|---|---|
| Switch, protect, release (steps 3 to 5) | **Simulated** in SUMO on a real road network |
| Ambulance tracking and arrival prediction (steps 1 and 2) | **Assumed**: the simulation simply knows the ambulance's position |
| Hospital alerts, control-room integration | Not built (roadmap item) |
| Real Hyderabad signal timings and traffic counts | **Not available**: placeholders are used (see [limitations](#assumptions-and-limitations)) |

## Results

**Route:** Aparna Tech Zone, Kondapur to PACE Hospitals, HITEC City. 5.7 km, 3 signalised junctions (4 stop lines), left-hand traffic.
Google Maps lists the same trip at 5.9 km, typically 12 to 22 minutes (consulted for comparison only; no Google data is included).

Three modes are compared on identical traffic, 10 random seeds each, at two traffic levels:

| Mode | What it does |
|---|---|
| **Adaptive signals** (baseline) | Detector-based signals, no help for the ambulance |
| **Police switch by hand** (assumed) | An officer reacts when the ambulance is 100 m away, with a 5 s delay, and is present at 50% of junctions |
| **Automatic corridor** (ours) | Requests green 300 m before each signal, every change checked by the validator |

| Traffic | Mode | Ambulance trip | Waiting at signals | Other vehicles' delay |
|---|---|---|---|---|
| 3,000 veh/h | Adaptive signals | 579 s | 23.4 s | 115 s |
| 3,000 veh/h | Police switch by hand | 584 s | 17.8 s | 116 s |
| 3,000 veh/h | **Automatic corridor** | **563 s** | **5.0 s** | 115 s |
| 4,500 veh/h | Adaptive signals | 644 s | 63.1 s | 173 s |
| 4,500 veh/h | Police switch by hand | 630 s | 41.0 s | 174 s |
| 4,500 veh/h | **Automatic corridor** | **596 s** | **13.4 s** | 173 s |

Trip time saved by the automatic corridor, compared with adaptive signals alone:

| Traffic | Mean | Median | Better in | Range across seeds |
|---|---|---|---|---|
| 3,000 veh/h | 16 s | 18 s | 8 of 10 seeds | -23 s to +56 s |
| 4,500 veh/h | 48 s | 56 s | 9 of 10 seeds | -3 s to +105 s |

<details>
<summary>Per-seed trip time saved (seconds)</summary>

| Traffic | Mode | Seeds 1 to 10 |
|---|---|---|
| 3,000 | Automatic corridor | 8, 13, -23, 36, 24, 25, 25, -14, 11, 56 |
| 3,000 | Police switch by hand | -60, 14, -17, 0, 68, -59, -24, 1, 9, 18 |
| 4,500 | Automatic corridor | 105, 58, -3, 8, 90, 57, 40, 4, 56, 64 |
| 4,500 | Police switch by hand | 64, 10, -75, 0, 69, 28, -35, 22, 32, 27 |

</details>

**How to read this**

- The dependable effect is **much less waiting at signals** (about 18 s less at 3,000 veh/h, about 50 s less at 4,500 veh/h), with **no measurable extra delay for other vehicles**.
- The **trip-time gain varies from run to run** (a few runs are slightly worse), so quote ranges, not a single number.
- Police switching, under the assumptions above, recovers part of the gain. How much depends on the assumed officer presence, reaction distance and delay.
- An ordinary car on the same route takes 12.1 min (3,000 veh/h) and 12.8 min (4,500 veh/h), the fast end of Google's typical range. The model does not reproduce the slower middle of that range, which would need real traffic counts.

Raw numbers are in [`results/`](results/). To print the tables from the CSVs: `python scripts/summarize_results.py`.

## Quick start

**1. Install SUMO 1.27.1** from <https://sumo.dlr.de/docs/Downloads.php> and set the `SUMO_HOME` environment variable to its folder.
(Results are deterministic for a given SUMO version and seed. They differed in earlier tests between SUMO 1.27.1 and 1.28.0, so use 1.27.1 to reproduce the numbers above.)

**2. Install the Python packages**

```bash
pip install -r requirements.txt
```

**3. Watch a run** (opens `sumo-gui`; the camera follows the ambulance)

```bash
python src/ambulance_corridor.py --gui --mode baseline --seed 4 --demand 3000
python src/ambulance_corridor.py --gui --mode manual   --seed 4 --demand 3000
python src/ambulance_corridor.py --gui --mode preempt  --seed 4 --demand 3000
```

Add `--overview` to see the whole route instead, and `--shots shots` to save screenshots. In the GUI: the green dot is the start,
the blue line the route, the dark-red block the destination (PACE Hospitals), the pink halo the ambulance, and the small circles the
signals (colour = the light the ambulance's approach sees).

![GUI view following the ambulance](docs/gui_follow_view.png)

**4. Run the full comparison** (headless, about 25 minutes per traffic level on one CPU core)

```bash
python src/ambulance_corridor.py --seeds 10 --demand 3000
python src/ambulance_corridor.py --seeds 10 --demand 4500
python scripts/summarize_results.py
```

On the first run the script prepares `data/hitec_clean_adaptive.net.xml` (adaptive signal programs); this takes a minute or two and is not repeated.

**Command-line options**

| Option | Meaning |
|---|---|
| `--gui` | Run one seed in `sumo-gui` instead of the headless comparison |
| `--mode baseline\|manual\|preempt` | Mode for `--gui` runs |
| `--modes baseline,manual,preempt` | Modes for the headless comparison (e.g. `--modes manual` runs only that mode) |
| `--seed N` | Seed (traffic pattern) for `--gui` runs |
| `--seeds N`, `--seed-start N` | Number of seeds, and the first seed (lets you split a long run) |
| `--demand N` | Background vehicles per hour in the corridor area (default 3000) |
| `--plan adaptive\|blend\|equal` | Baseline signals: `adaptive` (default, detector-based) or two fixed-time variants kept for sensitivity checks |
| `--overview`, `--shots DIR` | GUI: whole-route view; save screenshots |

## Repository layout

```
.
├── README.md
├── requirements.txt
├── src/
│   └── ambulance_corridor.py     # the simulation, the three modes and the safety validator
├── scripts/
│   ├── build_network.py          # rebuild the SUMO network + buildings from the OSM extract
│   └── summarize_results.py      # print the results tables from results/*.csv
├── data/
│   ├── kondapur_hitec.osm        # OpenStreetMap extract (Kondapur to HITEC City)
│   ├── hitec.net.xml             # SUMO road network built from it (left-hand traffic)
│   ├── buildings.poly.xml        # building outlines for the GUI
│   ├── gui-settings.xml          # GUI look
│   └── types.typ.xml             # polygon types used when building the buildings layer
├── results/
│   ├── results_adaptive_d3000.csv
│   └── results_adaptive_d4500.csv
└── docs/
    ├── route_map.png
    └── gui_follow_view.png
```

## How the simulation works

### Network and route

- The network comes from an OpenStreetMap extract (latitude 17.44 to 17.47, longitude 78.34 to 78.394), converted with SUMO's `netconvert` using **left-hand traffic**, no guessed ramps, and street names kept.
- OpenStreetMap maps some large junctions as several nearby signal heads. Signals within 100 m are merged into one controller (`--tls.join-dist 100`), so a big junction is one coordinated controller rather than several independent ones.
- The ambulance's route is the shortest path from the start edge (Masjid Banda Main Road near Aparna Tech Zone) to the edge next to PACE Hospitals. It runs along Masjid Banda Road (called Botanical Garden Rd on Google Maps), the HITEC City–Kondapur Main Road and HITEC City Road. The last ~800 m use small residential lanes.

### Traffic

- Background vehicles are inserted over 1,000 s. Trips start and end within 350 m of the route, are at least 600 m long, and must use at least one route edge, so the corridor is loaded.
- Vehicle mix (**assumption**): 62% two-wheelers, 24% cars, 10% auto-rickshaws, 4% trucks, with the sublane model (0.8 m lateral resolution) so two-wheelers filter through traffic.
- The ambulance departs at 400 s, after traffic has built up. An ordinary "probe" car on the same route departs just ahead, for comparison with Google Maps. Runs last 1,500 s so all modes are compared over the same window.

### Signals

- **Baseline** signals are SUMO *actuated* (detector-based): minimum green 10 s, maximum green 60 s, amber 3 s, 2 s clearance, starting from a 120 s plan. Long all-red phases that `netconvert` creates for joined junctions are removed first.
- These are placeholders. Real Hyderabad signal timings are not public.

### The three modes

- **`baseline`**: no help for the ambulance (it has a blue-light device, so nearby vehicles yield).
- **`manual`** (assumed): the same pre-emption sequence as below, but it only starts when the ambulance is within 100 m, after a 5 s delay, and only at the junctions where an officer happens to be present (50%, drawn per run from the seed).
- **`preempt`** (automatic corridor): when the ambulance is within 300 m of a signal:
  1. If the current phase is already green for the ambulance's direction, hold it until the ambulance has passed.
  2. Otherwise wait until the current green has run its minimum, switch to amber, then give green to the ambulance's direction.
  3. Hold the green (capped), then return to the normal program a few seconds after the ambulance passes.

### Safety validator

An independent component that every pre-emption action must pass:

| Rule | Value |
|---|---|
| Minimum green before a signal may be cut short | 7 s |
| Amber before any change | at least 3 s |
| Maximum hold of the ambulance's green | 45 s |
| Release after the ambulance has passed | 5 s |

Requests that would break a rule are rejected and counted (`validator_rejections` in the CSV).

### Force-through rule (applied identically in all modes)

SUMO's junction model can leave a vehicle waiting indefinitely at a merge. If the ambulance has been stationary for 20 s, is not waiting at a signal and has no vehicle directly ahead, it is allowed to force through, like a real siren. It fired in 3 of the 60 final runs (`forced_merges` in the CSV).

### Output columns (`results/*.csv`)

`mode, seed, bg_inserted, bg_arrived, amb_travel_s, amb_timeloss_s, amb_wait_s, bg_mean_timeloss_s, bg_mean_wait_s, probe_car_travel_s, bg_mean_speed_kmh, preempt_events, validator_approved, validator_rejections, forced_merges, amb_stopped_s_by_signal`

## Assumptions and limitations

- **Signal timings are placeholders**, not the real timings at these junctions. The size of the benefit depends strongly on how long real reds are.
- **Traffic is synthetic** (no traffic counts). The mix and the siren-yielding behaviour (reaction distance 12 m instead of SUMO's 25 m) are assumptions.
- **The manual-switching behaviour is an assumption** (100 m, 5 s, 50% presence). No data on real officer behaviour was available.
- **Pre-emption shortcut:** after the amber the controller jumps straight to the ambulance's green without an extra all-red gap.
- **Calibration:** the model reproduces the fast end of Google's typical 12 to 22 minute range, not the middle.
- **Tracking and arrival prediction are assumed**, not simulated. Fail-safe behaviour on lost tracking (signals stay on their normal program) is a design intent, not simulated.
- **One route, simulation only.** There has been no field test, and no interviews with ambulance crews, traffic police or hospitals are part of this repository.
- Results are specific to SUMO 1.27.1 and these seeds.

## Reproducing and rebuilding

- **Reproduce the tables:** run the commands in [Quick start](#quick-start) (step 4). Each traffic level takes about 25 minutes on one CPU core. A split run is possible with `--seed-start`.
- **Rebuild the network and buildings** from the OSM extract:

  ```bash
  python scripts/build_network.py
  ```

  The command it runs is equivalent to:

  ```bash
  netconvert --osm-files data/kondapur_hitec.osm -o data/hitec.net.xml --lefthand true --geometry.remove --roundabouts.guess \
    --junctions.join --tls.guess-signals --tls.join --tls.join-dist 100 --tls.layout incoming --tls.cycle.time 120 \
    --remove-edges.isolated --keep-edges.by-vclass passenger,emergency --output.street-names true
  ```

- **Use a different area:** export a new extract from openstreetmap.org, replace `data/kondapur_hitec.osm`, rebuild the network, then change `ORIGIN_EDGE` and `DEST_EDGE` near the top of `src/ambulance_corridor.py` (find edge ids in `netedit`).

## Data, sources and attribution

- **Map data:** © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, available under the Open Database Licence (ODbL). `data/kondapur_hitec.osm`, `data/hitec.net.xml` and `data/buildings.poly.xml` are derived from it.
- **Simulator:** [Eclipse SUMO](https://eclipse.dev/sumo/) with the TraCI Python interface.
- **Response-time figures:** the ideathon brief at <https://toihydnext.com> (EMRI data, October 2025 to September 2026).
- **Manual switching and siren use:** Telangana Today, "Hyderabad: 51 percent of ambulances use sirens to avoid traffic, says city traffic police study" (<https://telanganatoday.com/hyderabad-51-percent-of-ambulances-use-sirens-to-avoid-traffic-says-city-traffic-police-study>). Summarised here; read the original before citing.
- **Google Maps** trip times were consulted for comparison only. No Google data is included in this repository.

## Context and authors

Built by Team Pentagon for the TOI HYD Next Mobility Ideathon 2026, in
association with the Smart City Living Lab, IIIT Hyderabad.

The signal-control approach builds on earlier work, [SafeFlow](https://github.com/Ronit-092/SafeFlow) (adaptive traffic-signal control in SUMO).
New in this repository: the Hyderabad route, the ambulance pre-emption with a safety validator, and the comparison with manual switching.
