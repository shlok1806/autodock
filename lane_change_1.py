#!/usr/bin/env python3
"""
- Builds a 2-lane straight road
- Spawns slow and fast flows with overtakes, fast cars are green and slow cars are red
"""

import os
import sys
import subprocess
import argparse
from pathlib import Path

#environment setup

SUMO_HOME = os.environ.get("SUMO_HOME", "/usr/share/sumo")
TOOLS = os.path.join(SUMO_HOME, "tools")
if not os.path.isdir(TOOLS):
    sys.exit("ERROR: SUMO tools not found. Set SUMO_HOME (e.g., export SUMO_HOME=/usr/share/sumo).")
sys.path.append(TOOLS)

from sumolib import checkBinary
import traci

# Files & content 
ROOT = Path.home() / "sumo-ws" / "highway"
ROOT.mkdir(parents=True, exist_ok=True)

#highway parameters
nodes_xml = """<nodes>
  <node id="beg" x="0" y="0" type="priority"/>
  <node id="end" x="500" y="0" type="priority"/>
</nodes>
"""


edges_xml = """<edges>
  <edge id="E1" from="beg" to="end" numLanes="2" speed="25"/>
</edges>
"""

#vehicle parameters

routes_xml = """<routes>
  <!-- Vehicle types -->
  <vType id="slow" accel="1.0" decel="4.5" sigma="0.5" length="5" maxSpeed="10" color="1,0,0"/>
  <vType id="fast" accel="2.0" decel="6.0" sigma="0.5" length="5" maxSpeed="25" color="0,1,0"/>

  <!-- Route -->
  <route id="r1" edges="E1"/>

  <!-- Continuous flows (30 min @ step-length 0.2s) -->
  <flow id="slowFlow" type="slow" route="r1"
        begin="0" end="1800" vehsPerHour="400"
        departLane="random" departSpeed="max"/>
  <flow id="fastFlow" type="fast" route="r1"
        begin="0" end="1800" vehsPerHour="800"
        departLane="random" departSpeed="max"/>
</routes>
"""

config_xml = """<configuration>
  <input>
    <net-file value="highway.net.xml"/>
    <route-files value="highway.rou.xml"/>
  </input>
  <time>
    <begin value="0"/>
    <end value="1800"/>
    <step-length value="0.2"/>
  </time>
</configuration>
"""


(ROOT / "nodes.nod.xml").write_text(nodes_xml)
(ROOT / "edges.edg.xml").write_text(edges_xml)
(ROOT / "highway.rou.xml").write_text(routes_xml)
(ROOT / "highway.sumocfg").write_text(config_xml)


def build_net():
    cmd = [
        "netconvert",
        "--node-files", str(ROOT / "nodes.nod.xml"),
        "--edge-files", str(ROOT / "edges.edg.xml"),
        "--output-file", str(ROOT / "highway.net.xml"),
    ]
    print("Building network:", " ".join(cmd))
    subprocess.check_call(cmd)

# Run SUMO via TraCI ----
def run(nogui=False):
    sumo_bin = checkBinary("sumo" if nogui else "sumo-gui")
    sumo_cmd = [sumo_bin, "-c", str(ROOT / "highway.sumocfg")]
    print("Starting SUMO:", " ".join(sumo_cmd))
    traci.start(sumo_cmd)

    # Simple lane-change counter
    prev_lane = {}  # vehID -> laneID
    lane_changes = 0

    step = 0
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()  # advance one step
            step += 1

            # Count lane changes
            for vid in traci.vehicle.getIDList():
                lane = traci.vehicle.getLaneID(vid)
                old = prev_lane.get(vid)
                if old is not None and lane != old:
                    lane_changes += 1
                prev_lane[vid] = lane

            # Print a quick heartbeat every ~5 simulated seconds (0.2s step -> 25 steps)
            if step % 25 == 0:
                t = traci.simulation.getTime()
                nveh = traci.simulation.getMinExpectedNumber()
                print(f"t={t:6.1f}s  activeVeh={nveh:4d}  laneChanges={lane_changes}")

    finally:
        traci.close(False)
        print("Finished. Total lane changes observed:", lane_changes)

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="SUMO lane-change demo via TraCI")
    parser.add_argument("--nogui", action="store_true", help="Run without SUMO GUI")
    args = parser.parse_args()

    build_net()
    run(nogui=args.nogui)
