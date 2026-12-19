import argparse
import csv
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

p=argparse.ArgumentParser()
p.add_argument("csv",type=Path)
p.add_argument("--out",type=Path,default=Path("trajectory.png"))
a=p.parse_args()
with a.csv.open() as f:
    rows=list(csv.DictReader(f))
def col(name):
    return [float(r[name]) for r in rows]
fig,axes=plt.subplots(1,2,figsize=(10,4),layout="constrained")
axes[0].plot([0,3,3,0,0],[0,0,2,2,0],"k--",label="Demo waypoints")
axes[0].plot(col("x"),col("y"),label="Trajectory")
axes[0].set(xlabel="x (m)",ylabel="y (m)",title="Waypoint tracking",aspect="equal")
axes[0].legend()
axes[1].plot(col("time"),col("v"),label="Speed (m/s)")
axes[1].plot(col("time"),col("omega"),label="Turn rate (rad/s)")
axes[1].set(xlabel="Time (s)",title="Controller output")
axes[1].legend()
fig.savefig(a.out,dpi=140)
