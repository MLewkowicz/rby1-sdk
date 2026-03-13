# Script Editor: move only the right arm (7 DOFs) of the articulation
import numpy as np
import omni.kit.app, omni.usd
from omni.timeline import get_timeline_interface
from omni.isaac.core import World
from omni.isaac.core.articulations.articulation_view import ArticulationView

PRIM_PATH = "/World/rby1a/base"  # <-- set to the articulation root you discovered

# Ensure the prim exists
stage = omni.usd.get_context().get_stage()
assert stage.GetPrimAtPath(PRIM_PATH), f"Prim not found: {PRIM_PATH}"

# Create (or reuse) a World to get a Scene (we won't call world.step())
world = World.instance() or World()
scene = world.scene

# Create or reuse the ArticulationView
rby = scene.get_object("rby_view")
if rby is None:
    rby = ArticulationView(prim_paths_expr=PRIM_PATH, name="rby_view")
    scene.add(rby)
try:
    rby.initialize()
except Exception:
    pass

# Build indices for right_arm_0..right_arm_6
dof_names = list(rby.dof_names)
right_idx = sorted(
    [i for i, n in enumerate(dof_names) if n.startswith("right_arm_")],
    key=lambda i: int(dof_names[i].split("_")[-1])
)
if len(right_idx) != 7:
    raise RuntimeError(f"Expected 7 right-arm joints, but found {len(right_idx)}. Names seen: "
                       f"{[dof_names[i] for i in right_idx]}")

# Current pose (fallback to zeros)
q = rby.get_joint_positions()
q = q[0] if getattr(q, "ndim", 1) == 2 else q
q = np.array(q, dtype=float)
if q.size != len(dof_names):
    q = np.zeros(len(dof_names), dtype=float)

# Target for the 7 right-arm DOFs (radians)
target_right = np.deg2rad([0, -5, 0, -120, 0, 70, 0])
goal = q.copy()
goal[right_idx] = target_right

# Advance frames with Kit (no world.step / no sim.step)
app = omni.kit.app.get_app()
timeline = get_timeline_interface()
timeline.play()

T_sec, fps = 3.0, 60.0
steps = max(1, int(T_sec * fps))
for k in range(steps):
    a = (k + 1) / steps
    q_step = (1 - a) * q + a * goal
    rby.set_joint_positions(q_step)
    app.update()

# Snap to exact goal and draw a couple frames
rby.set_joint_positions(goal)
for _ in range(3):
    app.update()

print("Moved right arm joints:", [dof_names[i] for i in right_idx])
