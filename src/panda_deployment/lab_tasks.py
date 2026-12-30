"""lab-v3 deployment contracts. No ROS, SDK or training imports."""
from pathlib import Path

# These IDs are the wire contract between the sender and controller.
# Change them explicitly when incompatible revisions must reject each other.
LAB_POLICY_IDS = {
    "reach": "panda-reach-lab-v3",
    "push_cube": "panda-push-cube-lab-v3",
    "push_cuboid": "panda-push-cuboid-lab-v3-sim",
    "button": "panda-button-lab-v3-r8-closed-x",
    "window_open": "panda-window-open-lab-v3-sim-push-v3-jaw90",
    "window_close": "panda-window-close-lab-v3-sim-push-v3-jaw90",
    "hammer": "panda-hammer-lab-v3-real-v2-fix2-open-x",
}
TASKS = tuple(LAB_POLICY_IDS)
WINDOW_TASKS = ("window_open", "window_close")
HOME_TASKS = ("reach", "push_cuboid", "button", *WINDOW_TASKS, "hammer")
HARDWARE_POLICIES = tuple(LAB_POLICY_IDS[t] for t in HOME_TASKS)
DYNAMIC_TASKS = ("push_cuboid", *WINDOW_TASKS, "hammer")
OBJECT_TASKS = ("push_cube", "push_cuboid", "button", *WINDOW_TASKS)
SITE_LIMIT_TASKS = (*OBJECT_TASKS, "hammer")
TASK_BY_POLICY = {pid: task for task, pid in LAB_POLICY_IDS.items()}
DYNAMIC_POLICIES = tuple(LAB_POLICY_IDS[t] for t in DYNAMIC_TASKS)
FIXED_POLICIES = tuple(LAB_POLICY_IDS[t] for t in TASKS if t not in DYNAMIC_TASKS)
STREAM_POLICIES = tuple(LAB_POLICY_IDS[t] for t in SITE_LIMIT_TASKS)
HAMMER_POLICY = LAB_POLICY_IDS["hammer"]
CONTROL = dict(sim_freq=200, control_freq=8, scale=.020, horizon=200, reference="measured")
# Lab-v3 training URDF, symmetric pad midpoint. Hardware width 0..80 mm
# parametrizes the inner gap from q=0.81 to q=0, linearly in gap (not angle).
# Anchor open TCP at 88.75 mm above Base with hardware EE at 149 mm.
# These are model estimates, not measured EE offsets or clearance guarantees.
_PAD_DZ_MM = (
    -74.131630, -74.313939, -74.370419, -74.301444, -74.106559,
    -73.784459, -73.332955, -72.748887, -72.028016, -71.164854,
    -70.152437, -68.982003, -67.642542, -66.120158, -64.397135,
    -62.450533, -60.250000,
)
# Provisional target buffer only. See LAB_V3_TASKS_CN for trace and stop assumptions.
DYNAMIC_TCP_TARGET_MARGIN_M = .004
DYNAMIC_TCP_BOUNDS = ((.300, -.185, .023), (.700, .140, .340))
FIXED_GRIP = (255, 5)  # Reach and Button preparation only
DYNAMIC_TOOL = dict(
    pad_offsets_by_width_m=tuple((i / 200., 0., 0., dz / 1000.)
                                 for i, dz in enumerate(_PAD_DZ_MM)),
    # ManiSkill configs/tasks.json, tcp_workspace_base_m. EE limits also apply.
    tcp_workspace_min_base_m=DYNAMIC_TCP_BOUNDS[0],
    tcp_workspace_max_base_m=DYNAMIC_TCP_BOUNDS[1],
    # Site-confirmed Robotiq register bytes, independent of PhysX drive gains.
    robotiq_speed=255, robotiq_force=5, robotiq_max_speed=255, robotiq_max_force=5,
)
LAB_EE_SPEED_WARNING_M_S = .040
LAB_EE_SPEED_LIMIT_M_S = .080
LAB_REACH_RADIUS_M = .05
# Nominal closed pad midpoint at MA Home. Verify on site before use.
CLOSED_Z = .07486837
CLOSED_OFFSET = (0, 0, CLOSED_Z - .149)
ROOT = Path(__file__).resolve().parents[2]


# Lab fixture: at identity EE the physical finger line is parallel to Base X.
# The simulated mount already contributes 45 degrees at identity.
WINDOW_START_XYZW = (0., 0., 2**-.5, 2**-.5)
WINDOW_SIM_XYZW = (0., 0., .3826834323650898, .9238795325112867)


def xy_placement(task, position):
    # Lab-v3 initial cube, hammer grasp point and window handle ranges in Base mm.
    xmin, xmax, ymin, ymax = {
        "reach": (485, 615, -88, 12),
        "hammer": (435, 595, -148, 72),
        "window_open": (505, 545, 81, 101),
        "window_close": (498, 552, -181, -153),
    }[task]
    x, y = (float(v) * 1000 for v in position[:2])
    inside = bool(xmin - 1e-8 <= x <= xmax + 1e-8 and ymin - 1e-8 <= y <= ymax + 1e-8)
    label = "In training range" if inside else "WARNING outside training range"
    return dict(in_training_range=inside, base_xy_mm=[x, y],
                message=f"{label}. Base XY ({x:.1f}, {y:.1f}) mm. Training X {xmin}..{xmax}, Y {ymin}..{ymax} mm.")


def start_xyzw(task):
    if task in WINDOW_TASKS:
        return WINDOW_START_XYZW
    # Hammer already compensates its simulated mount before policy step zero.
    return (0., 0., 0., 1.)


class GoalStreak:
    """Count consecutive valid decisions inside the geometric goal."""
    def __init__(self, required=3):
        if type(required) is not int or not 1 <= required <= CONTROL["horizon"]:
            raise ValueError("success_frames must be an integer from 1 to 200")
        self.required = required
        self.reset()

    def reset(self):
        self.count = 0

    def update(self, inside):
        self.count = self.count + 1 if inside else 0
        return self.count >= self.required


class HorizonMetrics:
    """Score one valid post-action observation per step. Step zero is the reset state."""
    def __init__(self):
        self.step_limit = CONTROL["horizon"]
        self.last = self.observed = self.successes = 0
        self.first = self.final = None

    def record(self, step, inside):
        if inside is None or step <= self.last:
            return
        self.observed += 1
        self.last = step
        if inside:
            self.successes += 1
            if self.first is None:
                self.first = step
        if step == self.step_limit:
            self.final = bool(inside)

    def report(self):
        return dict(episode_success=self.first is not None, final_success=self.final,
                    first_success_step=self.first, success_steps=self.successes,
                    observed_steps=self.observed, evaluation_complete=self.final is not None,
                    success_ratio=self.successes / self.observed if self.observed else None,
                    horizon=CONTROL["horizon"])


def mode(task):
    if task not in TASKS:
        raise ValueError(f"Unknown lab-v3 task: {task}")
    return "policy_controlled" if task in DYNAMIC_TASKS else "fixed_closed"


def session_grip(task, *, root=ROOT):
    """Operating bytes are distinct from the validated hardware ceilings."""
    if task not in HOME_TASKS:
        raise ValueError("No expert session for this task")
    cfg = load_task(task, root)
    if task not in DYNAMIC_TASKS:
        return FIXED_GRIP
    if "gripper" in cfg:
        return cfg["gripper"]["speed"], cfg["gripper"]["force"]
    return _grip_bytes(task, {})


def _grip_bytes(task, overrides):
    if not isinstance(overrides, dict) or set(overrides) - {"speed", "force"}:
        raise ValueError(f"{task}: gripper accepts only speed and force")
    values = []
    for name in ("speed", "force"):
        value = overrides.get(name, DYNAMIC_TOOL.get("robotiq_" + name))
        limit = DYNAMIC_TOOL.get("robotiq_max_" + name)
        if type(value) is not int or type(limit) is not int or not 0 <= value <= limit <= 255:
            raise ValueError(f"Missing or invalid Robotiq {name} and limit for {task}")
        values.append(value)
    return tuple(values)


def home_tcp(task):
    return [.435, -.038, .08875 if mode(task) == "policy_controlled" else CLOSED_Z]


def task_path(task, root=ROOT):
    mode(task)
    return root / "configs/tasks" / (task + ".yaml")


def bundled_checkpoint(task, root=None):
    """Reviewed Lab sessions always use the task's bundled Expert."""
    if task not in HOME_TASKS:
        raise ValueError(f"No bundled Lab Expert for {task}")
    experts = Path("experts") if root is None else (root / "experts").resolve()
    return experts / task / "best.pt"


def resolve_task(task, task_config):
    """Reuse the validated session configuration or load it for a standalone entry."""
    if task_config is None:
        return load_task(task)
    if task_config["task"] != task:
        raise ValueError("Task configuration mismatch")
    return task_config


def load_task(task, root=ROOT, *, checkpoint=None):
    """Use the version-controlled task contract on both hosts."""
    import yaml
    expected_mode = mode(task)
    path = task_path(task, root)
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(cfg, dict) or cfg.get("task") != task or cfg.get("gripper_mode") != expected_mode:
        raise ValueError(f"{path}: expected {task} / {expected_mode}")
    fields = {"training_goal", "task", "artifact", "gripper_mode", "observation_targets"}
    if "gripper" in cfg and task in DYNAMIC_TASKS:
        fields.add("gripper")
        speed, force = _grip_bytes(task, cfg["gripper"])
        cfg["gripper"] = dict(speed=speed, force=force)
    if task == "reach":
        fields.update(("goal_world_m", "T_cad_task_object"))
    targets = cfg.get("observation_targets")
    if (set(cfg) != fields or not isinstance(targets, list)
            or len(targets) != (2 if task == "hammer" else 1)
            or not all(isinstance(s, str) and s.strip() for s in
                       [*targets, cfg["artifact"]])):
        raise ValueError(f"Invalid task fields in {path}")
    artifact = (root / cfg["artifact"]).resolve()
    if task in HOME_TASKS and artifact != bundled_checkpoint(task, root):
        raise ValueError(f"{path}: expected bundled Expert {bundled_checkpoint(task)}")
    if checkpoint is not None:
        artifact = Path(checkpoint).expanduser().resolve(strict=True)
        if not artifact.is_file():
            raise ValueError("--checkpoint 需要单个权重文件")
    cfg["artifact"] = str(artifact)
    return cfg


def training_goal(task, layout):
    """Report simulation geometry in metres, never as hardware movement commands."""
    if task.startswith("window_"):
        stroke = layout["estimated"]["window_stroke"]
        spec = layout["layouts"][task]
        if task == "window_close":
            return dict(stroke_m=stroke, endpoint_m=0, initial_open_m=spec["initial_open_m"],
                        success_opening_m=spec["success_opening_m"])
        return dict(stroke_m=stroke, endpoint_m=spec["target_travel_m"],
                    success_opening_m=spec["success_opening_m"])
    if task == "hammer":
        return dict(nail_target_m=layout["unconfirmed"]["nail"]["target"])
    spec = layout["layouts"][task]
    if task == "button":
        return dict(activation_depth_m=spec["activation_depth"])
    if task == "reach":
        return dict(radius_m=spec["radius"])
    x, y = spec["direction"]
    return dict(delta_base_m=[x * spec["distance"], y * spec["distance"], 0], radius_m=spec["radius"])


def validate_contract(task, contract):
    """Check native SAC metadata without loading any weights or unpickling checkpoints."""
    grip = mode(task)
    free = grip == "policy_controlled"
    home_id = "pad-tip70"
    # Existing deployment artifacts used this ID for the same verified geometry.
    if task != "push_cube" and isinstance(contract, dict) and contract.get("home") == "sim-pad-tip70-v3":
        home_id = "sim-pad-tip70-v3"
    expected = dict(
        schema="lab-v3", physical_contract="lab-v3-tip70-pad-5", task=task, home=home_id,
        robot="Panda+Robotiq-2F85", simulator="ManiSkill-PhysX", observation_dim=39, action_dim=4,
        reference=CONTROL["reference"], action_scale=CONTROL["scale"], control_freq=CONTROL["control_freq"],
        sim_freq=CONTROL["sim_freq"], substeps=25, horizon=CONTROL["horizon"], normalization="none",
        policy_tcp="pad-midpoint", task_tcp="pad-midpoint", policy_tcp_parent="robotiq_arg2f_base_link",
        policy_tcp_offset_m=None, offset_update="each_decision", dynamic_compensation=False,
        observation="lab-world-18,previous18,goal3",
        frame="world-pad-xyz,width/0.085,obj1-xyz-xyzw,obj2-xyz-xyzw",
        action="normalized-world-delta-masked-gripper-v1", gripper_mode=grip,
        action_mask=[1, 1, 1, int(free)], fixed_action=[0, 0, 0, 1],
    )
    if not isinstance(contract, dict):
        raise ValueError("Expected a lab-v3 contract object")
    for key, value in expected.items():
        if key not in contract or contract[key] != value:
            raise ValueError(f"lab-v3 {task}: expected {key}={value!r}")
    layout = contract.get("layout")
    if not isinstance(layout, dict) or layout.get("control") != CONTROL:
        raise ValueError("Invalid lab-v3 layout or control")
    home = layout.get("home", {})
    palm = [0, -.3826834323650898, .9238795325112867, 0]
    sim_ee = [0, 0, 0, 1]
    if task == "button":
        sim_ee = [0, 0, -.3826834323650898, .9238795325112867]
        palm = [0, 0, 1, 0]
    if task in WINDOW_TASKS:
        sim_ee = list(WINDOW_SIM_XYZW)
        palm = [0., -2**-.5, 2**-.5, 0.]
    policy_palm = palm
    if task == "hammer":
        alignment = layout.get("hammer_alignment")
        if not isinstance(alignment, dict) or alignment.get("yaw_deg") != -45:
            raise ValueError("Hammer requires the simulated -45 degree wrist alignment")
        policy_palm = [0, 0, 1, 0]
    if (not isinstance(home, dict) or home.get("id") != expected["home"]
            or home.get("tcp") != home_tcp(task) or home.get("ee_base") != [.435, -.038, .1679745]
            or home.get("ee_xyzw") != sim_ee or home.get("palm_world_wxyz") != palm
            or contract.get("palm_world_wxyz") != policy_palm
            or not isinstance(layout.get("gripper_mode"), dict) or layout["gripper_mode"].get(task) != grip):
        raise ValueError(f"Invalid lab-v3 {task} Home or gripper")
    layouts = layout.get("layouts")
    key = task
    if not isinstance(layouts, dict) or not isinstance(layouts.get(key), dict):
        raise ValueError(f"Missing layout for {task}")
    if task == "hammer":
        spec = layouts[key]
        tool = layout.get("unconfirmed", {}).get("hammer", {})
        if (spec.get("placement_version") != "real-v2"
                or spec.get("nail_xy") != [.3575, .115] or spec.get("nail_half_range_m") != [.0225, .020]
                or tool.get("head_y") != .075 or tool.get("grasp_shift") != 0 or tool.get("grip_y") != 0):
            raise ValueError("Expected Hammer Real V2 with a centered grip and 75 mm head offset")
    if task in WINDOW_TASKS:
        spec = layouts[key]
        if (home.get("jaw_axis_base") != [0, 1, 0] or spec.get("opening_sign") != 1
                or spec.get("yaw_half_range_deg") != 5 or spec.get("handle_center_z") != .180
                or spec.get("red_offset_z") != .040 or layout.get("estimated", {}).get("window_stroke") != .205):
            raise ValueError("Expected Window Push V3 Jaw90 geometry")
        if task == "window_open":
            if (contract.get("reward") != "window-open-push-v3" or spec.get("yaw") != 0
                    or spec.get("xy") != [.565, .162] or spec.get("target_travel_m") != .130
                    or spec.get("success_opening_m") != .100):
                raise ValueError("Expected Window Open Push V3 and 130 mm outward travel")
        elif (contract.get("reward") != "window-close-push-v3" or spec.get("yaw") != 3.141592653589793
              or spec.get("xy") != [.565, -.238] or spec.get("initial_open_m") != .080
              or spec.get("success_opening_m") != .025):
            raise ValueError("Expected Window Close Push V3 Jaw90 and 80 mm initial opening")
    if task == "button":
        spec, measured = layouts[key], layout.get("measured")
        if (home.get("jaw_axis_base") != [1, 0, 0]
                or spec.get("geometry_version") != "button-real-geometry-v2"
                or spec.get("placement_version") != "button-front-v3"
                or spec.get("xy") != [.61, -.038] or spec.get("spread") != [.02, .12]
                or spec.get("yaw_half_range_deg") != 8 or spec.get("activation_depth") != .015
                or not isinstance(measured, dict) or measured.get("button_base") != [.16] * 3
                or measured.get("button_gap") != .05 or measured.get("button") != [.065, .065, .02]
                or measured.get("button_stroke") != .04):
            raise ValueError("Expected Button fixed closed +X, real-v2 geometry and front-v3 placement")
    if task == "reach" and layouts[key].get("radius") != LAB_REACH_RADIUS_M:
        raise ValueError("Invalid Reach success radius")
    return layout["control"]


def check_training(cfg, contract):
    """Match the selected task, including its goal, before using a checkpoint."""
    task = cfg["task"]
    control = validate_contract(task, contract)
    if training_goal(task, contract["layout"]) != cfg["training_goal"]:
        raise ValueError(f"{task}: training_goal 与模型不一致")
    return control
