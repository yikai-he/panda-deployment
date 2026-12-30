"""Lab deployment contracts. No ROS, SDK or training imports."""
from pathlib import Path

from .tasks import REGISTRY, button, hammer, reach, window

# These IDs are the wire contract between the sender and controller.
# Change them explicitly when incompatible revisions must reject each other.
LAB_POLICY_IDS = {task: spec.policy for task, spec in REGISTRY.items()}
TASKS = tuple(REGISTRY)
TASK_BY_POLICY = {pid: task for task, pid in LAB_POLICY_IDS.items()}
if len(TASK_BY_POLICY) != len(TASKS):
    raise ValueError("Lab policy IDs must be unique")
WINDOW_TASKS = tuple(t for t, spec in REGISTRY.items() if spec.rules is window)
HOME_TASKS = tuple(t for t, spec in REGISTRY.items() if spec.hardware)
HARDWARE_POLICIES = tuple(LAB_POLICY_IDS[t] for t in HOME_TASKS)
DYNAMIC_TASKS = tuple(t for t, spec in REGISTRY.items() if spec.dynamic_grip)
SITE_LIMIT_TASKS = tuple(t for t, spec in REGISTRY.items() if spec.site_limits)
OBJECT_TASKS = tuple(t for t in SITE_LIMIT_TASKS if REGISTRY[t].rules is not hammer)
RESTRICTED_TCP_POLICIES = tuple(
    spec.policy for spec in REGISTRY.values() if spec.dynamic_grip or spec.restrict_fixed_tcp
)
DYNAMIC_POLICIES = tuple(LAB_POLICY_IDS[t] for t in DYNAMIC_TASKS)
FIXED_POLICIES = tuple(LAB_POLICY_IDS[t] for t in TASKS if t not in DYNAMIC_TASKS)
STREAM_POLICIES = tuple(LAB_POLICY_IDS[t] for t in SITE_LIMIT_TASKS)
HAMMER_POLICY = LAB_POLICY_IDS["hammer"]
CONTROL = dict(sim_freq=200, control_freq=8, scale=.020, horizon=200, reference="measured")
# Lab training URDF, symmetric pad midpoint. Hardware width 0..80 mm
# parametrizes the inner gap from q=0.81 to q=0, linearly in gap (not angle).
# Anchor open TCP at 88.75 mm above Base with hardware EE at 149 mm.
# These are model estimates, not measured EE offsets or clearance guarantees.
_PAD_DZ_MM = (
    -74.131630, -74.313939, -74.370419, -74.301444, -74.106559,
    -73.784459, -73.332955, -72.748887, -72.028016, -71.164854,
    -70.152437, -68.982003, -67.642542, -66.120158, -64.397135,
    -62.450533, -60.250000,
)
# Provisional target buffer only. See LAB_TASKS_CN for trace and stop assumptions.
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
LAB_REACH_RADIUS_M = reach.RADIUS_M
# Nominal closed pad midpoint at MA Home. Verify on site before use.
CLOSED_Z = .07486837
CLOSED_OFFSET = (0, 0, CLOSED_Z - .149)
ROOT = Path(__file__).resolve().parents[2]


# Lab fixture: at identity EE the physical finger line is parallel to Base X.
# The simulated mount already contributes 45 degrees at identity.
WINDOW_START_XYZW = window.START_XYZW
WINDOW_SIM_XYZW = window.SIM_XYZW


def xy_placement(task, position):
    # Lab initial cube, hammer grasp point and window handle ranges in Base mm.
    xmin, xmax, ymin, ymax = {
        "reach": reach.XY_MM,
        "hammer": hammer.XY_MM,
        **window.XY_MM,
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
        raise ValueError(f"Unknown Lab task: {task}")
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
    rules = REGISTRY[task].rules
    return rules.training_goal(task, layout)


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
        raise ValueError("Expected a Lab contract object")
    for key, value in expected.items():
        if key not in contract or contract[key] != value:
            raise ValueError(f"Lab {task}: expected {key}={value!r}")
    layout = contract.get("layout")
    if not isinstance(layout, dict) or layout.get("control") != CONTROL:
        raise ValueError("Invalid Lab layout or control")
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
        raise ValueError(f"Invalid Lab {task} Home or gripper")
    layouts = layout.get("layouts")
    if not isinstance(layouts, dict) or not isinstance(layouts.get(task), dict):
        raise ValueError(f"Missing layout for {task}")
    if task == "hammer":
        hammer.validate_layout(task, layout)
    elif task in WINDOW_TASKS:
        window.validate_layout(task, layout, contract)
    elif task == "button":
        button.validate_layout(task, layout)
    elif task == "reach":
        reach.validate_layout(task, layout)
    return layout["control"]


def check_training(cfg, contract):
    """Match the selected task, including its goal, before using a checkpoint."""
    task = cfg["task"]
    control = validate_contract(task, contract)
    if training_goal(task, contract["layout"]) != cfg["training_goal"]:
        raise ValueError(f"{task}: training_goal 与模型不一致")
    return control
