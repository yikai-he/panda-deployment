"""Offline-only checks for task selection, model contracts and launch boundaries."""
import json
from unittest.mock import Mock

import pytest
import yaml

from scripts import lab_task as cli
from panda_deployment.lab_tasks import DYNAMIC_TASKS, ROOT, TASKS, load_task, home_tcp, validate_contract

from helpers.perception import pair, TEMPLATE
from panda_deployment.control_protocol import LAB_REACH_TASK
from legacy.inference import PolicySession


@pytest.mark.parametrize("task", TASKS)
def test_lab_wire_ids_reject_previous_versions(task):
    from panda_deployment.control_protocol import ActionPreview
    from panda_deployment.lab_tasks import LAB_POLICY_IDS, TASK_BY_POLICY

    current = LAB_POLICY_IDS[task]
    assert current.startswith("panda-" + task.replace("_", "-") + "-lab")
    assert "-lab-v" not in current
    assert TASK_BY_POLICY[current] == task
    for version in (1, 2, 3):
        old = current.replace("-lab", f"-lab-v{version}")
        assert old not in TASK_BY_POLICY
        with pytest.raises(ValueError, match="unsupported action policy task"):
            ActionPreview("a" * 32, 1, "b" * 32, (0, 0, 0, 1), execute_xyz=True, task=True, policy_task=old)


def native(task):
    free = task in DYNAMIC_TASKS
    grip = "policy_controlled" if free else "fixed_closed"
    palm = [0, -.3826834323650898, .9238795325112867, 0]
    home = dict(id="pad-tip70", ee_base=[.435,-.038,.1679745], ee_xyzw=[0,0,0,1],
                tcp=[.435,-.038,.08875 if free else .07486837], palm_world_wxyz=palm)
    control = dict(sim_freq=200, control_freq=8, scale=.02, horizon=200, reference="measured")
    layouts = dict(reach=dict(radius=.05), push_cube=dict(direction=[0,1], distance=.11, radius=.035),
                   push_cuboid=dict(direction=[1,0], distance=.2, radius=.06),
                   window={}, window_open={},
                   hammer=dict(placement_version="real-v2", nail_xy=[.3575,.115], nail_half_range_m=[.0225,.020]),
                   button=dict(activation_depth=.015))
    measured = {}
    if task.startswith("window_"):
        layouts[task] = dict(xy=[.565,-.238], yaw=3.141592653589793, yaw_half_range_deg=5, opening_sign=1,
                             handle_center_z=.18, red_offset_z=.04, initial_open_m=.08, success_opening_m=.025)
        if task == "window_open":
            layouts[task] = dict(xy=[.565,.162], yaw=0, yaw_half_range_deg=5, opening_sign=1,
                                 handle_center_z=.18, red_offset_z=.04, target_travel_m=.130, success_opening_m=.100)
        palm = [0, -2**-.5, 2**-.5, 0]
        home.update(ee_xyzw=[0, 0, .3826834323650898, .9238795325112867],
                    palm_world_wxyz=palm, jaw_axis_base=[0, 1, 0])
    if task == "button":
        palm = [0,0,1,0]
        home.update(ee_xyzw=[0,0,-.3826834323650898,.9238795325112867],
                    palm_world_wxyz=palm, jaw_axis_base=[1,0,0])
        measured.update(button_base=[.16]*3, button=[.065,.065,.02], button_gap=.05, button_stroke=.04)
        layouts["button"].update(geometry_version="button-real-geometry-v2", placement_version="button-front-v3",
                                 xy=[.61,-.038], spread=[.02,.12], yaw_half_range_deg=8)
    return dict(reward=task.replace("_", "-")+"-push-v3" if task.startswith("window_") else None, schema="lab-v3", physical_contract="lab-v3-tip70-pad-5", task=task,
                layout=dict(home=home, measured=measured, hammer_alignment=dict(yaw_deg=-45), control=control, layouts=layouts, estimated=dict(window_stroke=.205 if task.startswith("window_") else .22),
                            unconfirmed=dict(nail=dict(target=.034), hammer=dict(head_y=.075, grasp_shift=0, grip_y=0)), gripper_mode={task:grip}),
                home=home["id"], palm_world_wxyz=[0,0,1,0] if task == "hammer" else palm, robot="Panda+Robotiq-2F85",
                simulator="ManiSkill-PhysX", observation_dim=39, action_dim=4,
                reference="measured", action_scale=.02, control_freq=8, sim_freq=200, substeps=25,
                horizon=200, normalization="none", policy_tcp="pad-midpoint", task_tcp="pad-midpoint",
                policy_tcp_parent="robotiq_arg2f_base_link", policy_tcp_offset_m=None, offset_update="each_decision",
                dynamic_compensation=False, observation="lab-world-18,previous18,goal3",
                frame="world-pad-xyz,width/0.085,obj1-xyz-xyzw,obj2-xyz-xyzw",
                action="normalized-world-delta-masked-gripper-v1", gripper_mode=grip,
                action_mask=[1,1,1,int(free)], fixed_action=[0,0,0,1])


@pytest.mark.parametrize("task", TASKS)
def test_task_preview(task, tmp_path):
    cfg = load_task(task)
    data = native(task)
    path = tmp_path / "manifest.json"
    path.write_text(json.dumps(dict(source_contract=data)))
    info = cli.preview(cfg, path, [1,-1,.5,-.4])
    assert info["measured_ee_speed_limit_m_s"] == .08
    assert info["measured_ee_speed_warning_m_s"] == .04
    assert info["execution_disabled"] and info["control"]["control_freq"] == 8
    assert info["masked_action"][3] == (-.4 if task in DYNAMIC_TASKS else 1)
    assert (info["hardware_tcp_offset_ee_m"] is None) == (task in DYNAMIC_TASKS)
    assert info["requested_delta_base_m"] == [-.02,-.02,.01]
    assert info["training_home_tcp_base_m"] == data["layout"]["home"]["tcp"]
    for change in (dict(task="wrong"), dict(home="wrong"), dict(action_scale=.1), dict(action_mask=[0]*4),
                   dict(gripper_mode="fixed_open"), dict(action_dim=3), dict(reference="previous_target")):
        with pytest.raises(ValueError):
            validate_contract(task, dict(data, **change))
    with pytest.raises(ValueError):
        cli.preview(cfg, path, [1,0,float("nan"),1])
    with pytest.raises(ValueError, match="training_goal"):
        cli.preview(dict(cfg, training_goal={}), path)


@pytest.mark.parametrize("role,flags", [("controller", ["--start", "--confirm-fci-and-collision-settings"]),
                                         ("policy", ["--inference-only"])])
def test_no_implicit_execution(role, flags, monkeypatch):
    from panda_deployment import lab_tasks
    monkeypatch.setattr(lab_tasks, "DYNAMIC_TOOL", {})
    run = Mock(return_value=0)
    monkeypatch.setattr(cli.subprocess, "call", run)
    for task in TASKS:
        assert cli.main(role, ["--task", task]) == 0
        if task != "reach" and (role == "policy" or task in DYNAMIC_TASKS):
            with pytest.raises(SystemExit):
                cli.main(role, ["--task", task, *flags])
    run.assert_not_called()
    if role == "controller":
        with pytest.raises(SystemExit):
            cli.main(role, ["--task", "reach", "--start"])
        with pytest.raises(SystemExit):
            cli.main(role, ["--task", "reach", *flags])
        run.assert_not_called()


def test_local_config(tmp_path, monkeypatch):
    import shutil
    shutil.copytree(ROOT / "configs/tasks", tmp_path / "configs/tasks")
    local = tmp_path / "configs/local/tasks/reach.yaml"
    local.parent.mkdir(parents=True)
    cfg = dict(artifact="my_model", goal_world_m=[.04,.7,.15])
    local.write_text(yaml.safe_dump(cfg))
    task = load_task("reach", tmp_path)
    assert task["artifact"] == str(tmp_path / "experts/reach/best.pt")
    from panda_deployment import lab_site
    monkeypatch.setattr("panda_deployment.lab_tasks.load_task", lambda key: load_task(key, tmp_path))
    episode = tmp_path / "episode.yaml"
    episode.write_text("task: reach")
    resolved = lab_site.episode_settings("reach", episode, task_stream=True)
    assert resolved["goal_world_m"] == "auto"
    assert resolved["table_z_base_m"] == 0 and resolved["reach_height_m"] == .15
    assert resolved["tcp_offset_ee_m"][2] == pytest.approx(home_tcp("reach")[2]-.149)
    assert resolved["T_cad_task_object"]["cube"] == task["T_cad_task_object"]
    episode.write_text("task: reach\ntcp_offset_ee_m: [0,0,0]")
    with pytest.raises(ValueError, match="closed-pad"):
        lab_site.episode_settings("reach", episode, task_stream=True)
    local.write_text(yaml.safe_dump(dict(cfg, task="button")))
    assert load_task("reach", tmp_path) == task


def check_reach_session(path, source, head):
    import time
    from dataclasses import replace
    from panda_deployment.action_adapter import ActionAdapter
    from panda_deployment.lab_policy import LabPolicy

    assert cli.main("policy", ["--task", "reach", "--checkpoint", str(path)]) == 0
    config = yaml.safe_load(TEMPLATE.read_text())
    config.update(task=LAB_REACH_TASK, artifact=path.name)
    config["robot_state"]["gripper_opening_ratio"] = 0
    settings = path.parent / "session.yaml"
    settings.write_text(yaml.safe_dump(config))
    assert "calibrated" in PolicySession(settings, live=True).setup_error
    config["calibration"]["status"] = "calibrated"
    config["calibration"]["T_base_camera"][0][3] = .2
    settings.write_text(yaml.safe_dump(config))
    session = PolicySession(settings, live=True)
    assert session.setup_error is None
    assert session.metadata()["artifact_manifest"]["source"] == source
    sid = "a" * 32
    state = dict(status="ok", controller_status="armed", controller_sequence=5,
                 reader_session_id="reader", controller_session_id=sid,
                 failure_code=None, gripper_opening_ratio=0, tcp_world_m=[0., .6, .2])
    state["robot_state_receive_monotonic_ns"] = time.monotonic_ns()
    session.ros_state = Mock()
    session.ros_state.sample.return_value = (state, None)
    frame, pose = pair()
    row = session.process(replace(frame, acquisition_monotonic_ns=time.monotonic_ns()), pose)
    assert row["action_valid"] and row["task"] == LAB_REACH_TASK and row["task_id"] == head
    assert row["action"][3] == 1
    # Feed the exact same camera pose, TCP and goal through the shared Lab builder.
    import numpy as np
    from panda_deployment.lab_episode import Decisions
    calibration = path.parent / "calibration.yaml"
    calibration.write_text(yaml.safe_dump(config["calibration"]))
    episode = path.parent / "episode.yaml"
    episode.write_text(yaml.safe_dump(dict(task="reach", ipc_directory="ipc",
                                          goal_world_m=config["goal"]["position_m"],
                                          T_cad_task_object={"cube": config["calibration"]["T_cad_task_object"]})))
    decisions = Decisions("reach", episode, calibration, None, preview=session.policy, task_stream=True)
    shared = decisions.observe(frame, {"cube": replace(pose, object_id="cube")},
                               dict(tcp_base_m=[.44, 0., .2], width_m=0., executed_steps=0))
    np.testing.assert_allclose(shared["observation"], row["observation"], atol=1e-6)
    np.testing.assert_allclose(shared["action"], row["action"], atol=1e-6)
    ActionAdapter.lab_reach().preview(row["action"], seed_tcp_world_m=row["observation"][:3])
    # Drive the actual sender through serialization and a simulated terminal reply.
    from collections import deque
    from unittest.mock import patch
    from scripts import ros_state_reader as sender
    from panda_deployment.control_protocol import MotionResult, decode, encode

    initial = dict(session_id="reader", controller_state=dict(session_id=sid, sequence=5))
    results = deque()
    def publish(wire):
        request = decode(wire)
        assert request.policy_task == LAB_REACH_TASK and list(request.action) == row["action"]
        results.append(encode(MotionResult(sid, 5, time.time_ns(), "stopped", "task_step_limit")))

    ros = Mock()
    ros.is_shutdown.return_value = False
    with patch.object(sender, "fresh_controller_snapshot", return_value=initial):
        response = sender.send_task_actions(ros, Mock(publish=publish), [], deque(), results, None, initial, rows=iter([row]))
    assert response["episode_outcome"] == "horizon"
    with pytest.raises(ValueError, match="preview only"):
        LabPolicy("reach", mock=True).act(None)


@pytest.mark.parametrize("task", TASKS)
def test_preview_checkpoint_swap(task, tmp_path):
    torch = pytest.importorskip("torch")
    import numpy as np
    from panda_deployment.lab_policy import LabPolicy

    contract = native(task)
    state = dict(action_scale=torch.ones(4), action_bias=torch.zeros(4))
    for name, size in [("backbone.0", (256, 39)), ("backbone.2", (256, 256)), ("fc_mean", (4, 256))]:
        state[name + ".weight"] = torch.zeros(size)
        state[name + ".bias"] = torch.zeros(size[0])
    state["fc_mean.bias"][3] = -.5
    ckpt = tmp_path / "best.pt"
    torch.save(dict(contract=contract, actor=state, config=dict(
        contract=contract, hidden_sizes=[256, 256], activation="ReLU")), ckpt)
    if task == "reach":
        check_reach_session(ckpt, "native_sac", None)
    row = LabPolicy(task, checkpoint=ckpt).predict(np.zeros(39, np.float32))
    assert row["source"] == "native_sac" and row["execution_disabled"]
    assert row["masked_action"][3] == pytest.approx(np.tanh(-.5) if task in DYNAMIC_TASKS else 1)
    with pytest.raises(ValueError, match="expected task"):
        LabPolicy("reach" if task != "reach" else "hammer", checkpoint=ckpt)


@pytest.mark.parametrize("task", ["reach", "hammer"])
def test_sawyer_sac_mean_and_mask(task, tmp_path):
    torch = pytest.importorskip("torch")
    from torch import nn
    from panda_deployment.lab_policy import LabPolicy

    with torch.random.fork_rng(devices=[]):
        torch.random.default_generator.manual_seed(17)
        backbone = nn.Sequential(
            nn.Linear(39, 256), nn.LayerNorm(256), nn.Tanh(),
            nn.Linear(256, 256), nn.LeakyReLU(0.01),
            nn.Linear(256, 256), nn.LeakyReLU(0.01),
            nn.Linear(256, 256), nn.LeakyReLU(0.01),
        )
        mean = nn.Linear(256, 4)
        obs = torch.randn(39)
    obs[3] = 0 if task == "reach" else 0.5
    contract = native(task)
    state = dict(action_scale=torch.ones(4), action_bias=torch.zeros(4))
    state.update(backbone.state_dict(prefix="backbone."))
    state.update(mean.state_dict(prefix="fc_mean."))
    config = dict(contract=contract, network="sawyer", hidden_sizes=[256] * 4,
                  activation="LayerNorm+Tanh/LeakyReLU(0.01)")
    path = tmp_path / "best.pt"
    payload = dict(contract=contract, actor=state, config=config)
    torch.save(payload, path)
    if task == "reach":
        check_reach_session(path, "native_sac", None)
    policy = LabPolicy(task, checkpoint=path)
    expected = mean(backbone(obs)).tanh().detach()
    torch.testing.assert_close(torch.from_numpy(policy.actor.act(obs.numpy())), expected)
    if task == "reach":
        expected[3] = 1
    torch.testing.assert_close(torch.from_numpy(policy.act(obs.numpy())), expected)

    torch.save(dict(payload, config=dict(config, network="relu")), path)
    with pytest.raises(ValueError, match="Incompatible checkpoint"):
        LabPolicy(task, checkpoint=path)
    state["backbone.1.weight"][0] = float("nan")
    torch.save(payload, path)
    with pytest.raises(ValueError, match="Invalid actor tensor"):
        LabPolicy(task, checkpoint=path)


def test_bc_head_order_and_contract_checks(tmp_path):
    torch = pytest.importorskip("torch")
    import numpy as np
    from panda_deployment.lab_policy import BC_KIND, LabPolicy

    tasks = ["hammer", "reach"]
    contracts = {t: native(t) for t in tasks}
    data = dict(schema="lab-v3", task_contracts=contracts)
    state = dict(action_low=-torch.ones(4), action_high=torch.ones(4))
    for i, size in [(0, 39), (3, 256), (5, 256), (7, 256)]:
        state[f"shared_network.{i}.weight"] = torch.zeros(256, size)
        state[f"shared_network.{i}.bias"] = torch.zeros(256)
    state["shared_network.1.weight"] = torch.ones(256)
    state["shared_network.1.bias"] = torch.zeros(256)
    for i in range(2):
        state[f"mean_heads.{i}.weight"] = torch.zeros(4, 256)
        state[f"mean_heads.{i}.bias"] = torch.full((4,), i - .5)
    payload = dict(kind=BC_KIND, state_dict=state, hidden_dim=256, task_order=tasks,
                   metadata=dict(data_contract=data, training_datasets=dict.fromkeys(tasks, "test")))
    path = tmp_path / "policy.pt"
    torch.save(payload, path)
    check_reach_session(path, "bc", 1)
    for i, task in enumerate(tasks):
        row = LabPolicy(task, checkpoint=path).predict(np.zeros(39, np.float32))
        assert row["source"] == "bc" and row["task_id"] == i and row["execution_disabled"]
        expected = np.tanh(i - .5)
        np.testing.assert_allclose(row["masked_action"], [expected]*3 + [expected if i == 0 else 1], atol=1e-6)
    with pytest.raises(ValueError, match="head"):
        LabPolicy("button", checkpoint=path)
    parity = dict(observations=torch.zeros(8, 39), actions={"reach": torch.zeros(8, 4)})
    for change in (dict(kind="unknown"), dict(metadata=dict(data_contract=data, parity=parity)), dict(task_order=["reach", "reach"]),
                   dict(metadata=dict(data_contract=dict(backend="mjx-jax"))),
                   dict(metadata=dict(data_contract=data, training_datasets={"hammer": "test"})),
                   dict(state_dict={**state, "action_high": torch.zeros(4)}),
                   dict(state_dict={**state, "shared_network.1.bias": torch.zeros(256, 1)}),
                   dict(state_dict={**state, "mean_heads.1.weight": torch.zeros(256, 4)}),
                   dict(state_dict={**state, "mean_heads.1.bias": torch.full((4,), float("nan"))})):
        torch.save({**payload, **change}, path)
        with pytest.raises(ValueError):
            LabPolicy("reach", checkpoint=path)


def test_preview_matches_lab_reach_hardware_math():
    import numpy as np
    from panda_deployment.action_adapter import ActionAdapter, lab_action_preview

    adapter = ActionAdapter.lab_reach()
    for seed in [[0, .6, .2], [.499, .351, .02]]:
        action = [1., -1., -.75, -.5]
        row = lab_action_preview("reach", action, seed)
        target = adapter.preview(row["masked_action"], seed_tcp_world_m=seed)
        np.testing.assert_array_equal(row["target_tcp_base_m"], target.candidate_target_base_m)
        assert row["clipped"] == target.training_target_clipped
        assert action[3] == -.5


@pytest.mark.parametrize("task", TASKS)
def test_all_tasks_launch_the_same_live_pipeline(task, tmp_path, monkeypatch):
    weights = tmp_path / "policy.pt"
    weights.touch()
    run = Mock(return_value=0)
    monkeypatch.setattr("scripts.lab_perception.run_perception", run)
    assert cli.main("policy", ["--task", task, "--checkpoint", str(weights), "--inference-only", "--visualize"]) == 0
    assert run.call_args.args == (task,)
    args = run.call_args.kwargs
    assert args["visualize"] and args["task_stream"] and args["checkpoint"] == weights
    assert args["live"] == ROOT / "configs/local/camera.yaml"
    assert args["episode"] == ROOT / "configs/tasks" / (task + ".yaml")


def test_hammer_contract_requires_aligned_policy_pose():
    data = native("hammer")
    legacy = native("hammer")
    legacy["layout"]["unconfirmed"]["hammer"].update(head_y=.108, grasp_shift=.012, grip_y=-.012)
    with pytest.raises(ValueError, match="Hammer Real V2"):
        validate_contract("hammer", legacy)
    with pytest.raises(ValueError):
        validate_contract("hammer", dict(data, palm_world_wxyz=data["layout"]["home"]["palm_world_wxyz"]))
    with pytest.raises(ValueError):
        validate_contract("hammer", dict(data, layout=dict(data["layout"], hammer_alignment=dict(yaw_deg=45))))


@pytest.mark.parametrize("task", TASKS)
def test_builtin_experiment(task, monkeypatch):
    from panda_deployment import lab_tasks, lab_site
    from panda_deployment.controller import load_lab_controller
    if task in DYNAMIC_TASKS:
        with monkeypatch.context() as missing:
            missing.setattr(lab_tasks, "DYNAMIC_TOOL", {})
            with pytest.raises(ValueError, match="Robotiq"):
                load_lab_controller(task, None)
    monkeypatch.setattr(lab_tasks, "DYNAMIC_TOOL", dict(
        pad_offsets_by_width_m=[[0,0,0,-.08],[.08,0,0,-.06]],
        tcp_workspace_min_base_m=[.2,-.5,.01], tcp_workspace_max_base_m=[.8,.5,.5],
        robotiq_max_speed=20, robotiq_max_force=5))
    adapter, limits = load_lab_controller(task, None)
    assert limits.configuration_path == "builtin://lab/" + task
    assert limits.max_speed == .08 and limits.measured_ee_speed_warning_m_s == .04
    assert limits.dynamics_factors == (.05,)*3
    episode = lab_tasks.task_path(task)
    lab_site.check_geometry(task, episode, adapter, limits)
    settings = lab_site.episode_settings(task, episode, task_stream=True)
    assert settings["success_frames"] == (1 if task=="button" else 3)
    if task == "reach":
        assert settings["goal_world_m"] == "auto"
        assert settings["table_z_base_m"] == 0 and settings["reach_height_m"] == .15


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
def test_sim_tool_shared_by_controller_and_preview(task, monkeypatch):
    from panda_deployment import lab_tasks
    from panda_deployment.controller import load_lab_controller

    adapter, limits = load_lab_controller(task, None)
    run = Mock(return_value=0)
    monkeypatch.setattr(cli.subprocess, "call", run)
    assert cli.main("controller", ["--task", task]) == 0
    with pytest.raises(SystemExit):
        cli.main("controller", ["--task", task, "--start"])
    run.assert_not_called()
    with pytest.raises(SystemExit):
        cli.main("controller", ["--task", task, "--start", "--confirm-fci-and-collision-settings"])
    run.assert_not_called()
    info = cli.preview(load_task(task))
    assert info["execution_disabled"] and info["tcp_status"] == "estimated_lab_pad_midpoint"
    assert info["dynamic_tool"]["pad_offsets_by_width_m"] == limits.pad_offsets_by_width_m
    assert limits.robotiq_caps == lab_tasks.session_grip(task) == (255, 5)
    assert limits.tcp_workspace == ((.300, -.185, .023), (.700, .140, .340))
    for width, dz in [(0., -.074131630), (.04, -.072028016), (.08, -.06025)]:
        assert tuple(adapter.pads.offset(width)) == pytest.approx((0., 0., dz))
    # The longest extension occurs near 10 mm, not at either endpoint.
    with pytest.raises(RuntimeError, match="outside"):
        limits.check_tcp((.435, -.038, .0972), (0., 0., 0., 1.), "test")
    limits.check_tcp((.435, -.038, .0974), (0., 0., 0., 1.), "test")


def test_pad_curve_matches_training_linkage():
    from math import cos, sin
    from panda_deployment.lab_tasks import DYNAMIC_TOOL

    def gap(q):
        return 2 * (30.6011 + 37.6*cos(q) - 43*sin(q) - 22.0203446692936 - 3.175)

    table = DYNAMIC_TOOL["pad_offsets_by_width_m"]
    assert len(table) == 17
    for i, (width, dx, dy, dz) in enumerate(table):
        assert (width, dx, dy) == (i * 5 / 1000, 0., 0.)
        target = gap(.81) + width / .08 * (gap(0.) - gap(.81))
        lo, hi = 0., .81
        for _ in range(40):
            q = (lo + hi) / 2
            if gap(q) > target:
                lo = q
            else:
                hi = q
        extension = 37.6*sin(q) + 43*(cos(q) - 1)
        assert abs(1000*dz + 60.25 + extension) < 1e-6


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
def test_dynamic_training_bounds_match_on_both_hosts(task):
    from panda_deployment.action_adapter import lab_action_preview
    from panda_deployment.controller import load_lab_controller
    adapter, _ = load_lab_controller(task, None)
    for seed, sign, expected in [([.18, .855, .335], 1, [.7, -.185, .34]),
                                 ([-.135, .465, .028], -1, [.3, .14, .023])]:
        action = [sign, sign, sign, -1]
        offline = lab_action_preview(task, action, seed)
        from panda_deployment.control_protocol import RobotMeasurement
        ee = (seed[1] - .16, -seed[0], seed[2] + .06025)
        state = RobotMeasurement(1, ee, (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, .08)
        preview = adapter.preview(action, measurement=state)
        assert offline["clipped"] and preview.training_target_clipped
        assert offline["target_tcp_base_m"] == pytest.approx(expected)
        assert preview.candidate_target_base_m == pytest.approx(expected)


def test_button_mount_and_geometry_contract():
    from panda_deployment.lab_tasks import LAB_POLICY_IDS, start_xyzw
    from panda_deployment.perception.transforms import rotation_matrix_xyzw
    import numpy as np
    cfg = load_task("button")
    rotation = cli.preview(cfg)["required_start_ee_xyzw"]
    assert rotation == start_xyzw("button")
    np.testing.assert_allclose(rotation_matrix_xyzw(rotation)[:, 0], [1, 0, 0], atol=1e-8)
    assert LAB_POLICY_IDS["button"] != "panda-button-lab-v3-sim"
    for key, value in (("jaw_axis_base", [0,1,0]), ("ee_xyzw", [0,0,.3826834323650898,.9238795325112867]), ("ee_xyzw", [0,0,0,1])):
        data = native("button")
        data["layout"]["home"][key] = value
        with pytest.raises(ValueError):
            validate_contract("button", data)
    data = native("button")
    data["layout"]["measured"]["button_gap"] = .07
    with pytest.raises(ValueError):
        validate_contract("button", data)


def test_task_rejects_mismatched_bundled_expert(tmp_path):
    path = tmp_path / "configs/tasks/reach.yaml"
    path.parent.mkdir(parents=True)
    cfg = yaml.safe_load((ROOT / "configs/tasks/reach.yaml").read_text())
    cfg["artifact"] = "experts/button/best.pt"
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="bundled Expert"):
        load_task("reach", tmp_path)


def test_checkpoint_override_is_explicit_and_file_only(tmp_path):
    path = tmp_path / "custom.pt"
    path.touch()
    assert load_task("reach", checkpoint=path)["artifact"] == str(path)
    assert load_task("reach")["artifact"] == str(ROOT / "experts/reach/best.pt")
    with pytest.raises(ValueError, match="--checkpoint"):
        load_task("reach", checkpoint=tmp_path)


@pytest.mark.parametrize("role,flags", [
    ("controller", ["--list", "--preview-only", "--confirm-fci-and-collision-settings"]),
    ("controller", ["--task", "reach", "--start", "--reviewed-home", "--state-only",
                    "--confirm-fci-and-collision-settings"]),
    ("controller", ["--task", "reach", "--start", "--reviewed-home", "--episode", "custom.yaml",
                    "--confirm-fci-and-collision-settings"]),
    ("policy", ["--list", "--inference-only"]),
    ("policy", ["--task", "reach", "--seed", "0"]),
    ("unknown", ["--task", "reach", "--start", "--reviewed-home", "--confirm-fci-and-collision-settings"]),
])
def test_conflicting_modes_rejected_before_launch(monkeypatch, role, flags):
    monkeypatch.setattr(cli.sys.stdin, "isatty", lambda: True)
    launch = Mock()
    monkeypatch.setattr(cli.subprocess, "call", launch)
    monkeypatch.setattr("scripts.lab_perception.run_perception", launch)
    with pytest.raises(SystemExit) as exc:
        cli.main(role, flags)
    assert exc.value.code == 2
    launch.assert_not_called()


def test_checkpoint_preflight_rejects_legacy_directory(tmp_path):
    from panda_deployment.lab_policy import check_checkpoint

    (tmp_path / "manifest.json").write_text("{}")
    with pytest.raises(ValueError, match="Missing policy for reach"):
        check_checkpoint("reach", tmp_path)


def test_task_grip_override_is_local_and_reloaded(tmp_path):
    from panda_deployment.lab_tasks import HOME_TASKS, session_grip, task_path

    for task in HOME_TASKS:
        assert session_grip(task) == (255, 5)
    path = task_path("hammer", tmp_path)
    path.parent.mkdir(parents=True)
    original = task_path("hammer").read_text()
    path.write_text(original + "\ngripper: {speed: 85}\n")
    assert session_grip("hammer", root=tmp_path) == (85, 5)
    cfg = load_task("hammer", tmp_path)
    assert cli.preview(cfg)["dynamic_tool"]["robotiq_speed"] == 85
    cfg["gripper"]["speed"] = 2
    cfg["training_goal"].clear()
    assert load_task("hammer", tmp_path)["training_goal"]["nail_target_m"] == .034
    assert session_grip("hammer", root=tmp_path) == (85, 5)
    path.write_text(original + "\ngripper: {force: 4}\n")
    assert session_grip("hammer", root=tmp_path) == (255, 4)
    assert all(session_grip(task) == (255, 5) for task in HOME_TASKS)


@pytest.mark.parametrize("task, settings", [
    ("hammer", "{speed: 256}"), ("hammer", "{force: 6}"), ("hammer", "{force: -1}"),
    ("hammer", "{speed: true}"), ("hammer", "{speed: 10.0}"), ("hammer", "null"),
    ("hammer", "{max_force: 100}"), ("hammer", "{force_threshold: 100}"),
    ("reach", "{speed: 20}"), ("button", "{force: 3}"), ("push_cube", "{}"),
])
def test_task_grip_rejects_bad_registers_and_cap_changes(tmp_path, task, settings):
    from panda_deployment.lab_tasks import task_path
    path = task_path(task, tmp_path)
    path.parent.mkdir(parents=True)
    path.write_text(task_path(task).read_text() + f"\ngripper: {settings}\n")
    with pytest.raises(ValueError):
        load_task(task, tmp_path)


def test_reach_npz_directory_without_legacy_session(tmp_path, monkeypatch):
    pytest.importorskip("torch")
    import sys
    import numpy as np
    from panda_deployment.lab_policy import LabPolicy, FORMAT, REACH_CONTROLLER, reach_environment, sha256_file

    monkeypatch.setitem(sys.modules, "legacy.inference", None)
    contract = native("reach")
    weights = {}
    for i, shape in enumerate(((256, 39), (256, 256), (4, 256))):
        weights[f"weight{i}"] = np.zeros(shape, np.float32)
        weights[f"bias{i}"] = np.zeros(shape[0], np.float32)
    weights["bias2"][0] = .25
    obs = np.zeros(39, np.float32)
    expected = np.array([np.tanh(.25), 0., 0., 1.], np.float32)
    np.savez(tmp_path / "model.npz", **weights)
    np.savez(tmp_path / "parity.npz", observations=obs[None], native_actions=expected[None])
    manifest = dict(format=FORMAT, controller=REACH_CONTROLLER, inference="tanh_mean", policy_hz=8,
                    source_contract=contract, environment=reach_environment(contract),
                    model_sha256=sha256_file(tmp_path / "model.npz"), parity_sha256=sha256_file(tmp_path / "parity.npz"),
                    parity=dict(task_id=None, samples=1, mean_abs_error=0, max_abs_error=0))
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    np.testing.assert_allclose(LabPolicy("reach", checkpoint=tmp_path).act(obs), expected, atol=1e-6)
    (tmp_path / "parity.npz").write_bytes(b"corrupted")
    with pytest.raises(ValueError, match="parity digest mismatch"):
        LabPolicy("reach", checkpoint=tmp_path)


def test_shared_controller_task_profiles():
    from panda_deployment.controller import load_lab_controller
    from panda_deployment.lab_tasks import HOME_TASKS, LAB_POLICY_IDS, RESTRICTED_TCP_POLICIES
    from panda_deployment.tasks import TaskSpec, reach

    assert not TaskSpec(reach, "offline-test", site_limits=False).hardware
    assert HOME_TASKS == ("reach", "push_cuboid", "button", "window_open", "window_close", "hammer")
    assert DYNAMIC_TASKS == ("push_cuboid", "window_open", "window_close", "hammer")
    for task in TASKS:
        adapter, _ = load_lab_controller(task, None)
        policy = LAB_POLICY_IDS[task]
        assert adapter.policy_task == policy
        assert adapter.execution_task == (None if task == "reach" else policy)
        assert (adapter.pads is not None) == (task in DYNAMIC_TASKS)
        assert (policy in RESTRICTED_TCP_POLICIES) == (task in (*DYNAMIC_TASKS, "button"))
