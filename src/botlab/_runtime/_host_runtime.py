"""Local runtime session: the third botlab_host state.

Offline host: declarations + compiled plan only. Browser: the TypeScript
bridge replaces the host module outright. Here: a session owns the plan
executor, a physics adapter (native MuJoCo), optional ONNX models and an
optional display server, and drives the control loop with the same semantics
as the browser stack — observations fill at the control-step boundary, the
graph executes once, the output reaches physics as ctrl or a substep PD view,
then physics substeps run for the rest of the control period.
"""

import asyncio
import inspect
import os
import select
import time
from collections.abc import Mapping
from contextlib import contextmanager
from copy import deepcopy
from types import MappingProxyType

from .._compat import zip
from .._control import ControllerInput, ControllerOutput
from .._host import declare_sensor_samples_width, physics_steps_per_control_tick
from ..sdk._runtime_types import Frame

_DISPLAY_POLL_SECONDS = 0.005
_STATS_INTERVAL_SECONDS = 1.0
# macOS coalesces timer wakeups: time.sleep(15 ms) returns after 15-22 ms,
# a kqueue timeout after ~16 ms. Linux nanosleep is already exact and Windows
# has no kqueue. One empty queue per process; it only ever times out.
_KQUEUE = select.kqueue() if hasattr(select, "kqueue") else None


def _sleep(seconds):
    if _KQUEUE is not None:
        _KQUEUE.control([], 1, seconds)
    else:
        time.sleep(seconds)



class _Pacer:
    """Real-time clock for interactive runs: one control period per step.

    The step's own work counts toward its period; a stall longer than one
    period re-anchors instead of catching up with a burst the browser could
    not render. The wait uses the platform's most accurate sleeper and spins
    its last stretch: a plain ``time.sleep`` oversleeps short waits by
    several milliseconds on macOS (a 20 ms period landed at ~33 Hz).
    """

    _SPIN_SECONDS = 0.002

    def __init__(self, control_hz):
        self._period = 1.0 / control_hz
        self._deadline = None

    def reset(self):
        self._deadline = None

    def wait(self):
        now = time.monotonic()
        # Behind by more than one period means a stall, not the step's own
        # work: re-anchor instead of catching up with a burst.
        if self._deadline is None or now - self._deadline > self._period:
            self._deadline = now
        self._deadline += self._period
        target = time.perf_counter() + max(0.0, self._deadline - time.monotonic())
        sleep = target - time.perf_counter() - self._SPIN_SECONDS
        if sleep > 0.0:
            _sleep(sleep)
        while time.perf_counter() < target:
            pass


def _observation_robot_reference(data):
    """Explicit robot reference of an observation node; None means "no reference"."""
    robot = (data or {}).get("robot")
    if not isinstance(robot, str) or robot in ("", "auto"):
        return None
    return robot


def scoped_node_id(owner, node_id):
    """Controllers compile independently. Qualify IDs shared outside their graph."""
    if owner is None:
        return node_id
    return owner.replace("%", "%25").replace(":", "%3A") + ":" + node_id


def _with_imu_sensors(nodes, robot_id):
    """Write ``imuSensors`` on every observation node (mujocoPolicyController.parseNode).

    Plans that predate the field preferred IMU sensors exactly when the observed
    robot resource id was "g1"; absence keeps that, resolved once here.
    """
    resolved = []
    for node in nodes:
        node_type = node.get("type")
        if not (isinstance(node_type, str) and node_type.startswith("obs-")):
            resolved.append(node)
            continue
        data = node.get("data") or {}
        flag = data.get("imuSensors")
        if flag is not None and not isinstance(flag, bool):
            raise RuntimeError(
                f'[botlab] PolicyController observation node "{node.get("id")}" '
                "imuSensors must be a boolean"
            )
        if flag is None:
            flag = (_observation_robot_reference(data) or robot_id) == "g1"
        resolved.append(dict(node, data=dict(data, imuSensors=flag)))
    return resolved


class PooledModelRuntime:
    """predictModel backing for custom controllers: shared ONNX session pool.

    Paths resolve through botlab_host.resourceSource (the declaration state
    knows every resource source); shapes go through the same dynamic-dim
    inference the model node uses.
    """

    def __init__(self, pool=None, path_resolver=None):
        if pool is None:
            from ._processors._model import shared_session_pool

            pool = shared_session_pool()
        self._pool = pool
        self._path_resolver = path_resolver

    async def predict(self, resource_id, values):
        import botlab_host
        import numpy as np

        from ._processors._model import input_tensor_dims_from_metadata

        source = botlab_host.resourceSource(resource_id)
        path = (
            self._path_resolver(source)
            if self._path_resolver is not None
            else source
        )
        session = self._pool.get(resource_id, path)
        array = np.asarray(values, dtype=np.float32)
        inputs = session.get_inputs()
        primary = inputs[0]
        metadata = {"is_tensor": True, "shape": list(primary.shape)}
        dims = input_tensor_dims_from_metadata(
            metadata, f'input "{primary.name}"', int(array.size)
        )
        outputs = session.run(None, {primary.name: array.reshape(dims)})
        return np.asarray(outputs[0], dtype=np.float32).ravel().tolist()


class LocalRuntimeSession:
    """Physics-agnostic driver; adapters provide MuJoCo, models and display.

    The SDK's controller callbacks and Model.predict are async (the browser
    bridge returns promises); this session owns one event loop and drives
    them to completion per control step.
    """

    def __init__(self, physics, display=None, models=None, registry=None,
                 control_hz=50, physics_hz=200, path_resolver=None, project_directory=None):
        from pathlib import Path

        self._project_directory = (
            Path(project_directory).resolve() if project_directory is not None else None
        )
        self._physics = physics
        self._display = display
        self._models = models
        self._registry = registry
        self._has_scans = False
        self._path_resolver = path_resolver
        self._executor = None
        self._groups = []
        self._computations = {}
        self.scene_events = []
        self._plan_nodes = None
        self._plan_output = {}
        self._plan_robot_id = None
        self._modifier = None
        self._reset_callback = None
        self._step_callback = None
        self._step_robot_ids = None
        self._observation_bindings = {}
        self._step_observations = {}
        self._current_frame = None
        self._in_plan_step = False
        self._pending_plan_reset = None
        self._plan_step_offset = 0
        self._metric_bindings = []
        self._completed_steps = 0
        self.completed = False
        self._active_step_limit = None
        self._run_step_limit = None
        self._run_revision = 0
        self._recorder = None
        self._substep_observer = None
        self._rgb_previews = {}
        self._step_data = None
        self._custom_step_active = False
        self._custom_step_actions = {}
        self._layouts = {}
        self._pd_index_cache = {}
        self._custom_bindings = []
        self._sensor_bindings = {}
        self._metrics = {}
        self._machines = {}
        self._calls = 0
        self._inference_ms = 0.0
        self._control_hz = control_hz
        self._physics_hz = physics_hz
        self._loop = asyncio.new_event_loop()
        self._closed = False
        # Interactive clock (``botlab run --native`` with a browser attached
        # and no step cap): the loop paces itself to control_hz and applies
        # browser commands at every step boundary. It starts held: the browser
        # attaches long before its scene is loaded, so the clock waits for its
        # first play instead of starting an episode nobody is watching.
        self._paused = True
        self._pending_user_reset = False
        self._pending_reset_placement = "initial"
        self._display_running = False
        self._stats_mark = None
        self._command_node_ids = ()
        self._published_readback = None
        self._queried_keys = set()
        self._published_claimed = None

    def _call_maybe_async(self, result):
        if inspect.isawaitable(result):
            return self._loop.run_until_complete(result)
        return result

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._rgb_previews.clear()
        errors = []
        if self._command_node_ids:
            from ._command_input import release_command_node
            from ._observations import clear_injected_commands, clear_pose_velocity_states

            for node_id in self._command_node_ids:
                try:
                    clear_injected_commands(node_id)
                    clear_pose_velocity_states(node_id)
                    release_command_node(node_id)
                except Exception as error:
                    errors.append(error)
        if self._executor is not None:
            try:
                self._executor.dispose()
            except Exception as error:
                errors.append(error)
        for entry in self._groups:
            try:
                entry["executor"].dispose()
            except Exception as error:
                errors.append(error)
        self._groups = []
        try:
            from ._observations import dispose_camera_renderers

            dispose_camera_renderers()
        except Exception as error:
            errors.append(error)
        try:
            self._loop.close()
        except Exception as error:
            errors.append(error)
        if len(errors) == 1:
            raise errors[0]
        if errors:
            raise RuntimeError(
                "[botlab] local runtime cleanup failed: "
                + "; ".join(str(error) for error in errors)
            )

    # -- registration surface (botlab_host delegates here) --------------------

    def registerComputation(self, name, compute, reset):
        if name in self._computations:
            raise ValueError(f"[botlab] duplicate computation {name!r}")
        self._computations[name] = (compute, reset)

    def emitScene(self, event):
        if not self._in_plan_step or not isinstance(event, dict):
            raise RuntimeError("[botlab] scene events require a controller step and an event object")
        self.scene_events.append(deepcopy(event))

    def registerPolicyController(self, plan, modifier=None):
        registry = self._registry
        if registry is None:
            from ._processors import build_registry

            registry = build_registry()

        self._machines.clear()
        controllers = plan.get("controllers") if isinstance(plan, dict) else None
        self._metric_bindings = []
        if controllers is not None:
            if modifier is not None and (
                not isinstance(modifier, (tuple, list)) or len(modifier) != len(controllers)
            ):
                raise ValueError("a controller group requires one modifier slot per controller")
            if any(node.get("data", {}).get("resetOnChange") is not None
                   for entry in controllers for node in entry.get("nodes", [])):
                raise ValueError("reset_on_change requires a single controller")
            if any("endAfterSteps" in node.get("data", {})
                   for entry in controllers for node in entry.get("nodes", [])):
                raise ValueError("end_after_steps requires a single controller")
            self._register_controller_group(controllers, registry, modifier)
            return

        executor, nodes = self._compile_sub_plan(registry, plan, motion_assets={})
        self._executor = executor
        self._plan_nodes = nodes
        self._plan_output = plan.get("output") or {}
        self._plan_robot_id = plan.get("robot")
        self._modifier = modifier
        if self._plan_output.get("pdNodeId"):
            self._layouts = {self._plan_robot_id: self._physics.robot_layout(self._plan_robot_id)}
        reset_specs = [node.get("data", {}).get("resetOnChange") for node in nodes
                       if node.get("data", {}).get("resetOnChange") is not None]
        if reset_specs:
            if modifier is not None or len(reset_specs) != 1:
                raise ValueError("reset_on_change requires one reset rule and no Python modifier")
            modifier = self._motion_reset_modifier(reset_specs[0])
        end_specs = [node["data"]["endAfterSteps"] for node in nodes
                     if "endAfterSteps" in node.get("data", {})]
        self._run_step_limit = None
        if end_specs:
            import botlab_host

            from ..sdk._run_end import parse_end_after_steps

            if self._modifier is not None or len(end_specs) != 1:
                raise ValueError("end_after_steps requires one rule and no Python modifier")
            self._run_step_limit = parse_end_after_steps(
                end_specs[0], botlab_host.project_state().manifest()["parameters"],
            )
        if modifier is not None:
            self._attach_action_hook(modifier, executor, nodes)
        self._declare_scans([("", self._plan_robot_id, nodes)])
        self._publish_command_nodes()

    def _declare_scans(self, plans):
        # Use the same namespace as the observation binding, including in groups.
        holds = any(node["type"] in ("obs-ray-scan", "obs-sensor-samples")
                    for _, _, nodes in plans for node in nodes)
        if holds or self._has_scans:
            self._physics.declare_scans(plans, self.decimation)
            self._has_scans = holds

    @staticmethod
    def _metric_node_ids(metrics):
        """Validate the ``metrics=`` wiring and name the nodes it reads, so
        compile keeps them in the plan."""
        node_ids = []
        for name, spec in (metrics or {}).items():
            if not isinstance(spec, dict) or set(spec) != {"nodeId", "outputSlot"}:
                raise ValueError(
                    f'[botlab] PolicyController metric "{name}" only accepts nodeId and outputSlot'
                )
            node_ids.append(spec["nodeId"])
        return node_ids

    def _bind_plan_metrics(self, executor, metrics):
        """Controller ``metrics=`` signals: scalar node outputs published every
        step, the same contract as the browser's policy controller."""
        for name, spec in (metrics or {}).items():
            label = f'PolicyController metric "{name}"'
            processor = executor.get_processor(spec["nodeId"])
            slot = spec["outputSlot"]
            buffers = processor.output_buffers if processor is not None else None
            if (buffers is None or not isinstance(slot, int) or isinstance(slot, bool)
                    or slot < 0 or slot >= len(buffers) or len(buffers[slot]) != 1):
                raise ValueError(f"[botlab] {label} must reference a scalar output")
            if any(binding[0] == name for binding in self._metric_bindings):
                raise ValueError(
                    f'[botlab] Multiple controllers publish metric "{name}"; '
                    "use distinct project metric names"
                )
            self._metric_bindings.append((name, processor, slot))

    def _publish_plan_metrics(self):
        if not self._metric_bindings:
            return
        self.updateMetrics({
            name: float(processor.output_buffers[slot][0])
            for name, processor, slot in self._metric_bindings
        })

    @contextmanager
    def available_metrics(self, unavailable):
        """Restrict one controller's telemetry to signals its input source can supply."""
        if not self._metric_bindings or self._executor is None:
            yield self.observation_bindings()
            return
        metrics, machines = self._metric_bindings, self._machines
        with self._executor.available_metrics(unavailable, (m[1] for m in metrics)) as needed:
            try:
                self._metric_bindings = [m for m in metrics if id(m[1]) in needed]
                self._machines = {k: v for k, v in machines.items() if id(v) in needed}
                yield self.observation_bindings()
            finally:
                self._metric_bindings, self._machines = metrics, machines

    def compiled_plans(self):
        """Controller order is the order passed to Simulation.run."""
        if self._groups:
            return self._groups
        if self._executor is None:
            return ()
        return ({"robot_id": None, "executor": self._executor,
                 "nodes": self._plan_nodes, "output": self._plan_output},)

    @property
    def has_custom_controller(self):
        return self._step_callback is not None

    @property
    def has_controller_group(self):
        return bool(self._groups)

    def controller_fields(self):
        """Additional raw state needed alongside bound observation nodes."""
        if self.has_custom_controller:
            return {"ctrl", "actuator_force"}
        if any(plan["output"].get("kind") == "raw" for plan in self._groups):
            return {"ctrl"}
        return set()

    def observation_bindings(self):
        if self.has_custom_controller:
            return self._custom_bindings
        return [binding for plan in self.compiled_plans()
                for binding in plan["executor"].observation_bindings]

    def command_plans(self):
        """Registered input bindings for the browser's keys, touch controls and HUD."""

        def command_nodes(owner, nodes):
            return [
                {"id": scoped_node_id(owner, node["id"]), "type": node["type"],
                 "data": deepcopy(node.get("data") or {})}
                for node in nodes
                if node.get("type") == "obs-commands"
            ]

        return [{"owner": p["robot_id"], "nodes": command_nodes(p["robot_id"], p["nodes"])}
                for p in self.compiled_plans()]

    def _publish_command_nodes(self):
        plans = self.command_plans()
        self._command_node_ids = tuple(node["id"] for plan in plans for node in plan["nodes"])
        if self._display is not None and plans:
            self._display.publish_intro({"type": "commandNodes", "plans": plans})

    def command_readback(self):
        from ._command_input import command_readback

        return command_readback(self._command_node_ids)

    def _publish_readback(self):
        """The command vector the policies just saw, by parameter name, when it
        changed (the page's ``reportCommand``). No command node, no frame. An
        intro frame: the values only change with input, so a page attached
        while the robot idles would otherwise never learn them."""
        if self._display is None:
            return
        values = self.command_readback()
        if values != self._published_readback:
            self._published_readback = values
            if values:
                self._display.publish_intro({"type": "readback", "values": values})

    def _publish_claimed_keys(self):
        """Keys Python controllers asked ``key_pressed`` about: the page claims
        them (preventDefault) and forwards them; published when the set grows."""
        if self._display is None:
            return
        codes = sorted(self._queried_keys)
        if codes and codes != self._published_claimed:
            self._published_claimed = codes
            self._display.publish_intro({"type": "claimedKeys", "codes": codes})

    def _compile_sub_plan(self, registry, sub_plan, *, motion_assets, group_ids=None):
        from ._executor import PlanExecutor

        executor = PlanExecutor(registry)
        nodes = self._resolve_plan_references(sub_plan["nodes"])
        edges = self._resolve_plan_references(sub_plan["edges"])
        owner = sub_plan.get("robot")
        # The resolved nodes are detached. Keep the caller's SDK plan immutable.
        declare_sensor_samples_width(
            [{"nodes": nodes}],
            lambda: physics_steps_per_control_tick(self._control_hz, self._physics_hz),
        )
        nodes = _with_imu_sensors(nodes, owner)
        nodes = self._inject_motion_data(nodes, motion_assets)
        self._resolve_model_paths(nodes)
        metrics = sub_plan.get("metrics")
        executor.compile(nodes, edges, observed_node_ids=self._metric_node_ids(metrics))
        try:
            for binding in executor.observation_bindings:
                # The command reader caches a live NumPy vector on its binding.
                # Keep the plan declaration serializable for resets and replays.
                if binding["type"] == "obs-commands":
                    binding["data"] = dict(binding["data"])
                target = _observation_robot_reference(binding["data"]) or owner
                if target != owner:
                    if group_ids is None or target not in group_ids:
                        raise RuntimeError(
                            f'[SimulationEngine] observation node "{binding["nodeId"]}" '
                            f'references robot "{target}", which has no scene offsets'
                        )
                    if binding["type"] == "obs-actions":
                        raise RuntimeError("[botlab] obs-actions may only read its own robot's last action")
                if group_ids is not None:
                    scope = self._physics.robot_scope(target)
                    binding["owner"] = owner
                    binding["nodeId"] = scoped_node_id(owner, binding["nodeId"])
                    binding["data"] = dict(binding["data"], robot=target)
                    binding["qposOffset"] = scope["qpos_start"]
                    binding["qvelOffset"] = scope["qvel_start"]
                    binding["namePrefix"] = scope["name_prefix"]
            for node in nodes:
                processor = executor.get_processor(node["id"])
                if processor is None:
                    continue
                if node["type"] == "model-onnx":
                    processor.on_inference = self._record_inference
                elif node["type"] == "proc-state-machine":
                    node_id = scoped_node_id(owner if group_ids is not None else None, node["id"])
                    self._machines[node_id] = processor
                if node["type"] != "proc-python":
                    continue
                name = node["data"]["computation"]
                if name not in self._computations:
                    raise ValueError(f"[botlab] unregistered computation {name!r}")
                processor.bind(self._call_maybe_async, *self._computations[name])
            self._bind_plan_metrics(executor, metrics)
        except Exception:
            executor.dispose()
            raise
        return executor, nodes

    def _register_controller_group(self, controllers, registry, modifiers):
        """Native controller group: one compiled plan per declared robot.

        Mirrors the browser bridge (botlabBridge.ts): each sub-plan is
        compiled independently and drives its own robot scope; observation
        bindings get the robot's composed-model scope so reads and writes
        land in the right slices.
        """
        import botlab_host

        if not isinstance(controllers, list) or not controllers:
            raise RuntimeError(
                "[botlab] PolicyController group plan.controllers must be a non-empty list"
            )
        declared = [
            item["id"] for item in botlab_host.project_state().manifest()["resources"]
            if item["kind"] == "robot"
        ]
        plan_robot_ids = []
        for index, sub_plan in enumerate(controllers):
            robot_id = sub_plan.get("robot") if isinstance(sub_plan, dict) else None
            if not isinstance(robot_id, str) or not robot_id:
                raise RuntimeError(
                    f"[botlab] group controller {index} is missing its robot id"
                )
            plan_robot_ids.append(robot_id)
        if len(plan_robot_ids) != len(set(plan_robot_ids)):
            raise RuntimeError(
                "[botlab] Simulation.run controllers must target distinct robots"
            )
        missing = [robot_id for robot_id in declared if robot_id not in plan_robot_ids]
        unknown = [robot_id for robot_id in plan_robot_ids if robot_id not in declared]
        if missing or unknown:
            details = []
            if missing:
                details.append("missing: " + ", ".join(missing))
            if unknown:
                details.append("unknown: " + ", ".join(unknown))
            raise RuntimeError(
                "[botlab] PolicyController plans must cover every declared robot "
                f"exactly once ({'; '.join(details)})"
            )

        groups = []
        motion_assets = {}
        try:
            for sub_plan, robot_id in zip(controllers, plan_robot_ids, strict=True):
                executor, nodes = self._compile_sub_plan(
                    registry, sub_plan, motion_assets=motion_assets, group_ids=declared,
                )
                groups.append({
                    "robot_id": robot_id,
                    "executor": executor,
                    "nodes": nodes,
                    "output": sub_plan.get("output") or {},
                })
            self._declare_scans([
                (scoped_node_id(entry["robot_id"], ""), entry["robot_id"], entry["nodes"])
                for entry in groups
            ])
        except Exception:
            for entry in groups:
                entry["executor"].dispose()
            raise
        self._groups = groups
        self._layouts = {rid: self._physics.robot_layout(rid) for rid in plan_robot_ids}
        self._ctrl_size = len(self._physics.data.ctrl)
        if modifiers is not None:
            for entry, modify in zip(groups, modifiers, strict=True):
                if modify is not None:
                    self._attach_action_hook(modify, entry["executor"], entry["nodes"])
        self._publish_command_nodes()

    def _inject_motion_data(self, nodes, motion_assets):
        """Load each clip once for this registration, including all robot scopes.

        Only the immutable channels are shared. Each processor still owns its
        playback position, sampling indices and output buffers.
        """
        motion_types = ("proc-motion-reference", "proc-motion-sample")
        injected = []
        for node in nodes:
            data = node.get("data") or {}
            if (
                node.get("type") in motion_types
                and "motionData" not in data
                and "motion_data" not in data
            ):
                source = data.get("motionSource") or data.get("motionPath")
                if source:
                    key = str(source)
                    if key not in motion_assets:
                        import numpy as np

                        clip = self._physics.load_motion(key)
                        for name, values in clip.items():
                            if isinstance(values, np.ndarray):
                                values.setflags(write=False)
                            elif isinstance(values, list):
                                clip[name] = tuple(values)
                        motion_assets[key] = MappingProxyType(clip)
                    injected.append(dict(node, data=dict(data, motionData=motion_assets[key])))
                    continue
            injected.append(node)
        return injected

    def _resolve_plan_references(self, value):
        """Mirror mujocoPolicyController.resolvePlanValue: swap ``$botlab``
        plan references for resource config values at registration time."""
        import botlab_host

        if isinstance(value, list):
            return [self._resolve_plan_references(item) for item in value]
        if not isinstance(value, dict):
            return value

        reference_kind = value.get("$botlab")
        if reference_kind == "resource-config":
            resource_id = value["resource"]
            field = value["field"]
            config = botlab_host.project_state().resource(resource_id)["config"]
            if field not in config:
                raise RuntimeError(
                    f'[botlab] Resource "{resource_id}" has no config field "{field}"'
                )
            return config[field]
        if reference_kind == "optional-resource-config":
            resource_id = value["resource"]
            config = botlab_host.project_state().resource(resource_id)["config"]
            return config.get(value["field"])
        if reference_kind == "default-joint-positions":
            return botlab_host.defaultJointPositions(value["resource"])
        if reference_kind is not None:
            raise RuntimeError(
                f"[botlab] plan has unknown BotLab reference \"{reference_kind}\""
            )
        return {key: self._resolve_plan_references(item) for key, item in value.items()}

    def _resolve_model_paths(self, nodes):
        """ONNX sources resolve through the runner's path resolver (shared
        assets root) before the model pool loads them."""
        if self._path_resolver is None:
            return
        import botlab_host

        for node in nodes:
            if node.get("type") != "model-onnx":
                continue
            data = node.get("data") or {}
            path = data.get("modelPath") or data.get("model_path")
            if isinstance(path, str) and os.path.isabs(path):
                continue
            resource_id = data.get("resourceId") or data.get("resource_id") or node.get("id")
            try:
                source = botlab_host.resourceSource(resource_id)
            except Exception:
                source = path if isinstance(path, str) else None
            if isinstance(source, str) and source:
                enriched = dict(data)
                enriched["modelPath"] = self._path_resolver(source)
                node["data"] = enriched

    def _motion_reset_modifier(self, spec):
        import botlab_host

        manifest = botlab_host.project_state().manifest()
        parameter = spec.get("parameter")
        options = manifest["parameters"].get(parameter, {}).get("options")
        mappings = spec.get("motions")
        resources = {entry["id"]: entry["kind"] for entry in manifest["resources"]}
        if not options or not isinstance(mappings, list) or len(mappings) != len(options):
            raise ValueError("reset_on_change must map every option value to a Motion")
        motion_ids = {}
        for entry in mappings:
            value, motion_id = entry.get("value"), entry.get("motionId")
            if value not in {option["value"] for option in options} or value in motion_ids or resources.get(motion_id) != "motion":
                raise ValueError("reset_on_change must map every option value to a Motion")
            motion_ids[value] = motion_id
        if spec.get("robotId") != self._plan_robot_id:
            raise ValueError("reset_on_change must reset its controller's robot")
        active, active_revision = None, -1

        def modify(action, frame):
            nonlocal active, active_revision
            selected = botlab_host.parameter(parameter)
            if selected not in motion_ids:
                raise ValueError("reset_on_change received an unknown option value")
            if selected != active or active_revision != self._run_revision:
                active, active_revision = selected, self._run_revision
                self.requestReset("Parameter changed", {
                    "motionId": motion_ids[selected], "robotId": spec["robotId"],
                    "frame": 0, "rootBody": 0,
                })
            return action

        return modify

    def _attach_action_hook(self, modifier, executor, nodes):
        hook_nodes = [node for node in nodes if node["type"] == "proc-action-hook"]
        if not hook_nodes:
            raise RuntimeError(
                "plan carries a Signal.action(modify=...) but has no proc-action-hook node"
            )
        for node in hook_nodes:
            processor = executor.get_processor(node["id"])
            if processor is None:
                raise RuntimeError(f"action hook node {node['id']} was not compiled")
            # ActionHookProcessor calls run(action) with one argument; the SDK
            # modifier signature is modify(action, frame) and may be async, so
            # close over the frame the loop publishes before each step and
            # drive awaitables on the session loop.
            def run(action, _modifier=modifier):
                result = _modifier(list(action), self._current_frame)
                if inspect.isawaitable(result):
                    return self._loop.run_until_complete(result)
                return result

            processor.run = run

    def registerSubstepObserver(self, callback):
        if self._substep_observer is not None:
            raise RuntimeError("[botlab] on_substep accepts exactly one observer")
        def drive(frame):
            result = callback(frame)
            if inspect.isawaitable(result):
                return self._loop.run_until_complete(result)
            return result
        self._substep_observer = drive

    def registerReset(self, callback):
        self._reset_callback = callback

    def registerObservations(self, robot_id, bindings):
        from ..sdk._robot import _RESERVED_OBSERVATIONS

        if self._closed or self._step_callback is not None or self._executor is not None or self._groups:
            raise RuntimeError("bind_observations must be called in create_controller before Simulation.run")
        fields = self._observation_bindings.setdefault(robot_id, {})
        if not isinstance(bindings, dict) or not bindings:
            raise ValueError("bind_observations requires named signals")
        for name, signal in bindings.items():
            if (not isinstance(name, str) or not name or name.strip() != name
                    or name in _RESERVED_OBSERVATIONS or name in fields):
                raise ValueError(f"invalid or duplicate observation {name!r} for {robot_id}")
            if (not isinstance(signal, dict) or signal.get("type") != "obs-mujoco-query"
                    or not isinstance(signal.get("data"), dict)):
                raise ValueError(f"observation {name!r} requires a direct MuJoCo query Signal")
        fields.update(deepcopy(bindings))

    def registerStep(self, callback, robot_ids=None):
        import botlab_host

        declared = [
            item["id"] for item in botlab_host.project_state().manifest()["resources"]
            if item["kind"] == "robot"
        ]
        ids = declared if robot_ids is None and len(declared) == 1 else list(robot_ids or [])
        if not ids:
            raise RuntimeError(
                "[botlab] Custom controller robot IDs must be a non-empty list"
            )
        if len(ids) != len(set(ids)):
            raise RuntimeError(
                "[botlab] Simulation.run controllers must target distinct robots"
            )
        missing = [robot_id for robot_id in declared if robot_id not in ids]
        unknown = (
            [robot_id for robot_id in ids if robot_id not in declared]
            if declared else []
        )
        if missing or unknown:
            details = []
            if missing:
                details.append("missing: " + ", ".join(missing))
            if unknown:
                details.append("unknown: " + ", ".join(unknown))
            raise RuntimeError(
                "[botlab] Custom controllers must cover every declared robot exactly "
                f"once ({'; '.join(details)})"
            )
        if unbound := self._observation_bindings.keys() - set(ids):
            raise RuntimeError(f"observations for unknown robots: {sorted(unbound)}")
        self._step_callback = callback
        self._step_robot_ids = ids
        self._layouts = {rid: self._physics.robot_layout(rid) for rid in ids}
        self._bind_custom_observations(botlab_host.project_state().manifest()["resources"])

    def _bind_custom_observations(self, resources):
        """Callback queries and cameras use exactly the same slots as policy nodes."""
        from ._observations import ObservationProcessor

        def bind(node_id, kind, data, **scope):
            processor = ObservationProcessor()
            processor.init(dict(data, nodeType=kind, nodeId=node_id))
            binding = dict(type=kind, nodeId=node_id, data=data, processor=processor, **scope)
            self._custom_bindings.append(binding)
            return binding

        for rid, fields in self._observation_bindings.items():
            layout = self._layouts[rid]
            for name, signal in fields.items():
                bind(scoped_node_id(rid, "field:" + name), signal["type"], signal["data"],
                     owner=rid, field=name, namePrefix=layout["name_prefix"],
                     qposOffset=layout["qpos_start"], qvelOffset=layout["qvel_start"])
        for item in resources:
            if item["kind"] == "sensor":
                sensor_id = item["id"]
                self._sensor_bindings[sensor_id] = bind(
                    "sensor:" + sensor_id, "obs-camera",
                    dict(item.get("config") or {}, resourceId=sensor_id, maxAgeSteps=0),
                )

    # -- runtime host surface (custom controllers) ------------------------------

    def observe(self, robot_id):
        if not self._custom_step_active or robot_id not in self._step_observations:
            raise RuntimeError(f"Robot.observe() requires an active Controller.step for {robot_id}")
        return {name: values.copy() for name, values in self._step_observations[robot_id].items()}

    def observeSensor(self, sensor_id, channel=None):
        if not self._custom_step_active:
            return self._physics.sensor_observation(sensor_id, channel)
        from ._physics_ctrl import sensor_snapshot

        binding = self._sensor_bindings[sensor_id]
        return sensor_snapshot(binding["data"], binding["processor"].output_buffers,
                               self._current_frame.index + 1)

    def publishRgbPreview(self, sensor_id, data, height=None, width=None):
        """Validate like the browser host, keep the latest frame in memory.

        Same rules as the browser: inside Controller.step, camera has RGB, the
        pixel count (and a declared height/width) matches the camera, every value
        is finite and in [0, 1]. A rejected call leaves the previous frame.
        """
        import numpy as np

        if not self._custom_step_active:
            raise RuntimeError("[botlab] preview_rgb() is only valid inside Controller.step")
        shape = self._physics.sensor_rgb_shape(sensor_id)
        if shape is None:
            raise ValueError(f'[botlab] Sensor "{sensor_id}" has no RGB channel to preview')
        if data is None:
            self._rgb_previews.pop(str(sensor_id), None)
            return
        if (height is not None or width is not None) and (height, width) != shape[:2]:
            raise ValueError(
                f"[botlab] RGB preview array shape ({height}, {width}, 3) must equal the "
                f'camera RGB shape {shape} for "{sensor_id}"'
            )
        pixels = np.asarray(data, dtype=np.float32).ravel()
        expected = shape[0] * shape[1] * 3
        if pixels.size != expected:
            raise ValueError(
                f'[botlab] RGB preview for "{sensor_id}" must contain {expected} '
                f"finite numbers (height * width * 3), got {pixels.size}"
            )
        if not np.isfinite(pixels).all():
            raise ValueError(f'[botlab] RGB preview for "{sensor_id}" must contain finite numbers')
        if pixels.min() < 0.0 or pixels.max() > 1.0:
            raise ValueError("[botlab] RGB preview values must be in [0, 1]")
        self._rgb_previews[str(sensor_id)] = pixels.reshape(shape).copy()

    def latest_rgb_preview(self, sensor_id):
        """The last accepted preview as a float32 (H, W, 3) array, or None."""
        frame = self._rgb_previews.get(str(sensor_id))
        return None if frame is None else frame.copy()

    def readMujoco(self, robot_id, query, target=None, start=None, length=None):
        return self._physics.read_mujoco(
            robot_id, query, target, start, length, sample=self._step_data,
        )

    def applyAction(self, robot_id, action):
        if self._custom_step_active:
            if robot_id not in self._step_robot_ids:
                raise RuntimeError(
                    f'[botlab] No custom controller is registered for robot "{robot_id}"'
                )
            if robot_id in self._custom_step_actions:
                raise RuntimeError(
                    f'[botlab] Controller.step must produce exactly one action for robot "{robot_id}"'
                )
            from ._physics_ctrl import controller_action

            self._custom_step_actions[robot_id] = controller_action(robot_id, self._layouts[robot_id], action)
            return
        self._physics.apply_action(robot_id, action)

    async def predictModel(self, resource_id, inputs):
        if self._models is None:
            raise RuntimeError(
                f"predictModel({resource_id}) needs a model runtime; "
                "the local session was started without one"
            )
        start = time.perf_counter_ns()
        result = await self._models.predict(resource_id, inputs)
        self._record_inference(time.perf_counter_ns() - start)
        return result

    def _record_inference(self, elapsed_ns):
        self._calls += 1
        self._inference_ms = elapsed_ns / 1_000_000

    def loadMotion(self, motion_id):
        return self._physics.load_motion(motion_id)

    def updateHeightfield(self, terrain_id, heights):
        return self._physics.update_heightfield(terrain_id, heights)

    def writeResult(self, path, content):
        if self._closed or not (self._custom_step_active or self._in_plan_step):
            raise RuntimeError("[botlab] write_result requires an active control step")
        if self._project_directory is None:
            raise RuntimeError("[botlab] write_result requires the session's project directory")
        from ._results import write_result_file

        write_result_file(self._project_directory, path, content)

    def updateMetrics(self, metrics):
        self._metrics = dict(metrics)
        if self._recorder is not None:
            frame = self._current_frame
            self._recorder.record_metrics(frame.time if frame else 0.0, metrics)
        if self._display is not None:
            self._display.update_metrics(metrics)

    def updateDiagnostics(self, diagnostics):
        if self._display is not None:
            self._display.update_diagnostics(diagnostics)

    def updateOverlay(self, overlay):
        # Presentation-only channels: validate the payload so a bad update
        # still fails hard, then hand it to a display adapter that supports
        # scene overlays. The bundled local display does not (yet), so a
        # headless or native run simply drops the value.
        if not isinstance(overlay, Mapping):
            raise TypeError("overlay.update() expects a mapping of {id: item}")
        if self._display is not None:
            update = getattr(self._display, "update_overlay", None)
            if update is not None:
                update(overlay)

    def updateControlsHud(self, items):
        if not isinstance(items, list):
            raise TypeError("controls_hud.update() expects a list of items")
        if self._display is not None:
            update = getattr(self._display, "update_controls_hud", None)
            if update is not None:
                update(items)

    def applyExternalForce(self, robot_id, body, force):
        del robot_id, body, force
        raise RuntimeError(
            "[botlab] Robot.apply_force() is not supported by the local runtime; "
            "external force assists are only applied by the browser simulation."
        )

    def requestReset(self, reason, spec=None):
        if self._in_plan_step:
            self._pending_plan_reset = (reason, spec)
            return None
        result = self._physics.request_reset(reason, spec)
        if self._recorder is not None:
            frame = self._current_frame
            self._recorder.record_reset(frame.time if frame else 0.0, reason)
        return result

    def set_recorder(self, recorder):
        self._recorder = recorder

    # -- interactive display (browser presentation mode) -------------------------

    def key_pressed(self, code):
        from ._command_input import normalize_command_key_code, pressed_keys

        raw = "" if code is None else str(code).strip()
        if not raw:
            raise RuntimeError("[botlab] key_pressed requires a key code")
        normalized = normalize_command_key_code(raw, "key_pressed code")
        # Queried keys are claimed on the page (preventDefault + forwarded);
        # the set is published to it on change, like the browser's
        # addPythonQueriedCommandKeyCode.
        self._queried_keys.add(normalized)
        return normalized in pressed_keys()

    def gamepad_pressed(self, slot, button):
        """``Robot.gamepad_pressed``: the Nth connected pad (ascending index)."""
        from ._command_input import _pad_button_pressed, resolve_gamepad_slot

        pad = resolve_gamepad_slot(slot)
        if pad is None:
            return False
        return _pad_button_pressed(pad["buttons"], button)

    def gamepad_axis(self, slot, axis):
        """``Robot.gamepad_axis``: raw axis of the Nth connected pad, clamped;
        a pad that is there but has no such axis is a hard failure."""
        from ._command_input import resolve_gamepad_slot

        pad = resolve_gamepad_slot(slot)
        if pad is None:
            return 0.0
        if axis >= len(pad["axes"]):
            raise RuntimeError(
                f"[botlab] gamepad_axis axis {axis} is unreadable on gamepad slot {slot}"
            )
        return max(-1.0, min(1.0, float(pad["axes"][axis])))

    def _interactive_display(self, max_control_steps):
        """The browser is the clock's audience only for open-ended runs.

        A step cap (``BOTLAB_STEPS``, tests, ``--report`` batches) marks a batch
        run: it steps through as fast as it can and the display is a plain
        stream sink, exactly like before the browser could talk back.
        """
        return max_control_steps is None and self._display is not None

    def _apply_display_commands(self, commands):
        display = self._display
        for command in commands:
            try:
                self._apply_display_command(command)
            except Exception as error:
                display.reply(command["id"], False, error)
            else:
                display.reply(command["id"], True)

    def _apply_display_command(self, command):
        from . import _command_input

        kind = command["type"]
        if kind == "parameter":
            import botlab_host

            botlab_host.project_state().set_parameter(command["name"], command["value"])
        elif kind == "reset":
            self._pending_user_reset = True
            self._pending_reset_placement = command["placement"]
        elif kind == "play":
            if command["playing"] and self.completed:
                # The browser replays a completed run from the initial state.
                self._paused = False
                self._pending_user_reset = True
                self._pending_reset_placement = "initial"
            elif self._paused == command["playing"]:
                self._paused = not command["playing"]
        elif kind == "keys":
            _command_input.set_pressed_keys(command["pressed"])
        elif kind == "gamepad":
            _command_input.set_gamepads(command["pads"])
        elif kind == "touch":
            _command_input.set_touch(command["active"], command["pressed"])
        elif kind == "drag":
            self._physics.set_drag(command["bodyID"], command["force"], command["point"])
        elif kind == "place":
            self._physics.place_body(command["bodyID"], command["offset"])
            # The page measures its next offset from the pose it sees, and
            # the clock is held: show the moved body now, no step will.
            frame = self._current_frame
            if self._display is not None:
                self._display.broadcast(
                    frame.time if frame is not None else 0.0,
                    self._physics.qpos(),
                    self._physics.qvel(),
                )
        else:
            raise RuntimeError(f"[botlab] unsupported display command: {kind!r}")

    def _hold_display_clock(self, pacer):
        """Block while paused, completed or no browser is attached; returns the
        placement of a requested reset (``"initial"`` / ``"nearby"``), else None.

        Commands keep draining during the hold so resume, reset and parameter
        edits land without waiting for a step. Every change of the running
        state is published here, so the browser's play/pause mirror never
        drifts from the clock's.
        """
        display = self._display
        held = False
        while True:
            self._apply_display_commands(display.poll_commands())
            if self._pending_user_reset:
                self._pending_user_reset = False
                placement, self._pending_reset_placement = self._pending_reset_placement, "initial"
                return placement
            running = display.client_count > 0 and not self._paused and not self.completed
            if running != self._display_running:
                self._display_running = running
                self._publish_state()
            if running:
                if held and self._has_scans:
                    self._physics.resume_scans()
                return None
            if not held:
                held = True
                pacer.reset()
                self._publish_stats()
            time.sleep(_DISPLAY_POLL_SECONDS)

    def _publish_state(self):
        frame = self._current_frame
        self._display.send_json({
            "type": "state",
            "playing": self._display_running,
            "step": frame.index if frame is not None else 0,
            "time": frame.time if frame is not None else 0.0,
        })

    def _publish_stats(self):
        """Wall-clock rate report, at most once per second."""
        now = time.monotonic()
        frame = self._current_frame
        step = frame.index if frame is not None else 0
        sim_time = frame.time if frame is not None else 0.0
        if self._stats_mark is not None:
            elapsed = now - self._stats_mark[0]
            if elapsed < _STATS_INTERVAL_SECONDS:
                return
            fps = (step - self._stats_mark[1]) / elapsed
            real_time = (sim_time - self._stats_mark[2]) / elapsed
        else:
            fps = 0.0
            real_time = 0.0
        self._stats_mark = (now, step, sim_time)
        self._display.send_json({
            "type": "stats", "step": step, "fps": fps, "realTimeFactor": real_time,
        })

    def _broadcast_reset_pose(self):
        """Show the reset state immediately, even while the clock is held."""
        self._current_frame = Frame(1.0 / self._control_hz, 0.0, 0)
        self._broadcast_display(self._current_frame)
        self._publish_state()

    # -- control loop -------------------------------------------------------------

    def run(self, max_control_steps=None):
        if self.compiled_plans() or self.has_custom_controller:
            return self._run_controller(max_control_steps)
        raise RuntimeError(
            "local runtime has no controller; call Simulation.run() before running"
        )

    @property
    def decimation(self):
        if self._control_hz <= 0 or self._physics_hz <= 0:
            raise RuntimeError("control_hz and physics_hz must be positive")
        if self._physics_hz % self._control_hz != 0:
            raise RuntimeError(
                f"physics_hz {self._physics_hz} must be a multiple of control_hz {self._control_hz}"
            )
        return self._physics_hz // self._control_hz

    @staticmethod
    def _policy_action(plan):
        import numpy as np

        node_id = plan["output"].get("policyActionNodeId")
        processor = plan["executor"].get_processor(node_id) if node_id else None
        buffer = processor.output_buffers[0] if processor else None
        if buffer is None:
            raise RuntimeError(
                "[botlab] PolicyController policy action output is unavailable"
            )
        return np.array(buffer, dtype=np.float32)

    def _group_control_payload(self, data):
        """Read each robot's plan output and compose one physics payload.

        Mirrors composePythonRobotActions (src/domain/python/pythonScopedActions.ts):
        the scope math and overlap checks live in MujocoPhysics.compose_payloads.
        """
        import numpy as np

        from ._physics_ctrl import compose_scoped_actions

        actions = {}
        for entry in self._groups:
            robot_id = entry["robot_id"]
            layout = self._layouts[robot_id]
            dimension = layout["dimension"]
            output = entry["output"]
            executor = entry["executor"]
            if output.get("kind") == "raw":
                node_id = output.get("controlNodeId")
                processor = executor.get_processor(node_id) if node_id else None
                slot = int(output.get("controlOutputSlot") or 0)
                buffer = (
                    processor.output_buffers[slot]
                    if processor and len(processor.output_buffers) > slot
                    else None
                )
                if buffer is None:
                    raise RuntimeError(
                        "[botlab] PolicyController raw control output is unavailable "
                        f'for robot "{robot_id}"'
                    )
                values = np.asarray(buffer, dtype=np.float64).ravel()
                if values.shape[0] != dimension:
                    raise RuntimeError(
                        f"[botlab] {robot_id} ctrl action must contain {dimension} values"
                    )
                actions[robot_id] = ("ctrl", values)
            else:
                node_id = output.get("pdNodeId")
                processor = executor.get_processor(node_id) if node_id else None
                view = processor.get_substep_pd() if processor is not None else None
                if view is None:
                    raise RuntimeError(
                        "[botlab] PolicyController PD output is unavailable "
                        f'for robot "{robot_id}"'
                    )
                actions[robot_id] = ("pd", view)
        # Static preflight has no state. During a step preserve every ctrl slot
        # owned by the scene, including the ones overwritten by substep PD.
        current = data.ctrl if data is not None and self.controller_fields() else np.zeros(self._ctrl_size)
        ctrl, substep_pd = compose_scoped_actions(self._layouts, actions, current)
        return (ctrl.tolist() if ctrl is not None else None), substep_pd

    def _control_payload(self, data=None):
        if self.has_custom_controller:
            # A Python callback chooses the action type for each frame.
            return None, None
        if self._groups:
            return self._group_control_payload(data)
        output = self._plan_output
        if output.get("kind") == "raw":
            node_id = output.get("controlNodeId")
            processor = self._executor.get_processor(node_id) if node_id else None
            slot = int(output.get("controlOutputSlot") or 0)
            buffer = (
                processor.output_buffers[slot] if processor and len(processor.output_buffers) > slot else None
            )
            if buffer is None:
                raise RuntimeError(
                    "[botlab] PolicyController raw control output is unavailable"
                )
            return buffer, None
        node_id = output.get("pdNodeId")
        processor = self._executor.get_processor(node_id) if node_id else None
        view = processor.get_substep_pd() if processor is not None else None
        if view is None:
            raise RuntimeError("[botlab] PolicyController PD output is unavailable")
        # The PD processor emits robot-local indices, just like a controller
        # group. Resolve all three absolute index arrays before worker stepping.
        from ._physics_ctrl import single_pd_payload

        robot_id = self._plan_robot_id
        return None, single_pd_payload(robot_id, self._layouts[robot_id], view, self._pd_index_cache)

    def _fill_parameters(self, name):
        import botlab_host

        return botlab_host.parameter(name)

    def _run_controller(self, max_control_steps):
        interactive = self._interactive_display(max_control_steps)
        pacer = _Pacer(self._control_hz) if interactive else None
        loop_steps = round(float(os.environ.get("BOTLAB_LOOP_SECONDS", "0")) * self._control_hz)
        loop_from_motion = loop_steps < 0
        self.reset_for_run()
        last_action = None

        step_index = 0
        while max_control_steps is None or step_index < max_control_steps:
            if interactive:
                placement = self._hold_display_clock(pacer)
                if placement is not None:
                    self.reset_for_run(placement)
                    last_action = None
                    step_index = 0
                    self._broadcast_reset_pose()
                    continue
            result = self.step_native(step_index, last_action)
            frame, last_action = result.frame, result.action
            self._broadcast_display(frame)
            step_index += 1
            if interactive:
                pacer.wait()
                self._publish_stats()
                self._publish_readback()
                self._publish_claimed_keys()
            if loop_from_motion and self._active_step_limit:
                loop_steps = self._active_step_limit
            if loop_steps > 0 and step_index >= loop_steps:
                self.reset_for_run()
                last_action = None
                step_index = 0
                print("[botlab] loop reset", flush=True)
            # A completed run (end_after_steps) keeps the browser: the hold
            # publishes the stop and waits for the browser's replay or reset.
            if self._physics.should_stop() or (self.completed and not interactive):
                break
        return step_index

    # -- shared rollout primitives -------------------------------------------
    # ``botlab-run``'s loops and ``botlab.open_headless`` call the same
    # primitives below, so a phase added here cannot silently skip the
    # headless verification path (or vice versa).

    def reset_for_run(self, placement="initial", *, reset_physics=True):
        """The reset preamble every rollout performs before its first step."""
        from ._command_input import reset_input_state
        from ._observations import clear_pose_velocity_states, reset_camera_observation_state

        reset_camera_observation_state()
        self._pending_plan_reset = None
        self.scene_events.clear()
        self._rgb_previews.clear()
        self._plan_step_offset = 0
        self._completed_steps = 0
        self.completed = False
        self._active_step_limit = None
        self._run_revision += 1
        self._calls = 0
        self._inference_ms = 0.0
        self._metrics = {}
        for binding in self._custom_bindings:
            binding["processor"].reset()
        if self._reset_callback is not None:
            self._call_maybe_async(self._reset_callback())
        clear_pose_velocity_states()
        reset_input_state()
        for plan in self.compiled_plans():
            plan["executor"].reset()
        if reset_physics:
            self._physics.reset(placement)

    def compute_control(self, inputs: ControllerInput) -> ControllerOutput:
        """Compute exactly one output, independent of where physics runs.

        The caller owns the snapshot, applies any requested reset and
        consumes the result. Parameter overrides also cover Python callbacks
        and the end condition, and cannot leak into subsequent steps.
        """
        if self._closed:
            raise RuntimeError("controller session is closed")
        if self.completed:
            raise RuntimeError("run is completed; reset before stepping again")
        if inputs.parameters is None and inputs.commands is None:
            return self._evaluate(inputs)
        import botlab_host

        from ._command_input import restore_input_snapshot, set_input_snapshot

        previous = {}
        commands = None
        try:
            if inputs.parameters:
                state = botlab_host.project_state()
                for name, value in inputs.parameters.items():
                    previous[name] = self._fill_parameters(name)
                    state.set_parameter(name, value)
            if inputs.commands is not None:
                commands = set_input_snapshot(inputs.commands)
            return self._evaluate(inputs)
        finally:
            if commands is not None:
                restore_input_snapshot(commands)
            for name, value in previous.items():
                state.set_parameter(name, value)

    def _evaluate(self, inputs):
        plans = self.compiled_plans()
        if not plans and not self.has_custom_controller:
            raise RuntimeError("run has no controller; call Simulation.run() before running")
        dt = 1.0 / self._control_hz
        last_action = inputs.last_action
        # Discard the pre-reset action and build the first output against
        # the new sample before returning control to the physics owner.
        for attempt in range(2):
            self.scene_events.clear()
            if self._active_step_limit is None and self._run_step_limit is not None:
                self._active_step_limit = self._run_step_limit(self._fill_parameters)
            index = inputs.index - self._plan_step_offset
            frame = Frame(dt, index * dt, index)
            self._current_frame = frame
            data = inputs.fill_observations(last_action, self._fill_parameters)
            self._in_plan_step = True
            try:
                if self.has_custom_controller:
                    self._compute_custom(frame, data)
                else:
                    for plan in plans:
                        plan["executor"].step(frame=frame)
            finally:
                self._in_plan_step = False
            if self._pending_plan_reset is None:
                break
            reason, spec = self._pending_plan_reset
            self._pending_plan_reset = None
            if attempt:
                raise RuntimeError("[botlab] controller requested reset again on its first reset frame")
            if inputs.reset is None:
                raise RuntimeError("[botlab] the controller requested a reset without a reset handler")
            start_time = inputs.reset(reason, spec)
            from ._command_input import reset_input_state, set_input_snapshot
            from ._observations import clear_pose_velocity_states, reset_camera_observation_state

            clear_pose_velocity_states()
            reset_camera_observation_state()
            reset_input_state()
            if inputs.commands is not None:
                set_input_snapshot(inputs.commands)
            for plan in plans:
                plan["executor"].reset()
            if self._reset_callback is not None:
                self._call_maybe_async(self._reset_callback())
            self._plan_step_offset = inputs.index - round(float(start_time or 0) / dt)
            self._completed_steps = 0
            self._active_step_limit = None
            last_action = None

        if self.has_custom_controller:
            action = ctrl = substep_pd = None
            if self._custom_step_actions:
                from ._physics_ctrl import compose_scoped_actions

                ctrl, substep_pd = compose_scoped_actions(self._layouts, self._custom_step_actions, data.ctrl)
        else:
            self._publish_plan_metrics()
            action = ({plan["robot_id"]: self._policy_action(plan) for plan in plans}
                      if self._groups else self._policy_action(plans[0]))
            ctrl, substep_pd = self._control_payload(data)
        self._completed_steps += 1
        self.completed = (self._active_step_limit is not None
                          and self._completed_steps >= self._active_step_limit)
        decisions = []
        for name, machine in self._machines.items():
            code, steps = (float(slot[0]) for slot in machine.output_buffers[:2])
            if code.is_integer() and steps.is_integer():
                decisions.append({"nodeId": name, "stateCode": int(code), "elapsedSteps": int(steps),
                                  "simTime": getattr(data, "time", frame.time)})
        return ControllerOutput(
            frame=frame, action=action, control=ctrl, substep_pd=substep_pd,
            completed=self.completed, metrics=self._metrics.copy(), decisions=decisions,
            scene_events=self.scene_events.copy(), calls=self._calls, inference_ms=self._inference_ms,
            readback=self.command_readback() if self._command_node_ids else {},
            claimed_keys=sorted(self._queried_keys),
        )

    def _compute_custom(self, frame, data):
        import numpy as np

        from ._physics_ctrl import robot_snapshot

        self._custom_step_actions.clear()
        # Freeze every robot and named field before the first callback.
        self._step_observations = {
            rid: robot_snapshot(layout, data) for rid, layout in self._layouts.items()
        }
        for binding in self._custom_bindings:
            if "field" in binding:
                values = binding["processor"].output_buffers[0]
                if len(values) != binding["data"]["dim"] or not np.isfinite(values).all():
                    raise ValueError(f"[botlab] invalid observation {binding['nodeId']!r}")
                self._step_observations[binding["owner"]][binding["field"]] = values.tolist()
        self._step_data = data
        self._custom_step_active = True
        try:
            self._call_maybe_async(self._step_callback(frame.dt, frame.time, frame.index))
        finally:
            self._step_data = None
            self._custom_step_active = False
            self._step_observations.clear()
        missing = [rid for rid in (self._step_robot_ids or []) if rid not in self._custom_step_actions]
        if missing:
            raise RuntimeError(
                "[botlab] Controller.step must produce exactly one action for: " + ", ".join(missing)
            )

    def _sample_native(self, last_action, parameters):
        for plan in self.compiled_plans():
            self._physics.fill_observations(
                plan["executor"], last_action=last_action, parameters=parameters,
            )
        if self._custom_bindings:
            self._physics.fill_bindings(self._custom_bindings, last_action, parameters)
        return getattr(self._physics, "data", None)

    def step_native(self, step_index, last_action=None) -> ControllerOutput:
        """Local owner of the physics clock. Compute first, then step exactly once."""
        result = self.compute_control(ControllerInput(
            index=step_index, last_action=last_action,
            fill_observations=self._sample_native, reset=self.requestReset,
        ))
        if result.control is None and result.substep_pd is None:
            self._physics.step_substeps(self.decimation, observer=self._substep_observer)
        else:
            self._physics.step_substeps(
                self.decimation, ctrl=result.control, substep_pd=result.substep_pd,
                observer=self._substep_observer,
            )
        self._physics.after_control_step()
        if self._recorder is not None:
            self._recorder.record_step(self._physics)
        return result

    def custom_step(self, step_index):
        return self.step_native(step_index).frame

    def _broadcast_display(self, frame):
        if self._display is not None:
            self._display.broadcast(
                frame.time,
                self._physics.qpos(),
                self._physics.qvel(),
                actuator_force=self._physics.actuator_force(),
            )
