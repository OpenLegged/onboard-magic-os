"""Keep the compiled MuJoCo model of one immutable deployment in its worker.

The worker owns the workspace and ends this scope on a change of build. Never
read a serialized model from a project or share mutable physics between runs.
"""

from __future__ import annotations

from contextlib import contextmanager
from contextvars import ContextVar
from copy import copy
from functools import partial
from pathlib import Path

from ._errors import OmoError


class _ModelCache:
    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.model = None

    def physics(self, state, resolve):
        import mujoco
        from botlab._runtime._physics import MujocoPhysics
        from botlab._runtime.run import _build_physics

        if self.model is None:
            # Let the SDK resolve presets, compose robots, inject actuators,
            # validate observation bodies and reconcile the physics clock.
            physics = _build_physics(state, str(self.directory), resolve)
            # Snapshot before the runtime, limiters or a simulation can mutate it.
            self.qpos = physics.data.qpos.copy()
            self.qvel = physics.data.qvel.copy()
            self.model = copy(physics.model)
            return physics

        # MjModel.__copy__ calls mj_copyModel, including the model's native buffers.
        model = copy(self.model)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return MujocoPhysics(
            model, data, mujoco, resources=state.manifest()["resources"],
            path_resolver=resolve, initial_qpos=self.qpos, initial_qvel=self.qvel,
        )


_cache = ContextVar("omo_worker_model", default=None)


@contextmanager
def reuse_models(directory):
    """Only for a worker opening one verified, unchanging static plan serially."""
    token = _cache.set(_ModelCache(directory))
    try:
        yield
    finally:
        _cache.reset(token)


def open_project(directory):
    """Use the SDK unchanged outside managed workers, including source projects."""
    cache = _cache.get()
    if cache is None:
        from botlab import open_headless

        return open_headless(directory)
    directory = Path(directory).resolve()
    if directory != cache.directory:
        raise OmoError("a controller worker cannot switch its project directory")

    # The pinned SDK's open_headless has no physics factory. Assemble only its
    # static branch, using the SDK session and HeadlessRun teardown unchanged.
    import botlab_host
    from botlab._control_plan import load_control_plan
    from botlab._headless import HeadlessRun
    from botlab._runtime._host_runtime import LocalRuntimeSession, PooledModelRuntime
    from botlab._runtime.run import _require_runtime, _resolve_source

    _require_runtime()
    plan = load_control_plan(directory)
    if plan is None:
        raise OmoError("a controller worker requires a static Control Plan")
    state = botlab_host.project_state()
    manifest = state.manifest()

    resolve = partial(_resolve_source, str(directory))
    physics = cache.physics(state, resolve)
    session = LocalRuntimeSession(
        physics, models=PooledModelRuntime(path_resolver=resolve),
        control_hz=manifest["control_hz"], physics_hz=manifest["physics_hz"],
        path_resolver=resolve,
        preset_resolutions=state._session().preset_resolutions,
        project_directory=directory,
    )
    run = HeadlessRun(directory, manifest, physics, session)
    try:
        botlab_host.set_runtime_session(session)
        session.registerPolicyController(plan)
        return run
    except BaseException:
        run.close()
        raise
