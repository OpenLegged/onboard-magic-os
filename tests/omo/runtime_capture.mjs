// The web end of a controller trajectory: BotLab's own TypeScript controller session — the
// LocalControllerSession the simulation worker steps, its MuJoCo host collecting each step's
// observation batch — run on the physics of a recorded canonical example, without a browser.
// Nothing here computes a control value: every node, reader and transform is the checkout's.
//
// usage: node runtime_capture.mjs <BotLab>/src <spec.json>
// stdin: nothing. stdout: one JSON line, the web trace in the omo-runtime-trace format of
// scripts/compare_runtime.py, for tests/omo/test_runtime_capture.py to compare with the
// native trace of the same spec. The spec names the plan envelope, the resources it references,
// the robot scopes, the MuJoCo model tables the host readers consult, and one entry per control
// step: the state the physics had at that boundary, the keys held and the parameters set.
//
// The plan's ONNX models run on onnxruntime-web's WASM backend, the browser's own, single
// threaded — as BotLab's host-free controller replay runs them. Each model is one static
// input and one output, fed a batch of one. One surface is not declared public: each node's
// output buffers are read through the policy controller's engine.
//
// Vite normally resolves these extensionless TypeScript imports.
import { readFileSync } from 'node:fs';
import { createRequire, registerHooks } from 'node:module';
import { dirname, extname, join } from 'node:path';
import { pathToFileURL } from 'node:url';

registerHooks({
  resolve(id, context, next) {
    // Only an extensionless relative import is TypeScript under another name; a package's own
    // `.js` require is left exactly as the package wrote it.
    if (!id.startsWith('.') || extname(id.split('?')[0]) !== '') return next(id, context);
    try {
      return next(`${id}.ts`, context);
    } catch (error) {
      try {
        return next(`${id}/index.ts`, context); // a directory Vite resolves to its index
      } catch {
        throw error; // the module is missing altogether: say where it was looked for first
      }
    }
  },
});
const [source, specFile] = process.argv.slice(2);
const root = pathToFileURL(source + '/');
const { LocalControllerSession } = await import(new URL('domain/runtime/controlLoop/controllerSession.ts', root));
const { ControlRuntime } = await import(new URL('domain/runtime/controlLoop/ControlRuntime.ts', root));
const { LocalModelExecutor } = await import(new URL('domain/runtime/controlLoop/modelExecutor.ts', root));
const { createMujocoPolicyController } = await import(new URL('domain/mujoco/mujocoPolicyController.ts', root));
const { collectObservationBatch, prepareObservationBatch } = await import(new URL('domain/mujoco/observationBatch.ts', root));
const {
  registerModelRuntime, unregisterModelRuntime,
} = await import(new URL('domain/runtime/engine/modelRuntimeRegistry.ts', root));
const {
  isPolicyControllerGroupPlan, policyControllerPlanEntries, scopePolicyControllerPlan,
} = await import(new URL('domain/runtime/policyControllerPlanEnvelope.ts', root));

const spec = JSON.parse(readFileSync(specFile, 'utf8'));
const RUN_ID = 'omo-runtime-capture';
const IDLE_SCRIPT_COMMAND = Object.freeze({
  active: false, forwardVelocity: 0, lateralVelocity: 0, yawRate: 0, modeCommandCode: 0,
  touchEnabled: false, touchButtons: Object.freeze({}),
});

function fail(message) {
  throw new Error(`[runtime_capture] ${message}`);
}

/** The MuJoCo model as the host readers see it: plain tables, the names as bytes. */
function modelOf(model) {
  const out = {};
  for (const [name, value] of Object.entries(model)) {
    out[name] = name === 'names' ? Uint8Array.from(Buffer.from(value, 'base64')) : value;
  }
  return out;
}

/** The arrays a step's physics had, each its own typed array: nothing is shared between steps. */
function dataOf(step) {
  const data = {};
  for (const [name, values] of Object.entries(step.data)) data[name] = Float64Array.from(values);
  return data;
}

/** One robot's action as the wire's ControllerAction: `ctrl`, or the substep PD columns by name. */
function actionOf(action) {
  if (action.kind === 'ctrl') return { ctrl: Array.from(action.values) };
  const pd = action.value;
  const out = {
    target: Array.from(pd.target), kps: Array.from(pd.kps), kds: Array.from(pd.kds),
    effortMin: Array.from(pd.effortMin), effortMax: Array.from(pd.effortMax),
  };
  if (pd.tauFf) out.tauFf = Array.from(pd.tauFf);
  for (const name of ['qposIndices', 'qvelIndices', 'ctrlIndices']) {
    if (pd[name]) out[name] = Array.from(pd[name]);
  }
  return { substepPd: out };
}

/** Events in one order whatever order the controllers reported them in: the native key,
 * (kind, node, code, steps), numbers compared as numbers. */
function compareEvents(left, right) {
  const a = [left.kind, left.node, left.code, left.steps];
  const b = [right.kind, right.node, right.code, right.steps];
  for (let index = 0; index < a.length; index += 1) {
    if (a[index] < b[index]) return -1;
    if (a[index] > b[index]) return 1;
  }
  return 0;
}

function eventsOf(result) {
  const events = [];
  for (const state of result.telemetry.scalarStates) {
    events.push({ kind: 'state', node: state.nodeId, code: state.stateCode, steps: state.elapsedSteps });
  }
  for (const event of result.events) {
    if (event.type === 'reset-request') events.push({ kind: 'reset', node: event.request.reason, code: 0, steps: 0 });
    else if (event.type !== 'metrics-update') events.push({ kind: 'event', node: event.type, code: 0, steps: 0 });
  }
  return events.sort(compareEvents);
}

/** What each node of the plan emitted this step: its output buffers, read after the step (a
 * reset recompiles the engine, so the controller is asked for it every time). */
function nodesOf(plans) {
  const nodes = {};
  for (const { controller, prefix, nodes: declared } of plans) {
    const engine = controller.engine;
    if (!engine || typeof engine.getProcessorById !== 'function') {
      fail('the policy controller no longer exposes its engine; node outputs cannot be read');
    }
    for (const node of declared) {
      const processor = engine.getProcessorById(`${prefix}${node.id}`);
      if (!processor) fail(`node "${prefix}${node.id}" is not in the compiled engine`);
      nodes[`${prefix}${node.id}`] = {
        type: node.type,
        outputs: (processor.outputBuffers ?? []).map((buffer) => Array.from(buffer)),
      };
    }
  }
  return nodes;
}

const model = modelOf(spec.model);
const resources = new Map(spec.resources.map((item) => [item.id, item]));
const scopes = spec.layout.robotScopes;
const modelExecutor = new LocalModelExecutor(await serveModels(spec.models ?? []));

/** The ONNX backend of the web page, for the models the plan runs: one session per model,
 * registered where the engine's model nodes look their I/O up — as the page's host registers
 * them — and run one at a time, each run counted where it executes. */
async function serveModels(models) {
  if (models.length === 0) {
    return {
      modelIds: [],
      backendOf: () => { fail('the plan declares a model the spec does not list'); },
      predict: async () => { fail('the plan declared a model'); },
      inferenceStats: () => ({ calls: 0, totalMs: 0 }),
      release: async () => {},
    };
  }
  // The checkout's own onnxruntime-web, as its tests resolve it: the WASM build with the
  // binary bundled, so nothing is fetched.
  const require = createRequire(new URL('package.json', new URL('..', root)));
  const ort = await import(pathToFileURL(join(dirname(require.resolve('onnxruntime-web')), 'ort.wasm.bundle.min.mjs')));
  ort.env.wasm.numThreads = 1;
  ort.env.wasm.proxy = false;
  let queue = Promise.resolve();
  const serialize = (task) => {  // one inference at a time, in the order the nodes asked
    const next = queue.then(task, task);
    queue = next.catch(() => undefined);
    return next;
  };
  const served = new Map();
  for (const { id, path } of models) {
    const session = await ort.InferenceSession.create(new Uint8Array(readFileSync(path)), {
      executionProviders: ['wasm'], executionMode: 'sequential',
    });
    const inputShape = session.inputMetadata[0]?.shape ?? [];
    const outputShape = session.outputMetadata[0]?.shape ?? [];
    if (session.inputNames.length !== 1 || session.outputNames.length !== 1) {
      fail(`model "${id}" must have one input and one output`);
    }
    if (inputShape.length !== 2 || inputShape[0] !== 1 || !Number.isSafeInteger(inputShape[1]) || inputShape[1] <= 0) {
      fail(`model "${id}" must take a static batch of one: its input is [${inputShape.join(', ')}]`);
    }
    if (outputShape.some((dim) => !Number.isSafeInteger(dim) || dim <= 0)) {
      fail(`model "${id}" must have a static output shape: it is [${outputShape.join(', ')}]`);
    }
    const entry = { id, session, ort, inputName: session.inputNames[0], outputName: session.outputNames[0],
      width: inputShape[1], calls: 0, totalMs: 0 };
    const run = async (feeds, fetches) => {
      const startedAt = performance.now();
      const output = fetches ? await session.run(feeds, fetches) : await session.run(feeds);
      entry.calls += 1;
      entry.totalMs += Math.max(0, performance.now() - startedAt);
      return output;
    };
    entry.run = run;
    registerModelRuntime(id, session, ort, 'wasm', outputShape.reduce((a, b) => a * b, 1), {
      resourceId: id,
      transfersFeedData: false,
      executeSession: (feeds, fetches) => serialize(() => run(feeds, fetches)),
    });
    served.set(id, entry);
  }
  return {
    modelIds: [...served.keys()],
    backendOf: () => 'wasm',
    predict: (modelId, input) => serialize(async () => {
      const entry = served.get(modelId);
      if (!entry) fail(`model "${modelId}" is not in the spec`);
      if (input.length !== entry.width) fail(`model "${modelId}" takes ${entry.width} values, got ${input.length}`);
      const tensor = new entry.ort.Tensor('float32', Float32Array.from(input), [1, entry.width]);
      const output = await entry.run({ [entry.inputName]: tensor });
      return new Float32Array(output[entry.outputName].data);
    }),
    inferenceStats: (modelId) => {
      const { calls, totalMs } = served.get(modelId);
      return { calls, totalMs };
    },
    release: async () => {
      for (const { id, session } of served.values()) {
        unregisterModelRuntime(id, session);
        await session.release();
      }
    },
  };
}

const entries = policyControllerPlanEntries(spec.plan);
const group = isPolicyControllerGroupPlan(spec.plan);
const plans = entries.map((raw, index) => {
  const plan = group ? scopePolicyControllerPlan(raw, `controller-${index + 1}:`) : raw;
  const prefix = group ? `controller-${index + 1}:` : '';
  return { plan, prefix, nodes: entries[index].nodes, robot: entries[index].robot };
});

let stepping = [];
const project = {
  parameters: spec.run.parameters,
  runStepLimitSpec: null,
  createRuntime: () => {
    const registered = plans.map(({ plan, robot }) => ({
      robotId: robot,
      controller: createMujocoPolicyController(plan, {
        resources,
        defaultJointPositions: (robotId) => {
          const values = spec.defaultJointPositions[robotId];
          if (values === undefined) fail(`no default joint positions recorded for robot "${robotId}"`);
          return values;
        },
        robotOffsets: Object.fromEntries(Object.entries(scopes).map(([id, scope]) => [
          id, { qposStart: scope.qposStart, qvelStart: scope.qvelStart, namePrefix: scope.namePrefix },
        ])),
        modelExecutor,
      }),
    }));
    stepping = registered.map(({ controller }, index) => ({
      controller, prefix: plans[index].prefix, nodes: plans[index].nodes,
    }));
    return ControlRuntime.fromPlanControllers({ controllers: registered });
  },
};

const session = new LocalControllerSession({ runId: RUN_ID, modelExecutor });
const trace = {
  format: spec.format, version: spec.version,
  run: spec.run,
  controllers: spec.controllers,
  declaration: spec.declaration,
  steps: [],
};

function sources(step) {
  const unsupported = (kind) => () => { fail(`${kind} nodes need a simulator; the spec records none`); };
  return {
    model,
    data: dataOf(step),
    qpos: Float64Array.from(step.qpos),
    qvel: Float64Array.from(step.qvel),
    scopes,
    heightScan: unsupported('height-scan'),
    rayScan: unsupported('ray-scan'),
    sensorSamples: unsupported('sensor-samples'),
    sensorObservation: unsupported('camera'),
  };
}

try {
  const requirements = await session.prepare(project, spec.layout);
  const batchPlan = prepareObservationBatch(requirements.observations);
  trace.declaration = { ...trace.declaration, claimed_keys: [...(requirements.claimedKeyCodes ?? [])].sort() };
  let episode = 0;
  for (const step of spec.steps) {
    const batch = collectObservationBatch(batchPlan, sources(step));
    const parameters = step.parameters;
    if (step.reset) {
      // The host restored the physics and the episode starts over: the controller is reset
      // on the state it will first compute from, as the worker does on a reset.
      if (trace.steps.length > 0) episode += 1;
      await session.reset({ runId: RUN_ID, episode, time: step.time, observations: batch, parameters });
    }
    const result = await session.step({
      runId: RUN_ID, episode, tickId: step.index, time: step.time, dt: step.dt,
      observations: batch, parameters,
      commands: {
        pressedKeys: step.keys, gamepads: [], scriptCommand: IDLE_SCRIPT_COMMAND,
        runtimeIoStepValues: null, runtimeIoCommands: null, ownedParameters: [], nowSeconds: step.time,
      },
    });
    if (result.tickId !== step.index) fail(`the session answered tick ${result.tickId} for ${step.index}`);
    const output = {};
    for (const robot of spec.controllers) {
      if (!(robot in result.actions)) fail(`no action for robot "${robot}"`);
      output[robot] = actionOf(result.actions[robot]);
    }
    const telemetry = result.telemetry;
    trace.steps.push({
      index: result.tickId, time: step.time, dt: step.dt, reset: step.reset,
      inputs: { qpos: step.qpos, qvel: step.qvel, data: step.data, keys: step.keys, parameters },
      nodes: nodesOf(stepping),
      output,
      events: eventsOf(result),
      metrics: {
        values: telemetry.signalMetrics ?? {},
        calls: telemetry.models.reduce((sum, item) => sum + item.calls, 0),
        inference_ms: telemetry.models.reduce((sum, item) => sum + item.totalMs, 0),
        compute_ms: telemetry.computeMs,
      },
    });
  }
} finally {
  await session.dispose();
}
process.stdout.write(JSON.stringify(trace) + '\n');
