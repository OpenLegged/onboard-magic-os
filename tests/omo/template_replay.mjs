// Run the actual browser-side protocol in Node, including typed actions and
// sensor deltas. Vite normally resolves these extensionless TypeScript imports.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { registerHooks } from 'node:module';
import { pathToFileURL } from 'node:url';

registerHooks({
  resolve(id, context, next) {
    return next(id.startsWith('.') && !id.endsWith('.ts') ? id + '.ts' : id, context);
  },
});
const folder = pathToFileURL(process.argv[2] + '/');
const { OmoController } = await import(new URL('omoController.ts', folder));
const { decodeOmoFrame } = await import(new URL('omoTransport.ts', folder));
const { PDProcessor } = await import(new URL('../runtime/engine/processors/PDProcessor.ts', folder));

function plain(value) {
  return JSON.parse(JSON.stringify(value, (_, v) => ArrayBuffer.isView(v) ? Array.from(v) : v));
}

function sensorSlots(encoded) {
  return encoded.map((slot) => {
    const bytes = Uint8Array.from(Buffer.from(slot, 'base64'));
    return new Float32Array(bytes.buffer);
  });
}

const { info, messages, pdNodes } = JSON.parse(readFileSync(0, 'utf8'));
// The native and HIL runners share a Python graph engine. Replay the exact
// processor inputs here so a bug common to both cannot mask a PD mismatch.
for (const { config, dims, steps } of pdNodes) {
  const browser = new PDProcessor();
  browser.init(config, dims);
  for (const step of steps) {
    if (!step) {
      browser.reset();
      continue;
    }
    browser.compute(step.inputs.map((v) => v && new Float32Array(v)));
    assert.deepEqual(plain(browser.getSubstepPd()), plain(step.pd));
    assert.deepEqual(plain(browser.outputBuffers[0]), plain(step.output));
  }
}
const clock = { controlPeriod: info.control_period, timestep: info.timestep };
const page = new OmoController(info.dimensions, clock, 0, { time: 0, qpos: [], qvel: [] });
assert.deepEqual(JSON.parse(page.describe()[0].text), info);
const samples = [];
for (const [topic, text] of messages) {
  const value = JSON.parse(text);
  if (topic === 'reset') {
    assert(page.takeReset(text, (project) => assert.deepEqual(project, value.project)));
  } else if (topic === 'state') {
    const { qpos, qvel, stamp, controls, parameters, sim_data, sensors } = value;
    page.observe({
      time: stamp, qpos, qvel, controls, parameters, simData: sim_data,
      sensors: sensors && Object.fromEntries(
        Object.entries(sensors).map(([key, slots]) => [key, sensorSlots(slots)]),
      ),
    });
    samples.push(page.stateMessage().text);
  } else {
    assert.equal(topic, 'command');
    const { receipt } = page.takeCommand(decodeOmoFrame(text));
    assert(receipt.accepted, receipt.reason);
    const { report, ...action } = page.output();
    assert.deepEqual(report, value.telemetry);
    assert.deepEqual(plain(action), plain(value.output));
  }
}
process.stdout.write(JSON.stringify(samples));
