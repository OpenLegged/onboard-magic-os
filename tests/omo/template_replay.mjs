// Run the actual browser-side protocol in Node, including typed actions and
// sensor frames: BotLab's own OmoController and codecs straight out of the
// checkout, reading what OMO's host sent and answering as the page does.
//
// stdin: one JSON line { info, pdNodes, events }, each event being the host's
// frames, then the scene the page shows once it took them.
// stdout: one JSON line, the frames the page published for each event.
// Vite normally resolves these extensionless TypeScript imports.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { registerHooks } from 'node:module';
import { pathToFileURL } from 'node:url';

registerHooks({
  resolve(id, context, next) {
    return next(id.startsWith('.') && !id.endsWith('.ts') ? `${id}.ts` : id, context);
  },
});
const folder = pathToFileURL(process.argv[2] + '/');
const { OmoController } = await import(new URL('omoController.ts', folder));
const { decodeOmoCommandFrame, encodeOmoReceiptFrame } = await import(new URL('omoBinary.ts', folder));
const { readOmoTelemetry } = await import(new URL('omoTransport.ts', folder));
const { OMO_COMMAND, OMO_RESET, OMO_TELEMETRY, OmoWireReader } = await import(new URL('omoWire.ts', folder));
const { PDProcessor } = await import(new URL('../runtime/engine/processors/PDProcessor.ts', folder));

function plain(value) {
  return JSON.parse(JSON.stringify(value, (_, item) => ArrayBuffer.isView(item) ? Array.from(item) : item));
}

function bytes(text) {
  return Uint8Array.from(Buffer.from(text, 'base64'));
}

function slotOf({ sample_seq: sampleSeq, ...slot }) {
  if (slot.kind === 'float') {
    return { kind: 'float', dims: slot.dims, data: new Float32Array(bytes(slot.data).buffer), sampleSeq };
  }
  // A frame's age is a field of the image's own entry, not a slot.
  return {
    kind: slot.kind, width: slot.width, height: slot.height, channel: slot.channel, sampleSeq,
    data: slot.kind === 'jpeg' ? bytes(slot.data) : Uint16Array.from(slot.data),
    ...(slot.age !== undefined && slot.age !== null && { ageSteps: slot.age }),
  };
}

function sampleOf(sample) {
  return {
    time: sample.time, qpos: Float64Array.from(sample.qpos), qvel: Float64Array.from(sample.qvel),
    controls: sample.controls, parameters: sample.parameters,
    simData: sample.sim_data && Object.fromEntries(
      Object.entries(sample.sim_data).map(([name, values]) => [name, Float64Array.from(values)])),
    sensors: sample.sensors && Object.fromEntries(
      Object.entries(sample.sensors).map(([id, slots]) => [id, slots.map(slotOf)])),
  };
}

const { info, pdNodes, events } = JSON.parse(readFileSync(0, 'utf8'));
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
    browser.compute(step.inputs.map((value) => value && new Float32Array(value)));
    assert.deepEqual(plain(browser.getSubstepPd()), plain(step.pd));
    assert.deepEqual(plain(browser.outputBuffers[0]), plain(step.output));
  }
}

const clock = { controlPeriod: info.control_period, timestep: info.timestep };
const page = new OmoController(info.dimensions, clock, 0, sampleOf(events[0].sample));
const reader = new OmoWireReader();
const published = [];
for (const [index, event] of events.entries()) {
  const receipts = [];
  let reset = index === 0;  // the pipe opens on the description; so does a restarted robot
  const frames = reader.push(Buffer.concat(event.host.map(bytes)));
  for (let at = 0; at < frames.length; at += 1) {
    const frame = frames[at];
    if (frame.type === OMO_COMMAND) {
      const command = decodeOmoCommandFrame(frame);
      if (command.telemetry_follows) {
        // The frame a command promised comes before anything else the host sent.
        const promised = frames[at + 1];
        assert(promised && promised.type === OMO_TELEMETRY
          && promised.seq === frame.seq && promised.generation === frame.generation,
        'a telemetry frame is not the one its command announced');
        at += 1;
        command.telemetry = readOmoTelemetry(promised.document);
      }
      const taken = page.takeCommand(command);
      assert(taken.receipt.accepted, taken.receipt.reason);
      receipts.push(encodeOmoReceiptFrame(taken.receipt));
      assert.deepEqual(taken.telemetry, event.expect.telemetry);
      const { report, ...action } = page.output();
      assert.deepEqual(report, event.expect.telemetry);
      assert.deepEqual(plain(action), plain(event.expect.output));
    } else if (frame.type === OMO_RESET) {
      reset = page.takeReset(frame.text, (project) => assert.deepEqual(project, event.expect.project));
      assert(reset, 'the reset did not name the generation the page is in');
    } else {
      assert.fail(`the host sent a frame of type 0x${frame.type.toString(16)}`);
    }
  }
  // A receipt never waits behind a state: it goes out as the command is taken.
  if (event.sample === null) {
    published.push({ frames: receipts.map((item) => Buffer.from(item).toString('base64')) });
    continue;
  }
  page.observe(sampleOf(event.sample));
  const state = reset ? page.describe() : page.stateFrames();
  published.push({
    frames: [...receipts, ...state].map((item) => Buffer.from(item).toString('base64')),
  });
}
process.stdout.write(JSON.stringify(published));
