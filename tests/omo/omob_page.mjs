// BotLab's page as it runs in the browser, without a browser: the page's own OmoWireSim, OmoController
// and codecs straight out of the BotLab checkout, over a TCP socket to an OMO service.
//
// usage: node omob_page.mjs <BotLab>/src/domain/hil <port> <spec.json>
// The spec names the scene the page shows: its dimensions, where the robot is at each step the page
// steps, and what its sensors read there. When the page has taken a STOP, or after `steps` controls,
// the page writes what it saw as one JSON line to stdout and exits.
//
// Vite normally resolves these extensionless TypeScript imports.
import { readFileSync } from 'node:fs';
import { createConnection } from 'node:net';
import { registerHooks } from 'node:module';
import { pathToFileURL } from 'node:url';

registerHooks({
  resolve(id, context, next) {
    return next(id.startsWith('.') && !id.endsWith('.ts') ? `${id}.ts` : id, context);
  },
});
const folder = pathToFileURL(process.argv[2] + '/');
const [port, specFile] = [Number(process.argv[3]), process.argv[4]];
const { OmoWireSim } = await import(new URL('omoWireSim.ts', folder));
const { isOmoDeviceFrame, omoFrameType } = await import(new URL('omoWire.ts', folder));

const spec = JSON.parse(readFileSync(specFile, 'utf8'));
const report = { commands: [], receipts: [], failures: [], telemetry: [], subscriptions: [], states: 0, replies: [], events: [] };
let shown = 0;  // the step the page shows
let nodes = {};  // kind of sensor -> its node id, as the reset subscribed it

function base64(text) {
  return Uint8Array.from(Buffer.from(text, 'base64'));
}

function sample(step) {
  const reading = spec.readings[step];
  const sensors = {};
  if (nodes.rgbd) {
    sensors[nodes.rgbd] = [
      { kind: 'jpeg', data: base64(reading.rgb), width: 2, height: 1, channel: 1, sampleSeq: step + 1 },
      { kind: 'depth16', data: Uint16Array.from(reading.depth), width: 2, height: 1, channel: 2, sampleSeq: step + 1 },
    ];
  }
  if (nodes.depth) {
    sensors[nodes.depth] = [
      { kind: 'depth16', data: Uint16Array.from([...reading.depth].reverse()), width: 2, height: 1, channel: 2,
        sampleSeq: step + 1, ageSteps: reading.age },
    ];
  }
  if (nodes['obs-height-scan']) {
    sensors[nodes['obs-height-scan']] = [{ kind: 'float', dims: [reading.scan.length], data: Float32Array.from(reading.scan), sampleSeq: step + 1 }];
  }
  return {
    time: spec.time + step * spec.period, qpos: Float64Array.from(spec.qpos), qvel: Float64Array.from(spec.qvel),
    ...(step > 0 ? { controls: [{ type: 'keys', pressed: ['KeyW'] }] } : {}),
    ...(Object.keys(sensors).length ? { sensors } : {}),
  };
}

const socket = createConnection(port);
socket.on('error', (error) => {
  report.failures.push(`socket: ${error.message}`);
  finish(1);
});
socket.on('data', (bytes) => sim.receive(new Uint8Array(bytes)));
const send = (bytes) => socket.write(bytes);

const sim = new OmoWireSim({
  telemetry(value) { report.telemetry.push(value === undefined ? null : value ?? null); },
  subscribe(project) {
    report.subscriptions.push(project);
    nodes = Object.fromEntries((project.sensors ?? []).map((node) => [node.data.outputMode ?? node.type, node.id]));
  },
  unsubscribe() {},
  reset() {
    shown = 0;
    setTimeout(() => sim.resetSettled(), 0);
  },
  step(command) {
    report.commands.push({
      ctrl: command.ctrl ? Array.from(command.ctrl) : null,
      substepPd: command.substepPd ? Object.keys(command.substepPd) : null,
    });
    shown += 1;
    return Promise.resolve({ sample: sample(shown) });
  },
  sample() { return sample(shown); },
}, {
  isPlaying: () => true,
  onState() { report.states += 1; },
  onReceipt(receipt) {
    report.receipts.push({ accepted: receipt.accepted, sequence: receipt.sequence, reason: receipt.reason, kind: receipt.kind });
    if (receipt.kind === 'stop' || report.commands.length >= spec.steps) setTimeout(finish, 20);
  },
  onFailure(error) { report.failures.push(String(error instanceof Error ? error.message : error)); },
  aside(frame) {
    if (omoFrameType(frame) === 0x13) report.replies.push(frame.document);
    else if (omoFrameType(frame) === 0x14) report.events.push(frame.document);
    else return false;
    return true;
  },
});
socket.on('connect', () => {
  sim.attach({ nq: spec.nq, nv: spec.nv, nu: spec.nu }, send, { controlPeriod: spec.period, timestep: spec.timestep });
});

let done = false;
function finish(code = 0) {
  if (done) return;
  done = true;
  process.stdout.write(JSON.stringify(report) + '\n');
  socket.destroy();
  process.exit(code);
}
setTimeout(() => {
  report.failures.push('the page was still waiting after 30 s');
  finish(2);
}, 30000).unref();
