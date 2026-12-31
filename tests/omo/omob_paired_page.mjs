// BotLab's page as it runs in the browser, against the paired OMO service — through the gateway's
// HIL v2 handshake and the omo pipe, so that the run's controller process takes the page link over
// exactly as it does for the browser. Without a browser: the page's own OmoWireSim, OmoController
// and codecs straight out of the BotLab checkout.
//
// usage: node omob_paired_page.mjs <BotLab>/src <ws-url> <origin> <spec.json> <project_id> <build_id>
// The spec names the scene the page shows: its dimensions, where the robot is at each step the page
// steps, and what its sensors read there. The page pairs, opens the pipe, asks the device to start
// the deployed project, steps in lockstep for the spec's steps, asks it to stop, and is done at the
// host's STOP, the device's reply to that stop and the run's end told as an event — whichever of
// the three comes last. It then writes what it saw as one JSON line to stdout and exits.
//
// Vite normally resolves these extensionless TypeScript imports.
import { readFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
import { registerHooks } from 'node:module';

registerHooks({
  resolve(id, context, next) {
    return next(id.startsWith('.') && !id.endsWith('.ts') ? `${id}.ts` : id, context);
  },
});
const [base, url, origin, specFile, project, build] = process.argv.slice(2);
const hil = pathToFileURL(base + '/domain/hil/');
const { OmoWireSim } = await import(new URL('omoWireSim.ts', hil));
const { isOmoDeviceFrame, omoFrameType, encodeOmoControlFrame, OMO_MANAGE_REQUEST } = await import(new URL('omoWire.ts', hil));
const { encodeHilMessage, decodeHilMessage } = await import(new URL('hilWire.ts', hil));

const spec = JSON.parse(readFileSync(specFile, 'utf8'));
const report = { commands: [], receipts: [], failures: [], telemetry: [], subscriptions: [], states: 0, replies: [], events: [] };
let shown = 0;  // the step the page shows
let nodes = {};  // kind of sensor -> its node id, as the reset subscribed it
// What the page waits for once it asked the device to stop. The host's STOP comes first — the
// controller process ends only once the host has its receipt — and the device's reply to the stop
// and the run's end told as an event follow once that process has ended, from two of the service's
// threads in either order. On a loaded machine that is a second or more past the STOP, so each is
// waited for by name, not for a time.
const awaited = { stop: false, reply: false, ended: false };

function base64(text) {
  return Uint8Array.from(Buffer.from(text, 'base64'));
}

function sample(step) {
  const reading = spec.readings[Math.min(step, spec.readings.length - 1)];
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
    ...(spec.preview ? { parameters: { stage }, simData: { ctrl: new Float64Array(spec.nu), actuator_force: new Float64Array(spec.nu) } } : {}),
    time: spec.time + step * spec.period, qpos: Float64Array.from(spec.qpos), qvel: Float64Array.from(spec.qvel),
    ...(step > 0 ? { controls: [{ type: 'keys', pressed: ['KeyW'] }] } : {}),
    ...(Object.keys(sensors).length ? { sensors } : {}),
  };
}

let stage = 0;
let manageSeq = 1;
let resolvePreview;
let preview;
const Preview = spec.preview ? (await import(new URL('omoPreview.ts', hil))).OmoPreview : null;
const socket = new WebSocket(url, { headers: { Origin: origin } });
socket.binaryType = 'arraybuffer';
socket.onopen = () => send(encodeHilMessage({ op: 'hello' }));
socket.onerror = () => { report.failures.push('socket error'); finish(1); };
socket.onclose = (event) => { report.close = { code: event.code, reason: event.reason }; finish(0); };
const send = (bytes) => { if (socket.readyState === 1) socket.send(bytes); };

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
    // A deployed project runs until the page stops it: once the spec's steps were taken, the
    // page asks the device to stop — as its Stop button does. The host's STOP is the first of
    // the signals it waits for before it is done; the stop's reply and the run's end are the
    // others, taken in `aside`.
    if (receipt.kind === 'stop') {
      awaited.stop = true;
      settle();
    } else if (!stopping && report.commands.length >= spec.steps) {
      if (spec.preview) {
        if (!preview) {
          const run = report.replies.find(reply => reply.id === 1)?.run;
          if (!run) return;
          report.preview = [];
          preview = new Preview(run, params => new Promise(resolve => {
            resolvePreview = resolve;
            send(encodeOmoControlFrame(OMO_MANAGE_REQUEST, JSON.stringify({ id: manageSeq + 2, op: 'hil.preview', ...params }), { seq: ++manageSeq }));
          }), error => report.failures.push(String(error)));
        }
        const result = preview.read('front', [1, 2, 3], performance.now());
        if (stage === 0 && result?.[0] === 1 || stage === 1 && result?.[2] === 1 || stage === 2 && !result) {
          report.preview.push(result ? Array.from(result) : null);
          if (stage < 2) {
            stage++;
            return;
          }
        } else if (!report.failures.length && report.commands.length < 3000) return;
        preview.close();
      }
      stopping = true;
      send(encodeOmoControlFrame(OMO_MANAGE_REQUEST, JSON.stringify({ id: 2, op: 'stop' }), { seq: ++manageSeq }));
    }
  },
  onFailure(error) { report.failures.push(String(error instanceof Error ? error.message : error)); },
  aside(frame) {
    if (frame.type === 0x13) {
      report.replies.push(frame.document);
      if (frame.document.ok === false) { report.failures.push(frame.document.error); finish(1); return true; }
      if (frame.document.id >= 3) resolvePreview(frame.document);
      if (frame.document.id === 2) {
        awaited.reply = true;
        settle();
      }
    } else if (frame.type === 0x14) {
      report.events.push(frame.document);
      if (frame.document.event === 'run.ended') {
        awaited.ended = true;
        settle();
      }
    } else return false;
    return true;
  },
});

let stopping = false;

let paired = false;
socket.onmessage = (event) => {
  if (!paired) {
    let message;
    try { message = decodeHilMessage(event.data); } catch (error) { report.failures.push(`handshake: ${error.message}`); finish(1); return; }
    if (message.ok !== true) { report.failures.push(`handshake refused: ${JSON.stringify(message)}`); finish(1); return; }
    if (message.device) { send(encodeHilMessage({ op: 'pipe.open', name: 'omo' })); return; }
    if (message.pipe === 'omo') {
      paired = true;
      // The pipe is open: the page describes itself and its first state goes out, then — the
      // device can see the scene is ready — the page asks it to start the deployed project.
      sim.attach({ nq: spec.nq, nv: spec.nv, nu: spec.nu }, send, { controlPeriod: spec.period, timestep: spec.timestep });
      send(encodeOmoControlFrame(OMO_MANAGE_REQUEST, JSON.stringify({ id: 1, op: 'start', project_id: project, build_id: build }), { seq: 1 }));
      return;
    }
    return;
  }
  sim.receive(new Uint8Array(event.data));
};

let done = false;
// Done at every signal the stop was waited for, whichever came last.
function settle() {
  if (awaited.stop && awaited.reply && awaited.ended) finish();
}
function finish(code = 0) {
  if (done) return;
  done = true;
  socket.close();
  process.stdout.write(JSON.stringify(report) + '\n', () => {
    process.exit(code);
  });
}
setTimeout(() => {
  const waiting = Object.keys(awaited).filter((signal) => !awaited[signal]);
  report.failures.push(`the page was still waiting after 60 s${waiting.length ? ` for ${waiting.join(', ')}` : ''}`);
  finish(2);
}, 60000).unref();
