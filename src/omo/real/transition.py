"""Opt-in reference changes at measured policy boundaries. No device I/O."""
from __future__ import annotations

import math
from dataclasses import replace

from .._errors import AuthorityError, ManifestError
from ..contract import POSITION_PD
from .keyboard import INPUT_TTL


def validate(spec):
    if 'transition' not in spec:
        return
    cfg = spec['transition']
    keys = {'steps', 'max_step', 'position_tolerance', 'max_velocity', 'max_angular_velocity',
            'max_tilt_rad', 'clips'}
    if not isinstance(cfg, dict) or set(cfg) != keys or type(cfg['steps']) is not int or not 2 <= cfg['steps'] <= 250:
        raise ManifestError('real_motion.transition requires explicit bounds and 2..250 steps')
    for name in keys - {'steps', 'clips'}:
        x = cfg[name]
        if type(x) not in (int, float) or not math.isfinite(x) or x <= 0:
            raise ManifestError(f'expected positive finite real_motion.transition.{name}')
    if cfg['max_tilt_rad'] > math.pi / 2:
        raise ManifestError('invalid transition tilt')
    ids = {row['value'] for row in spec['options']}
    clips = cfg['clips']
    if not isinstance(clips, list) or len(clips) != len(ids) or min(ids) < 0:
        raise ManifestError('expected one transition clip per non-negative motion id')
    for clip in clips:
        if (not isinstance(clip, dict) or set(clip) != {'value', 'frames', 'start'}
                or type(clip['value']) is not int or clip['value'] not in ids
                or type(clip['frames']) is not int or not 2 <= clip['frames'] <= 2**24
                or not isinstance(clip['start'], dict) or not clip['start']
                or any(type(q) not in (float, int) or not math.isfinite(q) for q in clip['start'].values())):
            raise ManifestError('invalid transition clip id, length or starting pose')
        ids.remove(clip['value'])


class Transition:
    """One continuous policy. Only the project's explicit reference clock restarts."""

    def __init__(self, spec, selected, project, names):
        validate(spec)
        self.cfg = spec['transition']
        self.window = max(1, int(project.control_hz * INPUT_TTL))
        self.clips = {row['value']: row for row in self.cfg['clips']}
        if any(set(row['start']) != set(names) for row in self.clips.values()):
            raise ManifestError('each transition pose must name every controlled joint')
        plans = project.session.compiled_plans()
        if len(plans) != 1 or any({'resetOnChange', 'endAfterSteps'} & node['data'].keys()
                                  for node in plans[0]['nodes']):
            raise ManifestError('motion switching cannot reset a scene or restart a bounded plan')
        project.check_motion_clock(max(clip['frames'] for clip in self.clips.values()))
        commands = {name for plan in project.session.command_plans() for node in plan['nodes']
                    if node['type'] == 'obs-commands' for name in node['data'].get('parameterNames', ())}
        if project.output.mode != POSITION_PD or not {'motion_frame', 'motion_id'} <= commands:
            raise ManifestError('switching requires position PD and motion_id/motion_frame command inputs')
        self.current = self.target = selected['value']
        self.phase = self.progress = self.seq = 0
        self.effective = 1
        self.previous = None
        self.reason = None
        self.ready = False

    def safe(self, state, target):
        cfg = self.cfg
        pose = self.clips[target]['start']
        imu = state.imu
        if imu is None or {j.name for j in state.joints} != pose.keys():
            return False
        w, x, y, z = imu.orientation
        return (abs(w*w + x*x + y*y + z*z - 1) <= .001
                and 1 - 2*(x*x + y*y) >= math.cos(cfg['max_tilt_rad'])
                and math.sqrt(sum(v*v for v in imu.angular_velocity)) <= cfg['max_angular_velocity']
                and all(abs(j.position - pose[j.name]) <= cfg['position_tolerance']
                        and abs(j.velocity) <= cfg['max_velocity'] for j in state.joints))

    def begin(self, state, frame, request, now):
        if request is not None:
            tick, seq, target, observed = request
            if seq > self.seq and not self.progress:
                self.seq = seq
                if (not 0 <= now - tick < INPUT_TTL or not 0 < frame - observed <= self.window
                        or not self.ready or self.previous is None or target not in self.clips or target == self.current
                        or not self.safe(state, target)):
                    self.reason = 'Unsafe, repeated or expired motion request. Stop and reselect.'
                else:
                    self.reason = None
                    self.target, self.phase, self.progress = target, 0, 1
        if self.progress and not self.safe(state, self.target):
            raise AuthorityError('motion transition left its permitted pose or velocity envelope')
        return {'motion_id': self.target, 'motion_frame': self.phase}

    def checked_targets(self, targets):
        if self.previous is None:
            return targets
        result = []
        for name, goal in targets:
            prior = self.previous[name]
            if replace(goal, q_des=prior.q_des) != prior:
                raise AuthorityError('motion switching requires fixed PD gains and feedforward')
            delta = goal.q_des - prior.q_des
            if self.progress:
                delta /= self.cfg['steps'] - self.progress + 1
            if not math.isfinite(delta) or abs(delta) > self.cfg['max_step']:
                raise AuthorityError('motion target exceeds configured step bound')
            result.append((name, replace(goal, q_des=prior.q_des + delta)))
        return tuple(result)

    def accepted(self, frame, metrics):
        self.ready = metrics.get("startup_phase", 5) == 5
        self.previous = dict(frame.targets)
        if self.progress == self.cfg['steps']:
            self.current, self.effective, self.progress = self.target, frame.sequence, 0
        if self.progress:
            self.progress += 1
        else:
            self.phase = min(self.phase + 1, self.clips[self.current]['frames'] - 1)
        status = dict(frame=frame.sequence, seq=self.seq, motion_id=self.current, effective_frame=self.effective,
                      state='transition' if self.progress else 'active')
        if self.reason:
            status.update(state='rejected', reason=self.reason)
        return status
