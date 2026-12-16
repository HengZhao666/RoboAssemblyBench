"""Physical Beam support bookkeeping and measured table-load gates.

This module never writes a body pose, velocity, collision filter, or joint.
"""
from __future__ import annotations
import copy
import itertools
import json
import math
import os
import numpy as np
from toolkits.factory_dual_franka_assembly.planner_primitives import quat_rotate, pose_error


def beam_process_recovery(task, *, watchdog=False):
    """Simulation-only tolerance. Do not change capture or final acceptance."""
    if not hasattr(task, 'get_current_phase_spec') or os.environ.get('BEAM_LAYOUT_ROBUST') != '1':
        return False
    ph = task.get_current_phase_spec() or {}
    return (isinstance(ph, dict) and ph.get('beam_coordinated') is True
            and ph.get('beam_physical_acceptance_profile') == 'plumbers_staged_v2'
            and (watchdog or ph.get('name') != 'beam_final_unloaded_verification')
            and not getattr(task, '_beam_exploration_enabled', False))


def physics_sample_token(sample):
    """Return a validated physical sample identity, never a task-counter fallback.

    Epoch changes invalidate histories after a context/view reset. Time and dt
    are mandatory so an apparently consecutive integer cannot mask bad timing.
    ``step`` remains a task label for human-readable traces only.
    """
    epoch, index = sample.get('physics_epoch'), sample.get('physics_step_index')
    try:
        valid = (sample.get('physics_stamp_valid') is True
                 and type(epoch) is int and epoch >= 0
                 and type(index) is int and index >= 0
                 and math.isfinite(sample['physics_time']) and sample['physics_time'] >= 0
                 and math.isfinite(sample['physics_dt']) and sample['physics_dt'] > 0)
    except (KeyError, TypeError, ValueError):
        valid = False
    return (epoch, index) if valid else None


def physics_samples_consecutive(previous, sample):
    """Require consecutive indices and elapsed time from the same physical clock."""
    old, new = physics_sample_token(previous or {}), physics_sample_token(sample)
    if old is None or new is None or new != (old[0], old[1] + 1):
        return False
    dt = sample['physics_dt']
    return (math.isclose(previous['physics_dt'], dt, rel_tol=1e-9, abs_tol=1e-12)
            and math.isclose(sample['physics_time'] - previous['physics_time'], dt,
                             rel_tol=1e-6, abs_tol=max(1e-10, dt * 1e-6)))


def table_support_ready(sample, minimum_force, *, linear_limit=.002, angular_limit=.03):
    return bool(sample.get('valid') and sample.get('motion_valid')
                and minimum_force <= sample['vertical_force'] <= 40.0
                and -.0005 <= sample['bottom_gap'] <= .001
                and sample['linear_speed'] <= linear_limit and sample['angular_speed'] <= angular_limit)


def beam_load_window(history, base, total, minimum_base, minimum_total):
    """Check shared support over 100 ms of consecutive 240 Hz samples."""
    if not (.1 <= base <= 40. and .5 * minimum_total <= total <= 40.):
        history.clear()
        return False
    # Posts reach the table through the sockets and redistribute weight.
    # Cap each sample's credit so an impulse cannot mask lost support.
    history.append((min(base, 2. * minimum_base), min(total, 2. * minimum_total)))
    del history[:-24]
    n = len(history)
    return (math.fsum(b for b, _ in history) >= n * minimum_base
            and math.fsum(t for _, t in history) >= n * minimum_total)


def staged_pose_ready(sample, state, *, position_limit, orientation_limit):
    """Fixed pose reference for one contiguous stability attempt, not a pose lock."""
    try:
        p, q = np.asarray(sample['position'], dtype=float), np.asarray(sample['orientation'], dtype=float)
        if (sample.get('valid') is not True or sample.get('motion_valid') is not True
                or physics_sample_token(sample) is None or p.shape != (3,) or q.shape != (4,)
                or not np.all(np.isfinite(p)) or not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-9):
            raise ValueError('Invalid native pose or clock')
        q = q / np.linalg.norm(q)
        anchor = state.get('staged_pose_anchor')
        if anchor is None:
            state['staged_pose_anchor'] = (p.copy(), q.copy())
            return True
        distance, angle = pose_error(p, q, anchor[0], anchor[1])
        if distance > position_limit or angle > orientation_limit:
            state.pop('staged_pose_anchor', None)
            return False
        return True
    except (KeyError, TypeError, ValueError):
        state.pop('staged_pose_anchor', None)
        return False


def combine_support_surfaces(surfaces, world_corners):
    """Sum real, filtered object/surface forces in the object's footprint.

    The thick assembly collider is above the visual tabletop. Reading only the
    visual prim misses that load. Overlapping physical colliders exert separate
    forces; each configured body is sampled once, without synthesizing contact.
    """
    corners = np.asarray(world_corners)
    lo, hi = corners.min(axis=0), corners.max(axis=0)
    under = [s for s in surfaces if np.all(np.asarray(s['lower'])[:2] <= hi[:2])
             and np.all(np.asarray(s['upper'])[:2] >= lo[:2])]
    if not under or any(not s['contact'].get('valid') or 'force_world' not in s['contact'] for s in under):
        raise ValueError('Physical support pair force unavailable')
    top = max(s['upper'][2] for s in under)
    signed_force = sum(float(s['contact']['force_world'][2]) for s in under)
    return {'valid': signed_force >= 0., 'table_top': float(top), 'bottom_gap': float(lo[2]-top),
            'vertical_force': signed_force,
            'support_surfaces': under}


def cube_world_bounds(size, usd_row_transform):
    """Compute analytic Cube bounds; Isaac authors a pre-scaled extent attribute.

    BBoxCache transforms that extent again. Transform the unscaled primitive
    corners instead, preserving USD's row-vector matrix convention.
    """
    half = float(size) / 2
    corners = np.array([(*p, 1.) for p in itertools.product([-half, half], repeat=3)])
    points = (corners @ np.asarray(usd_row_transform))[:, :3]
    return points.min(axis=0).tolist(), points.max(axis=0).tolist()


def live_body_snapshot(view):
    """Read one live body; never accept authored USD state as physical motion.

    Contact views are already initialized by the pair-force reader. Using that
    same view avoids initializing a second wrapper (and its state side effects).
    Copy all buffers before another getter can reuse them. Coordinates are world
    coordinates and angular velocity is rad/s, as in the tensor view API.
    """
    if not view.is_physics_handle_valid():
        raise ValueError('Beam motion view has no live physics handle')
    positions, orientations = view.get_world_poses(clone=True)
    position = np.array(positions, dtype=float, copy=True)
    orientation = np.array(orientations, dtype=float, copy=True)
    velocities = np.array(view.get_velocities(clone=True), dtype=float, copy=True)
    if (position.shape != (1, 3) or orientation.shape != (1, 4)
            or velocities.shape != (1, 6)
            or not all(np.all(np.isfinite(v)) for v in (position, orientation, velocities))
            or np.linalg.norm(orientation[0]) < 1e-9):
        raise ValueError('Invalid single-body Beam physics snapshot')
    return {'position': position[0].tolist(),
            'orientation': (orientation[0] / np.linalg.norm(orientation[0])).tolist(),
            'linear_velocity': velocities[0, :3].tolist(),
            'angular_velocity': velocities[0, 3:].tolist(),
            'linear_speed': float(np.linalg.norm(velocities[0, :3])),
            'angular_speed': float(np.linalg.norm(velocities[0, 3:])),
            'motion_valid': True, 'motion_source': 'live_pair_rigid_view',
            'physics_handle_valid': True, 'pose_frame': 'world'}


class BeamSupportState:
    def _attachment_for(self, object_name, robot_name=None):
        primary = self._attachments.get(object_name)
        if primary is not None and (robot_name is None or primary.get('robot_name') == robot_name):
            return primary
        return getattr(self, '_beam_shared_grasps', {}).get((object_name, robot_name))

    def _all_physical_grasps(self):
        return [*self._attachments.items(),
                *((name, state) for (name, _), state in getattr(self, '_beam_shared_grasps', {}).items())]

    def _store_physical_grasp(self, object_name, state):
        previous = self._attachments.get(object_name)
        if previous and previous['robot_name'] != state['robot_name']:
            if not (state['attach_spec'].get('allow_shared_physical_grasp')
                    and previous['attach_spec'].get('allow_shared_physical_grasp')
                    and previous['mode'] == state['mode'] == 'pure_physical_grasp'):
                raise RuntimeError('A second physical grasp requires explicit shared support')
            self._beam_shared_grasps[(object_name, state['robot_name'])] = state
        else:
            self._attachments[object_name] = state

    def _remove_physical_grasp(self, object_name, robot_name):
        """Remove only this hand; promote the other anchor without recapture."""
        shared = getattr(self, '_beam_shared_grasps', {})
        primary = self._attachments.get(object_name)
        if primary is not None and primary.get('robot_name') == robot_name:
            self._attachments.pop(object_name)
            for key, other in list(shared.items()):
                if key[0] == object_name:
                    self._attachments[object_name] = shared.pop(key)
                    break
        else:
            shared.pop((object_name, robot_name), None)

    def _beam_physics_stamp(self):
        """Read the existing clock, with an epoch for rollback or backend reset.

        This never initializes a simulation/view and never mutates physics. A
        backend-view replacement also starts an epoch even if its new clock
        happens to equal the previously sampled index and time.
        """
        epoch = int(getattr(self, '_beam_physics_epoch', 0))
        try:
            from isaacsim.core.api import SimulationContext
            context = SimulationContext.instance()
            if context is None:
                raise ValueError('No existing SimulationContext')
            if callable(getattr(context, 'is_stopped', None)) and context.is_stopped():
                raise ValueError('SimulationContext is stopped')
            from isaacsim.core.simulation_manager import SimulationManager
            getter = getattr(SimulationManager, 'get_physics_sim_view', None)
            if not callable(getter):
                raise ValueError('No existing physics-view identity reader')
            view = getter()
            if view is None:
                raise ValueError('No existing physics simulation view')
            identity_source = 'simulation_context_and_physics_view'
            raw_index = context.current_time_step_index
            index = int(raw_index)
            time = float(context.current_time)
            dt = float(context.get_physics_dt())
            if (isinstance(raw_index, (bool, np.bool_)) or raw_index != index or index < 0
                    or not math.isfinite(time) or time < 0 or not math.isfinite(dt) or dt <= 0
                    or context.current_time_step_index != raw_index):
                raise ValueError('Invalid or changing physics clock')
            previous = getattr(self, '_beam_last_physics_stamp', None)
            identity = getattr(self, '_beam_physics_identity', None)
            replaced = identity is not None and (identity[0] is not context or identity[1] is not view)
            rolled_back = previous is not None and (index < previous['index'] or time < previous['time'])
            recovered = getattr(self, '_beam_physics_clock_invalid', False)
            dt_changed = previous is not None and not math.isclose(dt, previous['dt'], rel_tol=1e-9, abs_tol=1e-12)
            if previous is not None and not (replaced or rolled_back or dt_changed):
                if index == previous['index'] and time != previous['time']:
                    raise ValueError('Physics time changed without advancing its index')
                if index > previous['index'] and time <= previous['time']:
                    raise ValueError('Physics index advanced without advancing its time')
            if replaced or rolled_back or recovered or dt_changed:
                epoch += 1
            self._beam_physics_epoch = epoch
            # Keep references so object-id reuse cannot hide a context replacement.
            self._beam_physics_identity = (context, view)
            self._beam_physics_clock_invalid = False
            stamp = {'valid': True, 'epoch': epoch, 'index': index, 'time': time, 'dt': dt,
                     'identity_source': identity_source}
            self._beam_last_physics_stamp = dict(stamp)
            return stamp
        except Exception as exc:
            self._beam_physics_clock_invalid = True
            return {'valid': False, 'epoch': epoch, 'reason': f'{type(exc).__name__}: {exc}'}

    def _beam_read_table_support_sample(self, names):
        """Collect contact and body motion between two validated clock reads."""
        from pxr import Usd, UsdGeom
        base = self._resolve_object('fabrica_beam_6')
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render', 'proxy'])
        surfaces = []
        motion_view = None
        for name in names:
            self._resolve_object(name)
            table = self._object_prims[name]
            if table.IsA(UsdGeom.Cube):
                lower, upper = cube_world_bounds(UsdGeom.Cube(table).GetSizeAttr().Get(),
                    UsdGeom.Xformable(table).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
            else:
                bounds = cache.ComputeWorldBound(table).ComputeAlignedRange()
                lower, upper = list(bounds.GetMin()), list(bounds.GetMax())
            observation = self._pair_contact_observation(str(base.unwrap().prim_path), str(table.GetPath()))
            surfaces.append({'object': name, 'lower': lower, 'upper': upper, 'contact': observation})
            if motion_view is None and observation.get('valid'):
                motion_view = self._get_contact_probe(str(base.unwrap().prim_path), str(table.GetPath()))
        snapshot = live_body_snapshot(motion_view)
        if getattr(self, '_beam_exploration_enabled', False):
            # Read COM from this already initialized motion view, between the
            # same two clock reads as actor pose/contact. Never substitute an
            # actor origin or an asynchronous diagnostic record for missing COM.
            from toolkits.factory_dual_franka_assembly.beam_physics_diagnostics import _body_com_snapshot
            snapshot['native_com'] = _body_com_snapshot(motion_view,
                np.asarray([snapshot['position']]), np.asarray([snapshot['orientation']]))
            snapshot['motion_view_id'] = id(motion_view)
            snapshot['motion_body_id'] = str(base.unwrap().prim_path)
            # The contact cache normally owns it; retain a reference explicitly
            # so a later wrapper allocation cannot silently reuse this identity.
            if not hasattr(self, '_beam_exploration_views'):
                self._beam_exploration_views = {}
            self._beam_exploration_views.setdefault(id(motion_view), motion_view)
        corners = itertools.product([-.0762, .0762], [-.00889, .00889], [0., .0127])
        world_corners = [np.asarray(snapshot['position']) + quat_rotate(snapshot['orientation'], p) for p in corners]
        support = combine_support_surfaces(surfaces, world_corners)
        legacy_view = getattr(base.unwrap(), '_rigid_prim_view', None)
        return {'valid': True, **support, **snapshot,
                'legacy_velocity': self._object_velocity_metrics('fabrica_beam_6'),
                'legacy_physics_handle_valid': bool(legacy_view is not None and legacy_view.is_physics_handle_valid()),
                'body_solver_state': [
                    {'path': str(body.GetPath()),
                     'velocity_iterations': body.GetAttribute('physxRigidBody:solverVelocityIterationCount').Get(),
                     'position_iterations': body.GetAttribute('physxRigidBody:solverPositionIterationCount').Get(),
                     'stabilization_threshold': body.GetAttribute('physxRigidBody:stabilizationThreshold').Get()}
                    for body in self._iter_rigid_body_prims(self._object_prims['fabrica_beam_6'])]}

    def _beam_trace_clock(self, event):
        trace = os.environ.get('BEAM_MOTION_TRACE_PATH')
        if trace:
            with open(os.path.join(os.path.dirname(trace), 'table_physics_clock_trace.jsonl'), 'a') as stream:
                stream.write(json.dumps(event, allow_nan=False) + '\n')

    def _beam_table_observation(self, sample_context='controller_or_observation'):
        step = int(self.step_counter)
        before = self._beam_physics_stamp()
        names = None
        try:
            names = self.get_current_phase_spec().get('beam_table_support_objects', ['factory_tabletop_visual'])
            if (not isinstance(names, (list, tuple)) or not names
                    or not all(isinstance(name, str) and name for name in names)):
                raise ValueError('Invalid Beam support object collection')
            # Preserve configured probe/read order and the original first live
            # motion view. Only the cache signature is order independent.
            names = tuple(dict.fromkeys(names))
            key = ((before['epoch'], before['index'], before['time'], before['dt'], tuple(sorted(names)))
                   if before['valid'] else None)
            cached = getattr(self, '_beam_table_sample', None)
            if key is not None and key == getattr(self, '_beam_table_sample_key', None) and cached is not None:
                result = copy.deepcopy(cached)
                result.update(step=step, phase=self.phase, read_context=sample_context, cache_hit=True)
                trace_key = (key, sample_context, step)
                if getattr(self, '_beam_table_last_cache_trace', None) != trace_key:
                    self._beam_table_last_cache_trace = trace_key
                    self._beam_trace_clock({'event': 'cache_read', 'task_step_label': step,
                        'phase': self.phase, 'consumer': sample_context, 'physics_stamp': before,
                        'sample_task_step': result['sample_task_step'], 'sample_context': result['sample_context'],
                        'sample_valid': result['valid'], 'physics_stamp_valid': result['physics_stamp_valid']})
                return result
        except Exception as exc:
            key = None
            before = {**before, 'valid': False, 'reason': f'{type(exc).__name__}: {exc}'}
        sample = {'step': step, 'phase': self.phase, 'sample_task_step': step, 'sample_phase': self.phase,
                  'sample_context': sample_context, 'read_context': sample_context, 'cache_hit': False,
                  'valid': False, 'physics_stamp_valid': False, 'physics_stamp': dict(before),
                  'physics_epoch': before['epoch'], 'support_object_names': list(names or [])}
        if before['valid']:
            sample.update(physics_step_index=before['index'], physics_time=before['time'], physics_dt=before['dt'])
            try:
                sample.update(self._beam_read_table_support_sample(names))
            except Exception as exc:
                sample['error'] = f'{type(exc).__name__}: {exc}'
            after = self._beam_physics_stamp()
            sample['physics_stamp_after'] = dict(after)
            if after != before:
                sample.update(valid=False, motion_valid=False, error='Physics clock changed during Beam sample')
                key = None
            else:
                sample['physics_stamp_valid'] = True
        else:
            sample['error'] = before.get('reason', 'Invalid Beam physical clock')
        # Never expose the cached object to controllers, gates or trace callers.
        self._beam_table_sample = copy.deepcopy(sample)
        self._beam_table_sample_key = key
        self._beam_trace_clock({'event': 'sample', 'task_step_label': step, 'phase': self.phase,
            'sample_context': sample_context, 'consumer': sample_context, 'physics_stamp': before,
            'physics_stamp_after': sample.get('physics_stamp_after'),
            'sample_valid': sample['valid'], 'physics_stamp_valid': sample['physics_stamp_valid'],
            'support_object_names': sample['support_object_names'], 'error': sample.get('error')})
        trace = os.environ.get('BEAM_MOTION_TRACE_PATH')
        if trace and before.get('valid') and before['index'] % 8 == 0:
            with open(os.path.join(os.path.dirname(trace), 'table_support_trace.jsonl'), 'a') as stream:
                stream.write(json.dumps(sample, allow_nan=False) + '\n')
        return copy.deepcopy(sample)

    def _beam_assembly_support_load(self, objects):
        """Measured support-object normal load summed over installed parts.

        Reads only contact probes that already exist (the support-contact
        observers create one per held part and support object), between two
        identical physics-clock reads. Never creates a probe or writes state;
        any missing probe, invalid tensor or clock change makes it invalid.
        """
        before = self._beam_physics_stamp()
        result = {'valid': False, 'objects': list(objects), 'by_part': {}, 'physics_stamp': dict(before)}
        try:
            if before.get('valid') is not True:
                raise ValueError('Assembly load clock invalid')
            names = self.get_current_phase_spec().get('beam_table_support_objects')
            if not isinstance(names, (list, tuple)) or not names:
                raise ValueError('Invalid Beam support object collection')
            dt = self._contact_physics_dt()
            total = 0.0
            for name in objects:
                part_path = str(self._resolve_object(name).unwrap().prim_path)
                part_force = 0.0
                for support in dict.fromkeys(names):
                    support_path = str(self._object_prims[support].GetPath())
                    probe = self._contact_probes.get((part_path, support_path))
                    if (probe is None or not getattr(probe, 'is_valid', lambda: False)()
                            or not probe.is_physics_handle_valid()):
                        raise ValueError(f'No existing support probe for {name}/{support}')
                    matrix = self._tensor_to_numpy(probe.get_contact_force_matrix(dt=dt))
                    if matrix is None or not np.all(np.isfinite(matrix)):
                        raise ValueError(f'Invalid support force matrix for {name}/{support}')
                    part_force += float(np.asarray(matrix, dtype=float).reshape(-1, 3).sum(axis=0)[2])
                result['by_part'][name] = part_force
                total += part_force
            after = self._beam_physics_stamp()
            if after != before:
                raise ValueError('Physics clock changed during assembly load sample')
            result.update(valid=True, vertical_force=total)
        except Exception as exc:
            result['error'] = f'{type(exc).__name__}: {exc}'
        return result

    def _beam_assembly_load_ready(self, advance):
        load = self._beam_assembly_support_load(tuple(advance['assembly_load_objects']))
        low = float(advance['minimum_assembly_vertical_force'])
        load.update(minimum_vertical_force=low,
                    ready=bool(load.get('valid') and low <= load['vertical_force'] <= 40.0))
        self._beam_assembly_load_latest = load
        return load['ready']

    def _beam_motion_grace(self, phase, limit):
        # Check one half-second apart near the deadline. Never reset
        # simulation time, repeat a phase or promote an unfinished action.
        tick = self.phase_step_counter
        if tick >= limit + 720 or not beam_process_recovery(self):
            return False
        key = (self.phase_index, self.phase_entry_step)
        prev = getattr(self, '_beam_deadline_sample', None) or {}
        if prev.get('key') != key:
            prev = {}
        if (tick - limit) % 120 or prev.get('tick') == tick:
            return limit <= tick < prev.get('until', limit)
        skill = phase.get('local_skill') or {}
        release = next(iter(phase.get('detach') or ()), {})
        robot = skill.get('robot') or release.get('robot')
        name = skill.get('object') if skill.get('requires_held_object') else release.get('object')
        if not (name or robot):
            return False
        position, rotation = (self._resolve_object(name).get_pose() if name else self._get_robot_task_pose(robot))
        opening = self._gripper_normalized_openness(robot) if phase.get('attach') or release else None
        stamp = self._beam_physics_stamp()
        if not (stamp.get('valid') and position is not None and rotation is not None
                and np.isfinite(position).all() and np.isfinite(rotation).all()):
            return False
        sample = self._beam_deadline_sample = dict(key=key, tick=tick, position=np.array(position),
            rotation=np.array(rotation), opening=opening, epoch=stamp['epoch'], index=stamp['index'], until=limit)
        if (tick < limit or prev.get('tick') != tick-120 or prev['epoch'] != stamp['epoch']
                or prev['index'] + 120 != stamp['index']):
            return False
        dp, da = pose_error(position, rotation, prev['position'], prev['rotation'])
        active = dp >= .00025 or da >= .004
        if opening is not None and prev['opening'] is not None:
            active = active or abs(opening - prev['opening']) >= .005
        window = getattr(self, '_beam_joint_stability', None) or {}
        if (window.get('key') or ())[:2] == key and window.get('count', 0):
            active = True
        if active:
            sample['until'] = tick + 120
        return bool(active)

    def _beam_stationary_span(self, robot, name, start):
        # A freed arm may only substitute for static bracing. Require the
        # original release to follow, with no intervening carrying motion.
        for i in range(start, len(self.phase_specs)):
            stage = self.phase_specs[i]
            if not (stage.get('beam_coordinated') and stage.get('beam_require_table_support')):
                break
            if any(a.get('object') == name and a.get('robot') == robot for a in stage.get('detach', ())):
                return i - 1 if i > start else None
            hold = (stage.get('local_skills') or {}).get(robot) or {}
            if not (hold.get('object') == name and hold.get('hold_previous_grasp_command')
                    and hold.get('requires_held_object') and name[-1] in stage.get('beam_installed_parts', ())):
                break
        return None

    def _beam_unloaded_entry_release(self, name, state):
        # A newly unloaded part can settle under gravity. Never keep a
        # fictitious grip or advance past a handover or another manipulation.
        if (not beam_process_recovery(self) or state.get('mode') != 'pure_physical_grasp'
                or not (state.get('attach_spec') or {}).get('continuous_physics')
                or state.get('current_contact_step') != self.step_counter):
            return None
        phase = self.get_current_phase_spec()
        skill = phase.get('local_skill') or {}
        robot = state['robot_name']
        validation = state.get('last_hold_validation') or {}
        # A one-pad contact may be kept alive temporarily for pickup
        # recovery. At insertion it must not mask a real seated interface.
        weak = (state.get('beam_weak_pending') and validation.get('valid')
                and not validation.get('contact_ready') and skill.get('object') == name)
        if (validation.get('step') != self.step_counter
                or (not weak and 'contact_missing' not in validation.get('reasons', ()))
                or set(validation['reasons']) - {'contact_missing', 'position_slip', 'orientation_slip'}):
            return None
        fingers = (state.get('current_contact_metrics') or {})
        forces = []
        for side in ('left_finger', 'right_finger'):
            pad = fingers.get(side) or {}
            force = pad.get('force')
            if not (pad.get('force_probe_valid') and force is not None and math.isfinite(force) and force >= 0.):
                return None
            forces.append(force)
        # A single pad pressing a fitted part is no longer a pinch.
        if min(forces) >= .1:
            return None
        if robot in (phase.get('local_skills') or {}):
            end = self._beam_stationary_span(robot, name, self.phase_index)
            stamp = self._beam_physics_stamp()
            if end is not None and stamp.get('valid') and self._beam_supports_brace(name, state, stamp):
                return dict(start=self.phase_index, end=end, robot=robot, name=name)
            return None
        if (skill.get('object') != name or skill.get('robot') != robot or not skill.get('requires_held_object')
                or any(key == name and grip is not state for key, grip in self._all_physical_grasps())):
            return None
        suffixes = ('_physical_hold_check', '_restore_gravity', '_clear_support_filters')
        prefix = phase['name'].rsplit('_insert_', 1)[0]
        final = None
        if '_insert_' not in phase['name']:
            # A slip can also occur between the last insertion and opening.
            for offset, suffix in enumerate(suffixes, 1):
                if not phase['name'].endswith(suffix) or self.phase_index < offset:
                    continue
                prefix = phase['name'][:-len(suffix)]
                prev = self.phase_specs[self.phase_index - offset]
                final = prev.get('local_skill') or {}
                if (prev['name'] != prefix + '_insert_09' or not final.get('beam_seated_detection')
                        or final.get('object') != name or final.get('robot') != robot):
                    return None
                break
            else:
                return None
        # An object that slid in the fingers may be physically ahead of
        # the requested waypoint. Follow only this insertion and its pauses.
        for i in range(self.phase_index, min(self.phase_index + 14, len(self.phase_specs))):
            stage = self.phase_specs[i]
            if not stage.get('beam_coordinated'):
                break
            if not stage['name'].startswith(prefix + '_'):
                # This post normally stays in the donor hand as the other
                # hand leaves the base and comes back to take the post.
                if (final and final.get('beam_column_feature') and stage['name'].endswith('_switch_release')
                        and self._beam_seated_rotation(name, gravity=True, entry_skill=final, settling=True)):
                    end = self._beam_stationary_span(robot, name, i)
                    if end is not None and any(a.get('object') == name and a.get('robot') != robot
                                               for a in self.phase_specs[end].get('attach', ())):
                        return dict(start=self.phase_index, switch=i, end=end, robot=robot,
                                    name=name, feature_skill=final)
                break
            action = stage.get('local_skill') or {}
            if stage.get('attach') or stage.get('lock'):
                break
            if stage.get('detach'):
                if (final and stage['name'] == prefix + '_release' and stage.get('beam_release_fixed_command')
                        and stage.get('gripper_commands', {}).get(robot) == 'open'
                        and len(stage['detach']) == 1 and stage['detach'][0].get('object') == name
                        and stage['detach'][0].get('robot') == robot):
                    if self._beam_seated_rotation(name, gravity=True, entry_skill=final):
                        return i
                    if self._beam_seated_rotation(name, gravity=True, entry_skill=final, settling=True):
                        # Open in place, remove the lost grasp and wait for
                        # measured seating before the ordinary release stage.
                        return dict(start=self.phase_index, switch=i, end=i-1, robot=robot,
                                    name=name, feature_skill=final, gravity_release=True)
                break
            if stage['name'].startswith(prefix + '_insert_'):
                if action.get('object') != name or action.get('robot') != robot:
                    break
                if action.get('beam_seated_detection'):
                    final = action
            elif stage['name'][len(prefix):] not in ('_physical_hold_check', '_restore_gravity', '_clear_support_filters'):
                break
        return None

    def _beam_seated_rotation(self, name, *, landing=False, gravity=False, guided_entry=False,
                              entry_skill=None, settling=False, released=False):
        """A small turn in the fingers is tolerable on a fitted, supported part."""
        ph = self.get_current_phase_spec() or {}
        if (not ph.get('beam_require_table_support') or name in self._locked_targets
                or not getattr(self, '_object_collision_enabled', {}).get(name, True)):
            return False
        skill = entry_skill if entry_skill is not None else (ph.get('local_skill') or {})
        if not (skill.get('object') == name and skill.get('beam_seated_detection')):
            if name[-1] not in ph.get('beam_installed_parts', ()):
                return False
            skill = next((s for p in self.phase_specs for s in [p.get('local_skill') or {}]
                          if s.get('object') == name and s.get('beam_seated_detection')), {})
        fit = skill.get('beam_column_feature') or skill.get('beam_mating_feature')
        if not fit:
            return False
        stamp = self._beam_physics_stamp()
        if not stamp.get('valid'):
            return False
        table = self._beam_table_observation(sample_context='post_physics_gate')
        post = fit['post']
        def fresh(x):
            return (x.get('valid') and x.get('motion_valid') and physics_sample_token(x)
                    == (stamp['epoch'], stamp['index']))
        if not fresh(table):
            return False
        if gravity:
            # Use the live body poses sampled by the interface watchdog.
            # A part guided into its socket need not bear any load yet.
            if (not beam_process_recovery(self) or (entry_skill is None and ph.get('local_skill') is not skill)
                    or not self._attachment_for(name, skill['robot'])
                    or not getattr(self, '_object_collision_enabled', {}).get(post, True)):
                return False
            def live(body):
                position, orientation = self._resolve_object(body).get_pose()
                return dict(position=position, orientation=orientation)
            part = live(name)
            support = table if post == 'fabrica_beam_6' else live(post)
        else:
            part = self._beam_object_pose_sample(name)
            support = table if post == 'fabrica_beam_6' else self._beam_object_pose_sample(post)
            if not (fresh(part) and fresh(support)):
                return False
        goal = self.target_poses[skill['target_object_target']]
        pos, rot = pose_error(part['position'], part['orientation'], goal['position'], goal['orientation'])
        def point(x):
            return np.asarray(x['position']) + quat_rotate(x['orientation'], fit['point'])
        delta = point(part) - point(support)
        if released or (entry_skill is not None and (rot > .10 or pos > .008)):
            # Judge a loaded slot by its physical interface. An offset
            # origin can swing several mm with a small turn in the pads.
            relative = pose_error(part['position'], part['orientation'],
                                  support['position'], support['orientation'])[1]
            return bool(beam_process_recovery(self) and pos <= .015 and rot <= .16 and relative <= .085
                        and abs(delta[2]) <= .001 and np.linalg.norm(delta[:2]) <= .00075
                        and -.001 <= table['bottom_gap'] <= .0015 and table['vertical_force'] >= .25
                        and self._beam_fitted_load(name, post, stamp))
        if gravity:
            relative = pose_error(part['position'], part['orientation'],
                                  support['position'], support['orientation'])[1]
            if guided_entry:
                # The previous waypoint has already centred the slot.
                # Stop short of contact while it is straight and deeply engaged.
                centred = (.00025 <= delta[2] <= .00125 and np.linalg.norm(delta[:2]) <= .00025
                           and relative <= fit['tilt_limit_rad'] and pos <= .00225 and rot <= .025)
                # Stop after a short settling interval instead of pushing
                # the held post sideways while trying to remove the last gap.
                guided = (self.phase_step_counter >= 16 and -.0005 <= delta[2] <= .0015
                          and np.linalg.norm(delta[:2]) <= .00045 and relative <= .035
                          and pos <= .004 and rot <= .065)
                if not (skill.get('beam_mating_feature') and (centred or guided)):
                    return False
            # A deeper fall can only start a hands-off wait, never
            # finish the stage. Actual support is checked again every tick.
            waiting = settling and entry_skill is not None
            limit = (.60 if waiting else .25) * fit['depth']
            if entry_skill is None and delta[2] > .00055 and skill.get('beam_column_feature'):
                # A receiver that closes before we open will pin this height.
                # Guide that post into the socket while it can still move.
                for stage in self.phase_specs[self.phase_index + 1:]:
                    if any(a.get('object') == name and a.get('robot') != skill['robot']
                           for a in stage.get('attach', ())):
                        limit = .00055
                        break
                    if any(a.get('object') == name and a.get('robot') == skill['robot']
                           for a in stage.get('detach', ())):
                        break
            supported = .25 <= table['vertical_force']
            if waiting and not supported:
                prior = getattr(self, '_beam_support_watchdog_sample', None) or {}
                supported = (physics_sample_token(prior) == (stamp['epoch'], stamp['index'] - 1)
                             and prior.get('valid') and prior['vertical_force'] >= .5)
            return bool(pos <= .008 and rot <= .10 and relative <= .08
                and -.001 <= delta[2] <= limit and np.linalg.norm(delta[:2]) <= .001
                and supported and -.001 <= table['bottom_gap'] <= .0015
                and self._beam_physics_stamp() == stamp)
        if entry_skill is not None:
            # Unloaded handover only. A fitted interface can move slightly
            # relative to its nominal world goal while the post settles.
            return bool(pos <= .008 and rot <= .10 and abs(delta[2]) <= .001
                and np.linalg.norm(delta[:2]) <= .001 and table['vertical_force'] >= .25
                and -.001 <= table['bottom_gap'] <= .0015 and self._beam_fitted_load(name, post, stamp))
        if landing:
            residual = np.asarray(part['position']) - goal['position']
            if not (pos <= .00225 and (skill.get('beam_column_feature') or rot <= .04)
                    and abs(residual[2]) <= .001
                    and np.linalg.norm(residual[:2]) <= .002 and abs(delta[2]) <= .00055
                    and np.linalg.norm(delta[:2]) <= .00055):
                return False
        if not (pos <= .003 and rot <= .045 and abs(delta[2]) <= .001
                and np.linalg.norm(delta[:2]) <= .001 and .5 <= table['vertical_force'] <= 40.
                and -.001 <= table['bottom_gap'] <= .0015):
            return False
        return self._beam_fitted_load(name, post, stamp)

    def _beam_wait_for_post(self):
        # Wait for a short physical window before releasing the base.
        # Contact can flicker as the load shifts from the socket to the table.
        hold = getattr(self, '_beam_unloaded_donor', None)
        if not hold or self.phase_index != hold['start']:
            return False
        stamp = self._beam_physics_stamp()
        if not stamp.get('valid'):
            hold.pop('token', None)
            return True
        token = stamp['epoch'], stamp['index']
        window = hold.setdefault('support', [])
        if token != hold.get('token'):
            if hold.get('token') != (token[0], token[1] - 1):
                window.clear()
            hold['token'] = token
            window.append(self._beam_seated_rotation(hold['name'], entry_skill=hold['feature_skill']))
            del window[:-12]
        return not (len(window) == 12 and window[-1] and sum(window) >= 9)

    def _beam_supports_brace(self, name, state, stamp):
        # A stationary hand bounds a seated part even when load transfers
        # to the socket. This cannot establish a grasp or qualify a lift.
        ph = self.get_current_phase_spec() or {}
        holder = (ph.get('local_skills') or {}).get(state['robot_name']) or {}
        if not (ph.get('beam_require_table_support') and holder.get('hold_previous_grasp_command')
                and holder.get('object') == name and holder.get('requires_held_object')
                and name in ('fabrica_beam_6', 'fabrica_beam_3', 'fabrica_beam_2')
                and name[-1] in ph.get('beam_installed_parts', ())) or name in self._locked_targets:
            return False
        base = 'fabrica_beam_6'
        token = stamp['epoch'], stamp['index']
        table = self._beam_table_observation(sample_context='post_physics_gate')
        if not (table.get('valid') and table.get('motion_valid') and physics_sample_token(table) == token
                and .5 <= table['vertical_force'] <= 40. and -.001 <= table['bottom_gap'] <= .0015
                and all(getattr(self, '_object_collision_enabled', {}).get(k, True) for k in (base, name))):
            return False
        if name == base:
            return True
        part = self._beam_object_pose_sample(name)
        if not (part.get('valid') and part.get('motion_valid') and physics_sample_token(part) == token):
            return False
        pe, ae = pose_error(part['position'], part['orientation'], table['position'], table['orientation'])
        if not ((pe <= .003 and ae <= .05)
                or (beam_process_recovery(self) and pe <= .008 and ae <= .10)):
            return False
        return self._beam_fitted_load(name, base, stamp)

    def _beam_fitted_load(self, name, base, stamp):
        pair = self._pair_contact_observation(str(self._resolve_object(name).unwrap().prim_path),
                                              str(self._resolve_object(base).unwrap().prim_path))
        if not (pair.get('valid') and 0. <= pair['force'] <= 40.):
            return False
        if pair['force_world'][2] >= .1:
            return self._beam_physics_stamp() == stamp
        # A fitted post can also rest directly on the table through its socket.
        if base != 'fabrica_beam_6':
            return False
        load = self._beam_assembly_support_load((name,))
        return bool(load.get('valid') and load['physics_stamp'] == stamp and .1 <= load['vertical_force'] <= 40.)

    def _beam_braced_seat(self, advance, state, sample, consecutive, grasp):
        # The gripper still carries part of the load. Keep the force target
        # in the controller. Judge support over a real, stationary interval.
        if not consecutive:
            state.pop('braced_seat', None)
        gate = state.setdefault('braced_seat', {})
        force = sample['vertical_force']
        target = self.target_poses['part_6_assembled']
        if not (grasp and grasp.get('mode') == 'pure_physical_grasp'
                and sample.get('motion_valid') and math.isfinite(force) and force >= 0.
                and -.0005 <= sample['bottom_gap'] <= .0005
                and abs(sample['position'][2] - target['position'][2]) <= .0005):
            gate.clear()
            return False
        position, rotation = pose_error(sample['position'], sample['orientation'],
                                        target['position'], target['orientation'])
        if not (position <= .003 and rotation <= .04 and staged_pose_ready(sample, gate,
                position_limit=advance['position_drift_tolerance'],
                orientation_limit=advance['orientation_drift_tolerance'])):
            gate.clear()
            return False
        minimum = float(advance['minimum_vertical_force'])
        window = max(1, int(advance['stable_steps']))
        loads = gate.setdefault('loads', [])
        # Limit the credit of a contact impulse. A stationary but suspended
        # base cannot qualify, even if the last sample alone looks good.
        loads.append(min(force, 2. * minimum))
        del loads[:-window]
        return (len(loads) == window and force >= .25
                and math.fsum(loads) >= window * .5 * minimum
                and sum(f >= .1 for f in loads) >= .5 * window
                and math.fsum(loads[-12:]) >= .5 * min(len(loads), 12))

    def _beam_table_supported(self, advance):
        sample = self._beam_table_observation(sample_context='post_physics_gate')
        key = (self.phase_index, self.phase_entry_step, tuple(sorted(sample.get('support_object_names', []))))
        state = getattr(self, '_beam_support_stability', None)
        if state is None or state['key'] != key:
            state = self._beam_support_stability = {'key': key, 'last_token': None, 'sample': None, 'count': 0}
        token = physics_sample_token(sample)
        if token is None or not sample.get('valid'):
            state.update(last_token=None, sample=None, count=0)
            return self._beam_exploration_seat(sample, False) if (
                getattr(self, '_beam_exploration_enabled', False) and self.phase == 'base_6_set_down') else False
        if token != state['last_token']:
            consecutive = physics_samples_consecutive(state['sample'], sample)
            ready = table_support_ready(sample, float(advance.get('minimum_vertical_force', 1.962)))
            legacy_ready = ready
            if 'legacy_minimum_vertical_force' in advance:
                # Diagnostic score keeps the original base-only threshold.
                legacy_ready = table_support_ready(sample, float(advance['legacy_minimum_vertical_force']))
            mode = advance.get('verification_mode', 'legacy')
            if not consecutive:
                state.pop('staged_pose_anchor', None)
            if mode == 'active_support':
                physical_grasp = self._attachment_for('fabrica_beam_6')
                state['braced_ready'] = bool(self.phase == 'base_6_set_down' and beam_process_recovery(self)
                    and self._beam_braced_seat(advance, state, sample, consecutive, physical_grasp))
                ready = bool(physical_grasp and physical_grasp.get('mode') == 'pure_physical_grasp'
                    and sample.get('valid') and sample.get('motion_valid')
                    and float(advance.get('minimum_vertical_force', 1.962)) <= sample['vertical_force'] <= 40.
                    and -.0005 <= sample['bottom_gap'] <= .001)
                ready = ready and staged_pose_ready(sample, state,
                    position_limit=advance['position_drift_tolerance'],
                    orientation_limit=advance['orientation_drift_tolerance'])
                if not ready:
                    state.pop('staged_pose_anchor', None)
            elif mode == 'unloaded':
                ready = table_support_ready(sample, float(advance.get('minimum_vertical_force', 1.962)),
                    linear_limit=advance['linear_velocity_threshold'],
                    angular_limit=advance['angular_velocity_threshold'])
                if advance.get('unloaded_pose_window_acceptance') and self._beam_final_pose_enabled():
                    # The common five-body pose window owns motion qualification.
                    # Keep the measured load/gap checks here and raw speeds intact.
                    ready = bool(sample.get('valid') and sample.get('motion_valid')
                        and float(advance.get('minimum_vertical_force', 1.962)) <= sample['vertical_force'] <= 40.
                        and -.0005 <= sample['bottom_gap'] <= .001)
                    if advance.get('assembly_load_objects') is not None:
                        raw_load = self._beam_assembly_load_ready(advance)
                        if advance.get('beam_load_window'):
                            history = state.setdefault('loads', [])
                            if not consecutive:
                                history.clear()
                            load = self._beam_assembly_load_latest
                            stamp = load.get('physics_stamp') or {}
                            if not (load.get('valid') and stamp.get('valid') and sample.get('motion_valid')
                                    and (stamp.get('epoch'), stamp.get('index')) == token
                                    and stamp.get('time') == sample['physics_time'] and stamp.get('dt') == sample['physics_dt']
                                    and -.0005 <= sample['bottom_gap'] <= .001):
                                history.clear()
                                ready = False
                            else:
                                ready = beam_load_window(history, sample['vertical_force'], load['vertical_force'],
                                    advance['minimum_vertical_force'], advance['minimum_assembly_vertical_force'])
                        else:
                            ready = bool(raw_load and ready)
                elif advance.get('assembly_load_objects') is not None:
                    # The installed-assembly scope is defined only for the
                    # final pose-window verification; fail closed elsewhere.
                    ready = False
            elif mode != 'legacy':
                raise ValueError('Unknown Beam support verification mode')
            state['legacy_count'] = ((state.get('legacy_count', 0) if consecutive else 0) + 1
                                     if legacy_ready else 0)
            state['legacy_max_count'] = max(state.get('legacy_max_count', 0), state['legacy_count'])
            state['count'] = (state['count'] if consecutive else 0) + 1 if ready else 0
            state['last_token'] = token
            state['sample'] = copy.deepcopy(sample)
            self._beam_trace_clock({'event': 'support_gate', 'task_step_label': int(self.step_counter),
                'consumer': 'post_physics_gate',
                'phase': self.phase, 'physics_epoch': token[0], 'physics_step_index': token[1],
                'physics_time': sample['physics_time'], 'physics_dt': sample['physics_dt'],
                'sample_task_step': sample.get('sample_task_step'), 'sample_context': sample.get('sample_context'),
                'cache_hit': sample.get('cache_hit'), 'ready': ready,
                'consecutive': consecutive, 'stable_count': state['count'],
                'verification_mode': mode, 'legacy_ready': legacy_ready,
                'legacy_stable_count': state['legacy_count']})
        elif state['sample']['physics_time'] != sample['physics_time']:
            state.update(last_token=None, sample=None, count=0)
            return self._beam_exploration_seat(sample, False) if (
                getattr(self, '_beam_exploration_enabled', False) and self.phase == 'base_6_set_down') else False
        original_ready = state['count'] >= max(int(advance.get('stable_steps', 96)), 1)
        if state.get('braced_ready') and advance.get('verification_mode') == 'active_support':
            return True
        if getattr(self, '_beam_exploration_enabled', False) and self.phase == 'base_6_set_down':
            return self._beam_exploration_seat(sample, original_ready)
        if self._beam_continuing_final():
            pose = self._beam_phase_pose_result('fabrica_beam_6', sample)
            ready = bool(pose.get('ready') and sample.get('valid')
                and float(advance.get('minimum_vertical_force', 1.962)) <= sample['vertical_force'] <= 40.
                and -.0005 <= sample['bottom_gap'] <= .001)
            self._beam_exploration_record('final_support_gate', sample,
                {'mode': 'qualifying', 'ready': ready, 'original_ready': original_ready,
                 'formal_success': False}, pose)
            return ready
        return original_ready

    def _beam_staged_objects_stable(self, advance):
        """One shared fixed-reference window, reset on any failed member.

        This opt-in mirrors Plumbers' group settle reset semantics. Raw
        velocities are retained even when a separately selected pose-window
        criterion is used. No body state or grasp reference is written.
        """
        if not advance.get('common_pose_window'):
            return self._beam_legacy_staged_objects_stable(advance)
        names = tuple(advance['objects'])
        key = (self.phase_index, self.phase_entry_step, names)
        state = getattr(self, '_beam_common_pose_state', None)
        if state is None or state['key'] != key:
            state = self._beam_common_pose_state = dict(key=key, sample=None, anchors={}, ready=False)
        samples = {name: self._beam_object_pose_sample(name) for name in names}
        tokens = [physics_sample_token(samples[name]) for name in names]
        valid = bool(names and tokens[0] is not None and all(t == tokens[0] for t in tokens)
                     and all(s.get('valid') and s.get('motion_valid') for s in samples.values()))
        previous = state['sample']
        if not valid:
            state.update(sample=None, anchors={}, ready=False)
            return False
        first = samples[names[0]]
        if previous is not None and physics_sample_token(previous) == tokens[0]:
            return state['ready']
        if not physics_samples_consecutive(previous, first):
            state['anchors'] = {}
        state['sample'] = copy.deepcopy(first)
        ready = raw_ready = legacy_raw_ready = True
        details = {}
        position_limit = advance['position_drift_tolerance']
        orientation_limit = advance['orientation_drift_tolerance']
        if (advance.get('beam_release_settle') and not advance.get('require_unloaded')
                and self.phase_step_counter >= 240):
            position_limit, orientation_limit = ((.0025, .035) if beam_process_recovery(self)
                                                 else (.001, .0175))
        for name, sample in samples.items():
            pose_ready = staged_pose_ready(sample, state['anchors'].setdefault(name, {}),
                position_limit=position_limit, orientation_limit=orientation_limit)
            raw = (sample['linear_speed'] <= advance.get('linear_velocity_threshold', .01)
                   and sample['angular_speed'] <= advance.get('angular_velocity_threshold', .1))
            legacy_raw = sample['linear_speed'] <= .002 and sample['angular_speed'] <= .02
            if advance.get('require_unloaded'):
                dynamic = (self._attachment_for(name) is None
                    and name not in self._locked_targets
                    and getattr(self, '_object_collision_enabled', {}).get(name, True))
                pose_ready = bool(pose_ready and dynamic)
                if not advance.get('unloaded_pose_window_acceptance', False):
                    pose_ready = bool(pose_ready and raw)
            ready = bool(ready and pose_ready)
            raw_ready = bool(raw_ready and raw)
            legacy_raw_ready = bool(legacy_raw_ready and legacy_raw)
            details[name] = dict(ready=pose_ready, raw_static=raw, legacy_raw_static=legacy_raw,
                linear_speed=sample['linear_speed'], angular_speed=sample['angular_speed'],
                position=sample['position'], orientation=sample['orientation'])
            anchor = state['anchors'].get(name, {}).get('staged_pose_anchor')
            if anchor is not None:
                distance, angle = pose_error(sample['position'], sample['orientation'], *anchor)
                details[name].update(position_drift=float(distance), orientation_drift=float(angle),
                    reference_position=anchor[0].tolist(), reference_orientation=anchor[1].tolist())
        if not ready:
            state['anchors'] = {}
        state['ready'] = ready
        self._beam_staged_motion_latest = dict(phase=self.phase, step=int(self.step_counter),
            ready=ready, raw_static=raw_ready, legacy_raw_static=legacy_raw_ready, common_pose_window=True,
            unloaded_pose_window_acceptance=bool(advance.get('unloaded_pose_window_acceptance')),
            objects=details)
        return ready

    def _beam_final_pose_enabled(self):
        phases = getattr(self, 'phase_specs', [])
        return bool(phases and self.phase_index == len(phases)-1
            and phases[-1].get('name') == 'beam_final_unloaded_verification'
            and phases[-1].get('beam_final_pose_acceptance') is True)

    def _beam_completed_pose_window(self):
        """Report the verified terminal step after leaving the live phase."""
        if not (getattr(self, 'success', False) and getattr(self, 'phase', '') == 'complete'
                and not getattr(self, 'failed', False) and not self.policy_evaluation_mode
                and self.phase_specs and self.phase_index == len(self.phase_specs)
                and self.phase_specs[-1].get('beam_final_pose_acceptance')):
            return False
        history = self.phase_transition_history
        last = history[-1] if history else {}
        evidence = getattr(self, '_beam_final_pose_evidence', None) or {}
        return bool(last.get('from_phase') == 'beam_final_unloaded_verification'
            and last.get('to_phase') == 'complete' and last.get('reason') == 'success-criteria-met'
            and last.get('status') == 'success' and evidence.get('qualified')
            and evidence.get('count') == evidence.get('required_steps') == 240
            and evidence.get('motion', {}).get('step') == last['step_counter'])

    def _beam_final_pose_qualified(self):
        if not self._beam_final_pose_enabled():
            return False
        evidence = getattr(self, '_beam_final_pose_evidence', {})
        stamp = self._beam_physics_stamp()
        return bool(stamp.get('valid') and evidence.get('qualified')
            and evidence.get('phase_entry_step') == self.phase_entry_step
            and evidence.get('physics_token') == [stamp['epoch'], stamp['index']]
            and evidence.get('physics_time') == stamp['time'])

    def _beam_record_final_pose_window(self, advance, sample, state, ready):
        if not self._beam_final_pose_enabled():
            return
        token = physics_sample_token(sample)
        evidence = dict(mode='fixed_reference_pose_window', phase_entry_step=self.phase_entry_step,
            physics_token=list(token) if token is not None else None,
            physics_time=sample.get('physics_time'), ready=bool(ready),
            count=state['count'], required_steps=int(advance['physics_stable_steps']),
            qualified=bool(ready and state['count'] >= int(advance['physics_stable_steps'])),
            motion=copy.deepcopy(getattr(self, '_beam_staged_motion_latest', {})),
            support={k: sample.get(k) for k in ('valid','vertical_force','bottom_gap','linear_speed','angular_speed')})
        if getattr(self, '_beam_assembly_load_latest', None) is not None:
            evidence['assembly_load'] = copy.deepcopy(self._beam_assembly_load_latest)
        self._beam_final_pose_evidence = evidence
        path = os.environ.get('BEAM_FINAL_POSE_TRACE_PATH')
        identity = (token, state['count'], bool(ready))
        if path and getattr(self, '_beam_last_final_pose_trace', None) != identity:
            with open(path, 'a') as stream:
                stream.write(json.dumps(evidence, allow_nan=False)+'\n')
            self._beam_last_final_pose_trace = identity

    def _beam_legacy_staged_objects_stable(self, advance):
        """Supported poses or fully released rest, with original raw scores retained."""
        key = (self.phase_index, self.phase_entry_step, tuple(advance['objects']))
        all_states = getattr(self, '_beam_staged_motion_states', None)
        if all_states is None:
            all_states = self._beam_staged_motion_states = {}
        states = all_states.setdefault(key, {})
        ready, legacy_ready, details = True, True, {}
        for name in advance['objects']:
            sample = self._beam_object_pose_sample(name)
            state = states.setdefault(name, {})
            token = physics_sample_token(sample)
            previous = state.get('sample')
            if token is None or not sample.get('valid') or not sample.get('motion_valid'):
                state.clear()
                details[name] = dict(valid=False)
                ready = legacy_ready = False
                continue
            if previous is not None and physics_sample_token(previous) == token:
                body_ready = state.get('ready', False)
            else:
                if not physics_samples_consecutive(previous, sample):
                    state.pop('staged_pose_anchor', None)
                body_ready = staged_pose_ready(sample, state,
                    position_limit=advance['position_drift_tolerance'],
                    orientation_limit=advance['orientation_drift_tolerance'])
                state.update(sample=copy.deepcopy(sample), ready=body_ready)
            strict = sample['linear_speed'] <= .002 and sample['angular_speed'] <= .02
            if advance.get('require_unloaded'):
                body_ready = bool(body_ready and self._attachment_for(name) is None
                    and name not in self._locked_targets
                    and sample['linear_speed'] <= advance['linear_velocity_threshold']
                    and sample['angular_speed'] <= advance['angular_velocity_threshold'])
            ready = bool(ready and body_ready)
            legacy_ready = bool(legacy_ready and strict)
            details[name] = dict(ready=body_ready, legacy_raw_static=strict,
                                 linear_speed=sample['linear_speed'], angular_speed=sample['angular_speed'])
        self._beam_staged_motion_latest = dict(phase=self.phase, step=int(self.step_counter),
            ready=ready, legacy_raw_static=legacy_ready, objects=details)
        return ready

    def _beam_continuing_final(self):
        return bool(getattr(self, '_beam_exploration_enabled', False)
            and getattr(self, '_beam_exploration_state', {}).get('continue_after_first_insertion')
            and self.phase == 'beam_final_unloaded_verification')

    def _beam_continuing_stability(self):
        return bool(getattr(self, '_beam_exploration_enabled', False)
            and getattr(self, '_beam_exploration_state', {}).get('continue_after_first_insertion')
            and getattr(self, '_beam_exploration_state', {}).get('anchor')
            and (self.phase.endswith('_release')
                 or self.phase == 'beam_final_unloaded_verification'))

    def _beam_phase_pose_result(self, name, sample, *, linear=.002, angular=.02):
        """Reuse the existing actor/COM windows on one stationary phase/body."""
        from toolkits.factory_dual_franka_assembly.beam_pose_stability import PoseStabilityTracker
        key = (self.phase_index, self.phase_entry_step, name, linear, angular)
        trackers = getattr(self, '_beam_phase_pose_trackers', None)
        if trackers is None:
            trackers = self._beam_phase_pose_trackers = {}
        if key not in trackers:
            trackers[key] = PoseStabilityTracker(linear_speed_limit=linear, angular_speed_limit=angular)
        tracker = trackers[key]
        com = sample.get('native_com', {})
        positions = com.get('world_positions', []) if com.get('valid') else []
        return tracker.observe(sample, com_position=positions[0] if positions else None,
            body_id=sample.get('motion_body_id'), view_id=sample.get('motion_view_id'),
            anchor_eligible=bool(sample.get('valid') and sample.get('motion_valid')))

    def _beam_object_pose_sample(self, name):
        """Copy only an already initialized contact view; never create one here."""
        if name == 'fabrica_beam_6':
            return self._beam_table_observation(sample_context='exploration_final_static')
        from toolkits.factory_dual_franka_assembly.beam_physics_diagnostics import _body_com_snapshot
        before = self._beam_physics_stamp()
        result = {'valid': False, 'motion_valid': False, 'physics_stamp_valid': False}
        try:
            if before.get('valid') is not True:
                raise ValueError('Final pose clock invalid')
            path = str(self._object_prims[name].GetPath())
            cache = getattr(self, '_beam_final_motion_views', None)
            if cache is None:
                cache = self._beam_final_motion_views = {}
            view = cache.get(path)
            if view is None:
                views = [v for (source, _), v in self._contact_probes.items()
                    if source == path and v.is_physics_handle_valid()]
                if not views:
                    raise ValueError('No existing live final-part contact view: ' + name)
                view = cache[path] = views[0]
            result.update(live_body_snapshot(view))
            result['native_com'] = _body_com_snapshot(view,
                np.asarray([result['position']]), np.asarray([result['orientation']]))
            result.update(valid=True, motion_body_id=path, motion_view_id=id(view),
                physics_stamp_valid=True, physics_epoch=before['epoch'],
                physics_step_index=before['index'], physics_time=before['time'], physics_dt=before['dt'])
            if self._beam_physics_stamp() != before:
                raise ValueError('Final pose sample changed clock while reading')
        except Exception as exc:
            result.update(valid=False, motion_valid=False, physics_stamp_valid=False,
                error=f'{type(exc).__name__}: {exc}')
        return result

    def _beam_pose_objects_static(self, object_specs, *, linear_threshold, angular_threshold):
        ready, original_ready, results = True, True, {}
        for spec in self._as_list(object_specs):
            name = self._extract_object_name(spec)
            settings = spec if isinstance(spec, dict) else {}
            linear = float(settings.get('linear_velocity_threshold', linear_threshold))
            angular = float(settings.get('angular_velocity_threshold', angular_threshold))
            raw = self._object_velocity_metrics(name, linear_threshold=linear, angular_threshold=angular)
            original_ready = bool(original_ready and raw.get('valid') and raw.get('is_static'))
            sample = self._beam_object_pose_sample(name)
            pose = self._beam_phase_pose_result(name, sample, linear=linear, angular=angular)
            ready = bool(ready and pose.get('ready'))
            results[name] = {'sample': sample, 'pose': pose, 'original': raw}
        self._beam_exploration_record('phase_objects_static', None,
            {'mode': 'qualifying', 'ready': ready, 'original_ready': original_ready,
             'formal_success': False, 'objects': results})
        return ready

    def _beam_exploration_record(self, event, sample, decision, pose_result=None):
        self._beam_exploration_last_decision = copy.deepcopy(decision)
        path = os.environ.get('BEAM_EXPLORATION_TRACE_PATH')
        if not path and os.environ.get('BEAM_MOTION_TRACE_PATH'):
            path = os.path.join(os.path.dirname(os.environ['BEAM_MOTION_TRACE_PATH']), 'exploration_trace.jsonl')
        if path:
            record = {'event': event, 'task_step_label': int(self.step_counter),
                      'phase': self.phase, 'sample': sample, 'decision': decision,
                      'pose_result': pose_result, 'formal_success': False}
            with open(path, 'a') as stream:
                stream.write(json.dumps(record, allow_nan=False) + '\n')

    def _beam_exploration_seat(self, sample, original_ready):
        from toolkits.factory_dual_franka_assembly.beam_pose_stability import PoseStabilityTracker
        from toolkits.factory_dual_franka_assembly.beam_exploration import exploration_seat_decision
        tracker = getattr(self, '_beam_exploration_pose_tracker', None)
        if tracker is None:
            tracker = self._beam_exploration_pose_tracker = PoseStabilityTracker()
        try:
            signed_force = sum(float(s['contact']['force_world'][2]) for s in sample['support_surfaces'])
            eligible = bool(sample.get('valid') and sample.get('motion_valid')
                            and math.isfinite(signed_force) and 1.962 <= signed_force <= 10.
                            and -.0005 <= sample['bottom_gap'] <= .001)
        except (KeyError, TypeError, ValueError, OverflowError):
            eligible = False
        com = sample.get('native_com', {})
        com_position = com.get('world_positions', [None])[0] if com.get('valid') else None
        pose = tracker.observe(sample, com_position=com_position,
            body_id=sample.get('motion_body_id'), view_id=sample.get('motion_view_id'),
            anchor_eligible=eligible)
        decision = exploration_seat_decision(self._beam_exploration_state, sample, self.phase,
            copy.deepcopy(getattr(self, '_continuous_grasp_loss_generation', {})), True,
            pose_result=pose, original_ready=original_ready)
        self._beam_exploration_record('seat_gate', sample, decision, pose)
        if decision['ready'] and 'native_anchor' not in self._beam_exploration_state:
            self._beam_exploration_state['native_anchor'] = {
                'com_position': list(pose['anchor']['com_position']), 'body_id': sample['motion_body_id'],
                'view_id': sample['motion_view_id']}
        if decision['mode'] == 'failure':
            self._set_terminal_state('failed', reason='beam-exploration-' + decision['reason'],
                status='failed', transition_type='failure', detail=decision)
        return bool(decision['ready'])

    def _beam_exploration_guard(self, phase, *, phase_complete=False):
        """Fail or stop before the next interaction/action; never command physics."""
        from toolkits.factory_dual_franka_assembly.beam_exploration import exploration_guard_decision
        state = self._beam_exploration_state
        if state.get('anchor') and phase.get('name') != 'base_6_set_down':
            try:
                # Entry may introduce an installed interface before its first
                # watchdog tick. Validate it before entry interactions too.
                self._beam_assembly_integrity(phase)
            except Exception as exc:
                self._set_terminal_state('failed', reason='beam-exploration-integrity-unavailable',
                    status='failed', transition_type='failure', detail={'error': f'{type(exc).__name__}: {exc}'})
                return True
            if self.failed:
                return True
        # Before seating the helper validates phase scope without reading views.
        sample = self._beam_table_observation(sample_context='exploration_guard') if state.get('anchor') else None
        decision = exploration_guard_decision(state, sample, phase.get('name'),
            copy.deepcopy(getattr(self, '_continuous_grasp_loss_generation', {})), True,
            phase_complete=phase_complete, integrity_valid=not self.failed)
        if sample is not None and decision['mode'] not in ('failure', 'seating', 'waiting'):
            try:
                native = state['native_anchor']
                com = sample['native_com']
                current = np.asarray(com['world_positions'], dtype=float)
                if (com.get('valid') is not True or current.shape != (1, 3)
                        or not np.all(np.isfinite(current))
                        or sample['motion_body_id'] != native['body_id']
                        or sample['motion_view_id'] != native['view_id']):
                    raise ValueError('Native COM or motion-view identity changed')
                if float(np.linalg.norm(current[0] - np.asarray(native['com_position']))) > .001:
                    raise ValueError('Native COM displaced beyond seated-base budget')
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                state['failure'] = 'native_pose_guard_invalid: ' + str(exc)
                decision = {'mode': 'failure', 'ready': False, 'reason': state['failure'], 'formal_success': False}
        if sample is not None or decision['mode'] in ('failure', 'complete'):
            self._beam_exploration_record('guard', sample, decision)
        if decision['mode'] == 'failure':
            self._set_terminal_state('failed', reason='beam-exploration-' + decision['reason'],
                status='failed', transition_type='failure', detail=decision)
            return True
        if decision['mode'] == 'complete':
            self._beam_exploration_complete = True
            self._set_terminal_state('exploration_stopped', reason='beam-first-insertion-exploration-complete',
                status='exploration_stopped', detail=decision)
            return True
        return False

    def _beam_joint_conditions_stable(self, advance, ready):
        """Qualify the complete final predicate on fresh, consecutive physics samples."""
        sample = self._beam_table_observation(sample_context='post_physics_joint_gate')
        key = (self.phase_index, self.phase_entry_step, json.dumps(advance, sort_keys=True))
        state = getattr(self, '_beam_joint_stability', None)
        if state is None or state['key'] != key:
            state = self._beam_joint_stability = {'key': key, 'sample': None, 'count': 0}
        token = physics_sample_token(sample)
        if token is None or not sample.get('valid'):
            state.update(sample=None, count=0)
            self._beam_record_final_pose_window(advance, sample, state, False)
            return False
        previous = state['sample']
        old_token = physics_sample_token(previous or {})
        if hasattr(self, '_beam_staged_motion_latest') and getattr(self, 'phase', None) == 'beam_final_unloaded_verification':
            raw = getattr(self, '_beam_staged_motion_latest', {})
            old_ready = bool(ready and raw.get('legacy_raw_static')
                             and table_support_ready(sample, 9.81))
            if token != old_token:
                state['legacy_count'] = ((state.get('legacy_count', 0)
                    if physics_samples_consecutive(previous, sample) else 0) + 1 if old_ready else 0)
                state['legacy_max_count'] = max(state.get('legacy_max_count', 0), state['legacy_count'])
        # Keep the precise final interface test. A transient excursion
        # restarts qualification without ending the simulation.
        if getattr(self, '_beam_unsettled_step', None) == self.step_counter:
            ready = False
        if not ready:
            state.update(sample=copy.deepcopy(sample), count=0)
            if self._beam_final_pose_enabled():
                common = getattr(self, '_beam_common_pose_state', None)
                if common is not None:
                    common.update(anchors={}, ready=False)
            self._beam_record_final_pose_window(advance, sample, state, False)
            return False
        if token == old_token:
            if not (sample['physics_time'] == previous['physics_time']
                    and sample['physics_dt'] == previous['physics_dt']):
                state.update(sample=None, count=0)
                self._beam_record_final_pose_window(advance, sample, state, False)
                return False
        else:
            state['count'] = (state['count'] if physics_samples_consecutive(previous, sample) else 0) + 1
            state['sample'] = copy.deepcopy(sample)
        self._beam_record_final_pose_window(advance, sample, state, ready)
        return state['count'] >= max(int(advance['physics_stable_steps']), 1)

    def _beam_support_watchdog(self, phase):
        if not phase.get('beam_require_table_support'):
            return
        self._beam_assembly_integrity(phase)
        sample = self._beam_table_observation(sample_context='post_physics_watchdog')
        token = physics_sample_token(sample)
        previous = getattr(self, '_beam_support_watchdog_sample', None)
        if token is None:
            self._beam_support_missing_since = None
            self._beam_support_watchdog_sample = None
            self._set_terminal_state('failed', reason='beam-table-support-clock-invalid', status='failed',
                                     transition_type='failure', detail=sample)
            return
        if previous is not None and physics_sample_token(previous) == token:
            return
        if not physics_samples_consecutive(previous, sample):
            self._beam_support_missing_since = None
        self._beam_support_watchdog_sample = copy.deepcopy(sample)
        # Motion during insertion is not itself a support-loss event. Require
        # measured table load and bounded separation, independent of hand hold.
        valid = (sample.get('valid') and sample['vertical_force'] >= .5
                 and -.001 <= sample['bottom_gap'] <= .0015)
        if valid:
            self._beam_support_missing_since = None
        else:
            start = getattr(self, '_beam_support_missing_since', None)
            if start is None:
                self._beam_support_missing_since = token[1]
            elif token[1] - start >= 48:
                # A load transfer between the pads, table and posts does not
                # prove the base was dropped. Keep the final load gate separate.
                if (beam_process_recovery(self, watchdog=True) and sample.get('valid') and sample.get('motion_valid')
                        and (abs(sample['bottom_gap']) < .01 or self._attachment_for('fabrica_beam_6'))):
                    return
                self._set_terminal_state('failed', reason='beam-table-support-lost', status='failed',
                                         transition_type='failure', detail=sample)

    def _beam_assembly_integrity(self, phase):
        """Detect a held post pulling away from the seated base during insertion.

        Pair forces are recorded as evidence; zero normal force alone is not
        declared separation for an unloaded, fitted interface.
        """
        base = self._resolve_object('fabrica_beam_6')
        base_pose = base.get_pose()
        recover = beam_process_recovery(self, watchdog=True)
        records = []
        for pid in phase.get('beam_installed_parts', []):
            if pid == '6':
                continue
            part = self._resolve_object('fabrica_beam_' + pid)
            position, orientation = part.get_pose()
            pe, ae = pose_error(current_position=position, current_orientation=orientation,
                                target_position=base_pose[0], target_orientation=base_pose[1])
            if getattr(self, '_beam_exploration_enabled', False) and not (
                    math.isfinite(pe) and math.isfinite(ae)):
                raise ValueError('Non-finite installed-interface pose error')
            parent = base if pid in ['2','3'] else self._resolve_object('fabrica_beam_' + ('2' if pid=='0' else '3'))
            pair = self._pair_contact_observation(str(part.unwrap().prim_path), str(parent.unwrap().prim_path))
            records.append({'part':pid,'relative_position_error':float(pe),
                            'relative_orientation_error':float(ae),'interface_contact':pair})
            if recover:
                if phase.get('beam_final_pose_acceptance') and not (pe <= .003 and ae <= .05):
                    self._beam_unsettled_step = self.step_counter
                # A displaced but upright part can settle during withdrawal.
                # Only a sustained gross loss of an unheld part ends the run.
                fallen = getattr(self, '_beam_fallen_since', None)
                if fallen is None:
                    fallen = self._beam_fallen_since = {}
                if (pe <= .025 and ae <= .5) or self._attachment_for('fabrica_beam_' + pid):
                    fallen.pop(pid, None)
                    continue
                if self.step_counter - fallen.setdefault(pid, self.step_counter) < 48:
                    continue
            if pe > .003 or ae > .05:
                self._set_terminal_state('failed', reason='beam-installed-interface-displaced', status='failed',
                                         transition_type='failure', detail=records[-1])
                return
        step = int(self.step_counter)
        trace = os.environ.get('BEAM_MOTION_TRACE_PATH')
        if trace and step % 8 == 0 and getattr(self, '_beam_last_integrity_trace', None) != step:
            self._beam_last_integrity_trace = step
            with open(os.path.join(os.path.dirname(trace), 'assembly_integrity_trace.jsonl'), 'a') as f:
                f.write(json.dumps({'step':step,'phase':self.phase,'interfaces':records})+'\n')
