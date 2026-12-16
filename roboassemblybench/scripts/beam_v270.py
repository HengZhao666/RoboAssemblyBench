"""Beam v270 配置复核、仿真入口和结果核对。请通过 run_beam_v270.sh 使用。"""

import hashlib
import json
import math
import os
import runpy
import sys
from pathlib import Path

from prepare_beam_v270 import DATA, LEGACY, MANIFEST, RUNTIME, digest


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


REFERENCE = read(DATA / 'seeds.json')
SOURCE = RUNTIME / 'source'
TOOLS = RUNTIME / 'tools'
SMOKE_LIMIT = 420
DEFAULT_SEED = 274231939
PLACEMENTS = (
    'base_6_set_down',
    'assemble_00_part_3_release',
    'assemble_01_part_2_release',
    'assemble_02_part_1_release',
    'assemble_03_part_0_release',
)


def ensure(condition, message):
    if not condition:
        raise RuntimeError(message)


def result(directory, seed, smoke=False):
    snapshot = read(directory / 'task_config_snapshot.json')['task_configs'][0]
    ensure(snapshot['layout_seed'] == seed and snapshot['seed'] == 0, '结果目录与种子不一致')
    metrics = read(directory / 'episode_0000.json')['metrics']
    summary = read(directory / 'collect_results.json')[0]
    for key in ('success', 'phase_transition_history'):
        ensure(summary[key] == metrics[key], f'两份结果不一致  {key}')
    for name in (
        'runner_config_admission',
        'runtime_solver_admission',
        'native_solver_after_reset',
        'native_scene_asset_admission',
        'passive_observer_close',
    ):
        ensure(read(directory / f'{name}.json')['passed'], f'运行检查未通过  {name}')
    writes = read(directory / 'state_write_counts.json')
    ensure(writes['complete'] and writes['forbidden_calls_after_scene_initialization'] == 0, '状态写入审计异常')
    for view in ('front', 'left_wrist', 'right_wrist'):
        video = directory / 'episode_0000_live_videos' / f'observation_images_{view}.mp4'
        ensure(video.stat().st_size > 0, f'缺少录像  {view}')
    reason = metrics.get('terminal_reason')
    if smoke:
        stats = read(directory / 'opt_stats.json')
        ensure(
            reason == 'smoke-step-limit' and metrics['steps'] in (SMOKE_LIMIT, SMOKE_LIMIT + 1), f'未按短测步数停止  {reason}'
        )
        ensure(not stats['fastcopy_fallbacks'] and stats['velocity_cache_hits'] > 0, '短测运行优化未按预期生效')
        print(f'{seed}  420 步短测通过，三路录像正常生成。短测不计装配成功。')
        return True

    advanced = {
        e.get('from_phase') for e in metrics['phase_transition_history'] if e.get('transition_type') == 'advance'
    }
    count = sum(p in advanced for p in PLACEMENTS)
    free = 0
    errors = []
    for part in '63210':
        name = 'fabrica_beam_' + part
        obj = metrics['tracked_objects'][name]
        ensure(
            all(summary['tracked_objects'][name][key] == obj[key] for key in ('position', 'orientation')),
            f'零件终态记录不一致  {part}',
        )
        free += not any(obj.get(k) for k in ('attached_to', 'attachment', 'grasped_by', 'locked_target'))
        errors.append(math.dist(obj['position'], snapshot['target_poses'][f'part_{part}_assembled']['position']) * 1000)
    placed = count == 5 and reason != 'beam-installed-interface-displaced'
    native = bool(metrics['success'])
    if native:
        trace = (directory / 'final_pose_window_trace.jsonl').read_text().splitlines()
        last = json.loads(trace[-1])
        ensure(last['qualified'] and last['count'] >= 240 and last['required_steps'] == 240, '终态窗口与成功记录不一致')
    print(
        f'{seed}  放置 {count}/5  自由件 {free}/5  末帧最大位置误差 {max(errors):.3f} mm  '
        f"原生验收 {native}  {reason}  {metrics['steps']} 步"
    )
    if placed and not native:
        print('五个放置动作已完成，原生终态检查未通过。请结合末帧与视频确认有无倒件或错装。')
    return placed and free == 5 and native


def verify_modules():
    from internutopia_extension.tasks import factory_dual_franka_assembly_task
    from roboassemblybench.core import beam_coordinated, beam_physical_compiler
    from toolkits.factory_dual_franka_assembly import (
        beam_support_state,
        generate_demos,
        plumbers_block_ur5e_skills,
    )

    modules = {}
    for module in (
        beam_coordinated,
        beam_physical_compiler,
        beam_support_state,
        plumbers_block_ur5e_skills,
        generate_demos,
        factory_dual_franka_assembly_task,
    ):
        path = Path(module.__file__).resolve()
        checksum = digest(path)
        ensure(checksum == MANIFEST['source'][path.relative_to(SOURCE).as_posix()], f'加载了其他版本  {path}')
        modules[module.__name__] = dict(path=str(path), sha256=checksum)
    return modules


def check_config(cfg, seed):
    # 仅在计算指纹和摘要时还原原始根目录，实际资源访问均使用本机路径。
    raw = json.dumps(cfg, indent=2) + '\n'
    original = os.environ['ROBOASSEMBLYBENCH_FINGERPRINT_REPO_ROOT']
    canonical = raw.replace(json.dumps(str(SOURCE))[1:-1] + '/', original + '/')
    checksum = hashlib.sha256(canonical.encode()).hexdigest()
    ensure(cfg['recipe'] == REFERENCE['recipe'] and cfg['layout_seed'] == seed and cfg['seed'] == 0, '任务或种子不匹配')
    ensure(cfg['recipe_fingerprint'] == REFERENCE['recipe_fingerprint'], '任务配方指纹不一致')
    dr = cfg['domain_randomization']
    ensure(
        dr['enabled'] and len(dr['layout_relative_joints']) == 11 and len(cfg['phase_specs']) == 171,
        '布局随机化、关节路点或阶段数与参考版本不一致',
    )
    translations = {k: group['translation'] for k, group in dr['groups'].items()}
    for k, center in REFERENCE['center_translation_m'].items():
        x, y, z = translations[k]
        ensure(z == 0 and max(abs(x - center[0]), abs(y - center[1])) <= 0.030000001, f'布局超出范围  {k}')
    ref = REFERENCE['seeds'].get(str(seed))
    if ref is not None:
        ensure(translations == ref['translation_m'], f'{seed} 两组平移量与原始记录不一致')
        ensure(checksum == ref['config_sha256'], f'{seed} 完整配置与原始记录不一致  {checksum}')
    return checksum


def preflight(demo, seeds):
    from joint_cad_guard import JointCADGuard

    os.environ['BEAM_ROUTE_SOURCE'] = str(SOURCE)
    geometry = RUNTIME / 'geometry'
    JointCADGuard(geometry / 'joint_geometry/scene_geometry.json', geometry / 'geometry_tools', RUNTIME)
    for seed in seeds:
        cfg = demo._build_collect_worker_task_configs(
            recipes=[REFERENCE['recipe']],
            seeds=[0],
            layout_seeds=[seed],
            scene_profile='taoyuan_grscenes_tabletop',
            attach_runtime_cameras=True,
            domain_randomization_enabled=True,
            control_fps=240,
        )[0].model_dump()
        checksum = check_config(cfg, seed)
        label = '已与原始配置核对' if str(seed) in REFERENCE['seeds'] else '新布局，尚无实测记录'
        print(f'{seed}  {label}  SHA-256 {checksum[:12]}')
    print(f'{len(seeds)} 组配置检查通过，未启动仿真。')


def verify_scene_assets(task, prim_lookup=None):
    """Read the composed scene only; no setter, physics view, or extra reset."""
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics

    expected = read(DATA / 'scene_asset_signatures.json')['files']
    observed = []
    for item in expected:
        name = item['object']
        prim = task._object_prims.get(name)
        if prim is None:
            # Object resolution is lazy. Read its existing scene path without
            # populating task caches or creating native body/contact views.
            path = task._scene.get(task.objects[name].name).unwrap().prim_path
            if prim_lookup is None:
                from isaacsim.core.utils.prims import get_prim_at_path

                prim_lookup = get_prim_at_path
            prim = prim_lookup(path)
        assert prim and prim.IsValid(), name
        collisions = [
            p
            for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
            if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)
        ]
        assert len(collisions) == 1, (name, len(collisions))
        cp = collisions[0]
        mesh = UsdGeom.Mesh(cp)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float32)
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int32)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        assert len(points) == item['points'] and len(counts) == item['faces']
        assert np.all(counts == 3)
        assert hashlib.sha256(points.tobytes()).hexdigest() == item['points_sha256']
        assert hashlib.sha256(indices.tobytes()).hexdigest() == item['indices_sha256']
        assert UsdPhysics.MeshCollisionAPI(cp).GetApproximationAttr().Get() == 'sdf'
        assert cp.GetAttribute('physxSDFMeshCollision:sdfResolution').Get() == 500
        observed.append(
            dict(
                item,
                actual_prim_path=str(cp.GetPath()),
                authored_sdf_resolution=item['sdf_resolution'],
                sdf_resolution=500,
            )
        )
    return {
        'passed': True,
        'assets': observed,
        'read_only': True,
        'scope': 'Actual composed USD collision arrays after original reset; not cooked-contact-response proof.',
    }


def verify_solver(env):
    assert os.environ.get('BEAM_PHYSICS_SOLVER_TYPE') == 'TGS'
    assert os.environ.get('BEAM_EXTERNAL_FORCES_EVERY_ITERATION') == '0', 'Original TGS external-force setting required'
    assert env.is_remote is False and env.env_num == env.proc_num == 1
    runner = env.runner
    assert runner.env_num == 1 and not runner.current_tasks, 'Tasks must not be reset before solver admission'
    world = runner._world
    context = world.get_physics_context()
    assert context.get_solver_type() == 'TGS', 'Requested TGS was not applied'
    gpu = context.is_gpu_dynamics_enabled()
    assert gpu is not None and not bool(gpu), 'TGS requires existing CPU dynamics'
    assert abs(float(context.get_physics_dt()) - 1 / 240) < 1e-12
    assert context.is_stablization_enabled() is False
    assert context._physx_scene_api.GetEnableExternalForcesEveryIterationAttr().Get() is False
    return {
        'passed': True,
        'requested_solver': 'TGS',
        'actual_solver': 'TGS',
        'gpu_dynamics_enabled': bool(gpu),
        'global_stabilization': False,
        'physics_dt': float(context.get_physics_dt()),
        'before_first_task_reset': True,
        'external_forces_every_iteration': False,
        'task_count': len(runner.current_tasks),
        'scope': 'fresh isolated Beam environment',
    }


def save(path, record):
    path.write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')


def guarded(original, seed, modules, out):
    def build(*args, **kwargs):
        configs = kwargs.get('task_configs', args[0] if args else [])
        ensure(len(configs) == 1, '每个进程只运行一个布局')
        cfg = configs[0].model_dump()
        checksum = check_config(cfg, seed)
        save(
            out / 'runner_config_admission.json',
            dict(
                passed=True,
                worker_config_sha256=checksum,
                recipe_fingerprint=cfg['recipe_fingerprint'],
                loaded_modules=modules,
            ),
        )
        env = original(*args, **kwargs)
        solver = verify_solver(env)
        save(out / 'runtime_solver_admission.json', solver)
        original_reset = env.reset

        def reset(*reset_args, **reset_kwargs):
            observations = original_reset(*reset_args, **reset_kwargs)
            context = env.runner._world.get_physics_context()
            assert context.get_solver_type() == 'TGS' and not bool(context.is_gpu_dynamics_enabled())
            assert context.is_stablization_enabled() is False
            assert abs(float(context.get_physics_dt()) - 1 / 240) < 1e-12
            assert context._physx_scene_api.GetEnableExternalForcesEveryIterationAttr().Get() is False
            receipt = out / 'native_solver_after_reset.json'
            if not receipt.exists():
                tasks = env.runner.current_tasks
                assert len(tasks) == 1
                assets = verify_scene_assets(next(iter(tasks.values())))
                save(out / 'native_scene_asset_admission.json', assets)
                save(
                    receipt,
                    dict(
                        solver,
                        before_first_task_reset=False,
                        after_first_original_reset=True,
                        task_count=len(tasks),
                        physics_stamps=[t._beam_physics_stamp() for t in tasks.values()],
                    ),
                )
            return observations

        env.reset = reset
        return env

    return build


def stop_wrap(inner):
    def build(*args, **kwargs):
        env = inner(*args, **kwargs)
        from internutopia_extension.tasks.factory_dual_franka_assembly_task import (
            FactoryDualFrankaAssemblyTask as Task,
        )

        original = Task._update_task_state

        def update(task):
            result = original(task)
            if int(task.step_counter) >= SMOKE_LIMIT and not task.failed and not task.success:
                task._set_terminal_state(
                    'failed',
                    reason='smoke-step-limit',
                    status='failed',
                    transition_type='failure',
                    detail={'stop_step': SMOKE_LIMIT},
                )
            return result

        Task._update_task_state = update
        return env

    return build


def main():
    mode = sys.argv[1]
    if mode.startswith('report'):
        smoke = mode == 'report-smoke'
        folder = RUNTIME.parent / ('smoke' if smoke else 'run')
        seeds = [int(s) for s in sys.argv[2:]] or [DEFAULT_SEED]
        passed = [result(folder / str(seed), seed, smoke) for seed in seeds]
        return 0 if all(passed) else 1

    ensure(__debug__, '请关闭 PYTHONOPTIMIZE 并使用普通 Python，以启用求解器与场景检查')
    ensure(sys.version_info[:2] == (3, 11), '请使用 Python 3.11 和 Isaac Sim 5.1.0')
    recorded_asset = read(LEGACY / 'launch_round62/asset_manifest.json')['files'][0]['path']
    os.environ['ROBOASSEMBLYBENCH_FINGERPRINT_REPO_ROOT'] = recorded_asset.split('/roboassemblybench/assets/')[0]
    sys.path[:0] = [str(TOOLS), str(SOURCE)]
    from toolkits.factory_dual_franka_assembly import generate_demos as demo

    modules = verify_modules()
    if mode == 'check':
        seeds = [int(s) for s in (sys.argv[2:] or REFERENCE['seeds'])]
        preflight(demo, seeds)
        return 0

    ensure(mode in ('run', 'smoke'), '请选择 check、run、smoke 或 report')
    seed = int(sys.argv[2])
    del sys.argv[1:3]
    demo._build_env = guarded(demo._build_env, seed, modules, Path(os.environ['BEAM_AB_OUT']))
    if mode == 'smoke':
        demo._build_env = stop_wrap(demo._build_env)
    runpy.run_path(str(TOOLS / 'worker.py'), run_name='__main__')
    return 0


if __name__ == '__main__':
    sys.exit(main())
