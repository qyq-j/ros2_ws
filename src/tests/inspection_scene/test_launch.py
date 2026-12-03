#!/usr/bin/env python3
"""Resolve real launch conditions: a mapping session must have no flight owner."""
import importlib.util
import fcntl
import json
import os
from pathlib import Path
import tempfile
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.utilities import evaluate_parameters, normalize_parameters

root = Path(__file__).resolve().parents[2]
os.environ['ROS_DOMAIN_ID'] = '229'  # Launch resolution only; never inspect a live flight domain.


def load(name):
    spec = importlib.util.spec_from_file_location(name, root/'px4_slam_cpp/launch'/name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(description, supplied):
    c = LaunchContext()
    c.launch_configurations.update(supplied)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument) and action.name not in c.launch_configurations:
            c.launch_configurations[action.name] = perform_substitutions(c, action.default_value)
    return c


def forwarded(include, c):
    return {k: perform_substitutions(c, normalize_to_list_of_substitutions(v)) for k, v in include.launch_arguments}


def navigation(supplied):
    hybrid = load('bringup_ego_fastlio_hybrid_corridor.launch.py').generate_launch_description()
    c = context(hybrid, supplied)
    include = next(a for a in hybrid.entities if isinstance(a, IncludeLaunchDescription))
    base = load('bringup_ego_fastlio.launch.py').generate_launch_description()
    c = context(base, forwarded(include, c))
    args = next(forwarded(a, c) for a in base.entities if isinstance(a, IncludeLaunchDescription)
                and 'ego_planning_horizon' in forwarded(a, c))
    module = load('navigation_ego_fastlio.launch.py')
    original, captured = module.Node, []

    def capture(*a, **kw):
        captured.append(kw)
        return original(*a, **kw)

    module.Node = capture
    c = context(module.generate_launch_description(), args)
    return {n['executable']: (n.get('condition') is None or n['condition'].evaluate(c),
            evaluate_parameters(c, normalize_parameters(n['parameters']))[0]) for n in captured}


def camera_node(supplied):
    hybrid = load('bringup_ego_fastlio_hybrid_corridor.launch.py').generate_launch_description()
    c = context(hybrid, supplied)
    include = next(a for a in hybrid.entities if isinstance(a, IncludeLaunchDescription))
    base = load('bringup_ego_fastlio.launch.py').generate_launch_description()
    c = context(base, forwarded(include, c))
    tf_include = next(a for a in base.entities if isinstance(a, IncludeLaunchDescription))
    args = forwarded(tf_include, c)
    tf = load('CPP_dynamic_tf.launch.py')
    original, captured = tf.Node, []

    def capture(*a, **kw):
        captured.append(kw)
        return original(*a, **kw)

    tf.Node = capture
    c = context(tf.generate_launch_description(), args)
    camera = next(n for n in captured if n['executable'] == 'camera_extrinsics_node')
    return camera['condition'].evaluate(c), perform_substitutions(c,
        normalize_to_list_of_substitutions(camera['parameters'][0]))


with tempfile.TemporaryDirectory(prefix='scene_launch_') as folder:
    module = load('inspection_scene.launch.py')
    lock_path = Path('/tmp')/f'ego_inspection_scene_{os.getuid()}_domain229.lock'
    with lock_path.open('a+') as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            module.check_session()
            raise AssertionError('Concurrent editor/inspection would start flight nodes')
        except RuntimeError as error:
            assert 'Another inspection_scene session' in str(error)
    module.check_session()
    print('PASS duplicate scene launch rejected before creating any pipeline nodes; closing session releases the lock')
    site = Path(folder)/'site_01'
    assert module.select_mode(site, 'auto') == 'record'
    site.mkdir()
    scene = {'schema': 1, 'frame_id': 'inspection_map', 'finalized': False}
    (site/'scene.json').write_text(json.dumps(scene))
    assert module.select_mode(site, 'auto') == 'edit'
    scene['finalized'] = True
    (site/'scene.json').write_text(json.dumps(scene))
    (site/'mission.json').write_text('{}')
    assert module.select_mode(site, 'auto') == 'inspection'
    try:
        module.select_mode(site, 'mapping')
        raise AssertionError('Existing scene would be overwritten')
    except ValueError:
        pass
    for mode in ('record', 'mapping', 'inspection', 'edit'):
        # Inspect actual mission execution separately from the default
        # execute_mission=false preflight tested below. Only the active
        # inspection case should instantiate a flight-control owner.
        c = context(module.generate_launch_description(), {'scene_root': folder, 'scene_mode': mode,
                    'scene_name': 'new_site' if mode in ('record', 'mapping') else 'site_01',
                    'execute_mission': 'true' if mode == 'inspection' else 'false',
                    'mission_order_max_points': '19',
                    'rviz': 'false'})
        original_node, scene_nodes = module.Node, []
        def capture_scene(*a, **kw):
            scene_nodes.append(kw)
            return original_node(*a, **kw)
        module.Node = capture_scene
        try:
            actions = module.start(c)
        finally:
            module.Node = original_node
        for spec in scene_nodes:
            if spec.get('executable') == 'inspection_scene_node':
                assert spec['parameters'][0]['mission_order_max_points'] == 19
        includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
        if mode == 'record':
            assert len(includes) == 3
            assist = forwarded(includes[2], c)
            assert assist['position_mode_only'] == 'true'
            assert assist['start_sensor_pipeline'] == 'false'
            assert assist['publish_sensor_clock'] == 'false'
            arguments = forwarded(includes[0], c)
            assert 'mission_execution_enabled' not in arguments
            assert arguments['use_radar_sensors'] == 'false'
            assert arguments['use_rgb_camera'] == 'true'
            preview = forwarded(includes[1], c)
            assert preview['fastlio_start'] == 'true'
            assert preview['fastlio_global_backend'] == 'false'
            assert preview['fastlio_pcd_save'] == 'false'
            assert Path(preview['fastlio_map_file_path']).is_relative_to(Path(folder)/'new_site/preview')
            assert 'mission_execution_enabled' not in preview
            print('PASS raw survey plus estimator preview: independent raw recording, no flight owner or scene-map save')
            continue
        if mode == 'edit':
            assert not includes
            continue
        if mode == 'inspection':
            assist = next(forwarded(i,c) for i in includes if 'position_mode_only' in forwarded(i,c))
            assert assist['position_mode_only'] == 'true'
            assert assist['start_sensor_pipeline'] == 'false'
            assert assist['publish_sensor_clock'] == 'false'
        arguments = forwarded(includes[0], c)
        assert camera_node(arguments)[0]
        assert arguments['fastlio_start'] == str(mode == 'mapping').lower()
        nodes = navigation(arguments)
        for name in ('mission_waypoint_supervisor', 'ego_offboard_tracker', 'ego_goal_bridge'):
            assert nodes[name][0] == (mode == 'inspection'), name
        assert nodes['mission_loader_manager'][0] is False
        assert nodes['global_planner_node'][0] == (mode != 'inspection')
        assert nodes['ego_planner_node'][1]['fsm/use_global_route'] == (mode == 'inspection')
        assert nodes['ego_planner_node'][1]['fsm/require_execution_gate'] == (mode == 'inspection')
        tracker = nodes['ego_offboard_tracker'][1]
        assert tracker['require_scene_ready'] == (mode == 'inspection')
        fusion = nodes['ego_fastlio_map_fusion'][1]
        if mode == 'inspection':
            assert fusion['history_topic'] == '/inspection_scene/prior_local'
            assert fusion['tracking_status_topic'] == '/inspection_scene/history_status'
            assert fusion['require_reference_alignment'] is False
        print('PASS launch', mode, 'flight owner gated, correct history and mission ownership')
    for enabled in (True, False):
        supplied = {'scene_root': folder, 'scene_mode': 'record', 'scene_name': 'preview_site',
                    'vehicle_model': 'MB-01A', 'rviz': 'true',
                    'record_live_map': str(enabled).lower(),
                    'fastlio_lidar_topic': '/test/lidar', 'fastlio_imu_topic': '/test/imu',
                    'fastlio_imu_reliable': 'false', 'fastlio_reference_pose_assist': 'false'}
        c = context(module.generate_launch_description(), supplied)
        original, captured = module.Node, []
        def capture_survey(*a, **kw):
            captured.append(kw)
            return original(*a, **kw)
        module.Node = capture_survey
        try:
            actions = module.start(c)
        finally:
            module.Node = original
        includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
        assert len(includes) == (3 if enabled else 2)
        assert next(forwarded(i,c) for i in includes if 'position_mode_only' in forwarded(i,c))['position_mode_only'] == 'true'
        rviz = next(n for n in captured if n['executable'] == 'rviz2')
        profile = 'inspection_survey_live.rviz' if enabled else 'inspection_survey.rviz'
        assert Path(rviz['arguments'][-1]).name == profile
        assert not any(n['executable'] in ('ego_offboard_tracker', 'mission_waypoint_supervisor') for n in captured)
        if enabled:
            args = forwarded(includes[1], c)
            runtime = load('fastlio_runtime.launch.py')
            runtime_nodes = []
            runtime.Node = lambda **kw: runtime_nodes.append(kw)
            runtime._start_fastlio(context(runtime.generate_launch_description(), args))
            assert [n['executable'] for n in runtime_nodes] == ['fastlio_mapping']
            overrides = runtime_nodes[0]['parameters'][-1]
            assert overrides['common.lid_topic'] == '/test/lidar'
            assert overrides['common.imu_topic'] == '/test/imu'
            assert overrides['common.imu_reliable'] is False
            assert overrides['mapping.reference_pose_assist'] is False
            assert overrides['pcd_save.pcd_save_en'] is False
            assert overrides['mapping.reference_body_translation'] == [.08, 0., .08]
            assert overrides['mapping.reference_body_rpy'] == [0., .122173048, 0.]
    # GNSS-denied manual survey: a single independent LIO EV bridge, no PX4
    # position feedback into FAST-LIO, no EGO or autonomous flight commands.
    c = context(module.generate_launch_description(), {
        'scene_root': folder, 'scene_mode': 'record', 'scene_name': 'gnssless_survey',
        'vehicle_model': 'MB-01A', 'record_live_map': 'true',
        'record_gnssless_lio_ev': 'true', 'rviz': 'false'})
    original, captured = module.Node, []
    def capture_gnssless(*a, **kw):
        captured.append(kw)
        return original(*a, **kw)
    module.Node = capture_gnssless
    try:
        actions = module.start(c)
    finally:
        module.Node = original
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(includes) == 3
    assert forwarded(includes[2], c)['position_mode_only'] == 'true'
    runtime = forwarded(includes[1], c)
    assert runtime['fastlio_reference_pose_assist'] == 'false'
    assert runtime['fastlio_reference_motion_calibration'] == 'false'
    assert runtime['fastlio_start'] == 'true'
    assert runtime['fastlio_global_backend'] == 'false'
    assert [n['executable'] for n in captured].count('lio_px4_ev_bridge') == 1
    assert all(n['executable'] not in ('ego_offboard_tracker', 'mission_waypoint_supervisor', 'ego_goal_bridge') for n in captured)
    bridge = next(n for n in captured if n['executable'] == 'lio_px4_ev_bridge')
    assert bridge['parameters'][0]['px4_namespace'] == 'uav_1'
    assert bridge['parameters'][0]['base_to_lio_body'] == [.08,0.,.08,0.,.122173048,0.]
    print('PASS GNSS-denied manual survey has one pure-LIO EV bridge and no autonomous flight owner')

    c = context(module.generate_launch_description(), {
        'scene_root': folder, 'scene_mode': 'record', 'scene_name': 'gnssless_bad',
        'record_live_map': 'false', 'record_gnssless_lio_ev': 'true', 'rviz': 'false'})
    try:
        module.start(c)
        raise AssertionError('GNSS-denied record without an LIO preview should fail')
    except ValueError as error:
        assert 'requires record_live_map' in str(error)
    print('PASS GNSS-denied record refuses missing independent LIO provider')
    no_assist = context(module.generate_launch_description(), {
        'scene_root': folder, 'scene_mode': 'record', 'scene_name': 'no_assist_survey',
        'record_live_map': 'true', 'manual_assist_position_only': 'false', 'rviz': 'false'})
    assert len([i for i in module.start(no_assist) if isinstance(i, IncludeLaunchDescription)]) == 2
    print('PASS assist can be disabled without changing survey')

    # Continuous GNSS-denied localization is independent of recorder lifetime:
    # explicitly forbid duplicate FAST-LIO, EV, TF, clock or Position assist.
    for override in ({}, {'record_live_map': 'true'}, {'manual_assist_position_only': 'true'},
                     {'record_gnssless_lio_ev': 'true'}):
        flags = dict(scene_root=folder, scene_mode='record', scene_name='external',
                     vehicle_model='MB-01A', record_external_localization='true',
                     record_live_map='false', manual_assist_position_only='false',
                     record_gnssless_lio_ev='false',
                     fastlio_reference_pose_assist='false', rviz='false')
        flags.update(override)
        context_ = context(module.generate_launch_description(), flags)
        if override:
            try:
                module.start(context_)
                raise AssertionError('Duplicate localization owner permitted')
            except ValueError as error:
                assert 'record_external_localization requires' in str(error)
        else:
            external_actions = module.start(context_)
            assert not any(isinstance(a, IncludeLaunchDescription) for a in external_actions)
            assert not any(isinstance(a, module.Node) for a in external_actions)
            from launch.actions import ExecuteProcess
            recorder_action = next(a for a in external_actions if isinstance(a, ExecuteProcess))
            # ExecuteProcess stores each argument as a list of launch substitutions.
            # Resolve them before comparing against strings.
            command = [
                perform_substitutions(context_, normalize_to_list_of_substitutions(arg))
                for arg in recorder_action.cmd
            ]
            assert command[:5] == ['ros2', 'run', 'px4_slam_cpp', 'inspection_survey', 'record'], command
            assert command.count('--require-ev-ready') == 1, command
            assert '--no-reference-pose-assist' in command, command
    print('PASS external GNSS-denied survey recorder creates no LIO/EV/TF/clock/assist nodes')

    live = yaml.safe_load((root/'px4_slam_cpp/config/inspection_survey_live.rviz').read_text())['Visualization Manager']
    assert live['Global Options']['Fixed Frame'] == 'camera_init'
    topics = {d['Topic']['Value'] for d in live['Displays'] if 'Topic' in d}
    assert topics == {'/Laser_map', '/cloud_registered', '/path'}
    print('PASS live preview opt-out, matching sensor/mount settings, native-frame accumulated map/scan/path RViz')
    legacy = navigation({})
    assert legacy['ego_offboard_tracker'][0] and not legacy['ego_offboard_tracker'][1]['require_scene_ready']
    assert legacy['mission_loader_manager'][0]
    assert legacy['ego_planner_node'][1]['fsm/require_execution_gate'] is False
    print('PASS original hybrid launch retains its mission and tracking defaults')
    c = context(module.generate_launch_description(), {'scene_root': folder, 'scene_mode': 'inspection',
                'scene_name': 'site_01', 'execute_mission': 'false', 'rviz': 'false'})
    actions = module.start(c)
    arguments = forwarded(next(a for a in actions if isinstance(a, IncludeLaunchDescription)), c)
    assert arguments['mission_execution_enabled'] == 'false' and arguments['use_scene_mission'] == 'true'
    probe = navigation(arguments)
    for name in ('mission_waypoint_supervisor', 'ego_offboard_tracker', 'ego_goal_bridge', 'mission_loader_manager'):
        assert probe[name][0] is False, name
    assert probe['ego_planner_node'][0] and probe['ego_fastlio_map_fusion'][0]
    print('PASS execute_mission=false validates scene perception/route inputs without a flight-control or mission-goal owner')
    assert camera_node({})[0]
    enabled, calibration = camera_node({'use_rgb_camera': 'false', 'rgb_camera_config': '/tmp/custom_camera.yaml'})
    assert not enabled and calibration == '/tmp/custom_camera.yaml'
    print('PASS camera enabled for the current hybrid/scene model; disable/config overrides reach the TF launch')

    btc_module = load('inspection_scene.launch.py')
    original_share = btc_module.get_package_share_directory
    btc_module.get_package_share_directory = lambda package: str(root/'uav_global_localization') if package == 'uav_global_localization' else original_share(package)
    scene.update({'map_id': '123', 'map_digest': 'fixture'})
    (site/'scene.json').write_text(json.dumps(scene))
    btc_context = context(btc_module.generate_launch_description(), {'scene_root': folder,
        'scene_mode': 'inspection', 'scene_name': 'site_01', 'localization_backend': 'btc_seeded',
        'execute_mission': 'false', 'rviz': 'false'})
    try:
        btc_module.start(btc_context)
        raise AssertionError('Missing BTC reference would start a partial inspection')
    except ValueError as error:
        assert 'Export BTC reference first' in str(error)
    reference = site/'localization/btc/123'
    reference.mkdir(parents=True)
    manifest = reference/'manifest.json'
    manifest.write_text(json.dumps({'map_id': '123', 'map_digest': 'fixture'}))
    actions = btc_module.start(btc_context)
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(includes) == 3
    assert forwarded(includes[0], btc_context)['map_dir'] == str(reference)
    assert forwarded(includes[0], btc_context)['cloud_topic'] == '/rplidar_ros/out'
    assert forwarded(includes[1], btc_context)['mission_execution_enabled'] == 'false'
    manifest.write_text(json.dumps({'map_id': 'old_map', 'map_digest': 'fixture'}))
    try:
        btc_module.start(btc_context)
        raise AssertionError('Reference of another map would be used')
    except ValueError as error:
        assert 'does not match' in str(error)
    print('PASS optional BTC requires current map-bound reference, forwards sensor/clock, and preserves preflight-only mode')

    sc_module = load('inspection_scene.launch.py')
    # A completed map and its raw bag must use the SAME physical sensor
    # profile as the runtime EV bridge and the SC scene adapter.
    provenance = site/'recordings'/'survey_001'
    provenance.mkdir(parents=True)
    (provenance/'recording.json').write_text(json.dumps({
        'vehicle_model':'MB-01A',
        'base_to_fastlio_body':[.08,0.,.08,0.,.122173048,0.] }))
    rebuild = site/'rebuilds'/'successful'
    rebuild.mkdir(parents=True)
    (rebuild/'result.json').write_text(json.dumps({
        'success':True,'recording':str(provenance),
        'base_to_fastlio_body':[.08,0.,.08,0.,.122173048,0.] }))
    assert sc_module.validate_inspection_mount(site, 'MB-01A', 'sc_seeded')
    try:
        sc_module.validate_inspection_mount(site, 'iris_mr20_2mmw', 'sc_seeded')
        raise AssertionError('The zero-degree default sensor would silently reuse a 7-degree scene')
    except ValueError as error:
        assert 'SC_SENSOR_MOUNT_MISMATCH' in str(error)
        assert 'vehicle_model:=MB-01A' in str(error)
    bad_rebuild = rebuild/'result.json'
    bad_rebuild.write_text(json.dumps({
        'success':True,'recording':str(provenance),
        'base_to_fastlio_body':[0.,0.,.08,0.,0.,0.] }))
    try:
        sc_module.validate_inspection_mount(site,'MB-01A','sc_seeded')
        raise AssertionError('Inconsistent reconstruction mounts must fail')
    except ValueError as error:
        assert 'SC_MOUNT_PROVENANCE_CONFLICT' in str(error)
    bad_rebuild.write_text(json.dumps({
        'success':True,'recording':str(provenance),
        'base_to_fastlio_body':[.08,0.,.08,0.,.122173048,0.] }))
    print('PASS saved survey/rebuild extrinsics gate the SC EV/adapter launch geometry')
    sc_module.get_package_share_directory = lambda package: str(root/'sc_global_localization') if package == 'sc_global_localization' else original_share(package)
    sc_context = context(sc_module.generate_launch_description(), {'scene_root': folder,
        'scene_mode': 'inspection', 'scene_name': 'site_01', 'localization_backend': 'sc_seeded',
        'execute_mission': 'false', 'vehicle_model': 'MB-01A', 'rviz': 'false'})
    try:
        sc_module.start(sc_context)
        raise AssertionError('Missing SC reference would start a partial mission')
    except ValueError as error:
        assert 'Export SC reference first' in str(error)
    sc_reference = site/'localization/sc_seeded/123'
    sc_reference.mkdir(parents=True)
    sc_manifest = sc_reference/'manifest.json'
    sc_manifest.write_text(json.dumps({'map_id':'123','map_digest':'fixture'}))
    actions = sc_module.start(sc_context)
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(includes) == 3
    assert next(forwarded(i,sc_context) for i in includes if 'position_mode_only' in forwarded(i,sc_context))['position_mode_only'] == 'true'
    sc_args = forwarded(includes[0], sc_context)
    assert sc_args['scene_directory'] == str(site) and sc_args['use_sim_time'] == 'true'
    assert json.loads(sc_args['base_to_slam_body']) == [.08,0.,.08,0.,.122173048,0.]
    nav_args = forwarded(includes[1], sc_context)
    assert nav_args['fastlio_start'] == 'true' and nav_args['fastlio_global_backend'] == 'false'
    assert nav_args['fastlio_pcd_save'] == 'false' and nav_args['mission_execution_enabled'] == 'false'
    nav_nodes = navigation(nav_args)
    assert not nav_nodes['ego_offboard_tracker'][0] and not nav_nodes['mission_waypoint_supervisor'][0]
    sc_manifest.write_text(json.dumps({'map_id':'wrong','map_digest':'fixture'}))
    try:
        sc_module.start(sc_context)
        raise AssertionError('Wrong SC map identity would be accepted')
    except ValueError as error:
        assert 'does not match' in str(error)
    print('PASS SC scene backend requires map binding, uses one LIO without PCD writes, and preserves preflight-only execution')
