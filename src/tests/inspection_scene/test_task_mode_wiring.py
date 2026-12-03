"""Static regression: mode ownership and history-disabled short circuit.

Run in addition to SITL and resource regression, not instead of them.
"""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
LAUNCH = ROOT / 'px4_slam_cpp/launch'


class TaskModeWiring(unittest.TestCase):
    def test_history_source_and_reinstall_patch_identical(self):
        root = ROOT / 'FAST_LIO'
        source = (root/'FAST_LIO_ROS2/FAST_LIO/src/laserMapping.cpp').read_text()
        self.assertEqual(source, (root/'patches/laserMapping.cpp').read_text())
        start = source.index('void publish_map(')
        self.assertLess(source.index('if (!history_accumulate_en || !startup_ready) return;', start),
                        source.index('RGBpointBodyToWorld(', start))
        self.assertIn('if(history_accumulate_en&&insert_history)publish_map', source)
        self.assertIn('if (!history_map_en) return;', source)
        self.assertIn('LOCALIZATION_ONLY', source)
        self.assertIn('if(history_accumulate_en)\n            pubLaserCloudMap_', source)

    def test_launch_contract(self):
        names = ['gnssless_localization', 'survey_record', 'inspection_navigation',
                 'fastlio_runtime', 'gnssless_survey_localization', 'inspection_rebuild',
                 'inspection_scene', 'bringup_ego_fastlio_hybrid_corridor',
                 'bringup_ego_fastlio', 'navigation_ego_fastlio']
        contents = {name: (LAUNCH/(name+'.launch.py')).read_text() for name in names}
        for name, content in contents.items():
            ast.parse(content, filename=name)
        self.assertIn("'enable_legacy_manual_assist': 'true'", contents['gnssless_localization'])
        self.assertIn("'manual_assist_use_sim_ray_evidence': 'false'", contents['gnssless_localization'])
        self.assertIn("'/manual_collision_assist/get_parameters'", contents['inspection_scene'])
        self.assertIn("['position_mode_only'], True, 'CP'", contents['inspection_scene'])
        self.assertIn("'fastlio_history_accumulate': 'false'", contents['gnssless_localization'])
        self.assertIn("'fastlio_history_publish': 'false'", contents['gnssless_localization'])
        self.assertIn("'record_external_preview': 'true'", contents['survey_record'])
        self.assertIn("'record_require_live_history': 'false'", contents['survey_record'])
        self.assertIn("'rviz': 'true'", contents['survey_record'])
        self.assertIn("fastlio_mid360s_localization.yaml", contents['survey_record'])
        self.assertIn("executable='survey_preview'", contents['inspection_scene'])
        self.assertIn("inspection_survey_preview.rviz", contents['inspection_scene'])
        preview = (ROOT/'px4_slam_cpp/src/mapping/survey_preview.cpp').read_text()
        self.assertIn('create_publisher<Cloud>("/Laser_map"', preview)
        self.assertIn('create_subscription<Cloud>("/cloud_registered"', preview)
        self.assertIn('points_.size()>=cap_', preview)
        self.assertNotIn('vehicle_visual_odometry', preview)
        self.assertIn("'record_external_localization': 'true'", contents['survey_record'])
        self.assertIn("'inspection_external_localization': 'true'", contents['inspection_navigation'])
        self.assertIn("'execute_mission': 'false'", contents['inspection_navigation'])
        self.assertIn("'fastlio_history_accumulate': 'true'", contents['inspection_rebuild'])
        self.assertIn("and not external:", contents['inspection_scene'])
        self.assertIn("not external and (mode == 'mapping'", contents['inspection_scene'])
        self.assertIn("validate_external_publishers(value('px4_namespace'), history_enabled=False, require_preview_idle=True)", contents['inspection_scene'])
        self.assertIn("validate_external_publishers(value('px4_namespace'), history_enabled=True)", contents['inspection_scene'])
        self.assertIn("value.type != ParameterType.PARAMETER_BOOL", contents['inspection_scene'])
        self.assertIn("value.bool_value != expected", contents['inspection_scene'])
        self.assertIn("'external_localization': LaunchConfiguration('external_localization')", contents['bringup_ego_fastlio_hybrid_corridor'])
        self.assertIn("'external_localization': LaunchConfiguration('external_localization')", contents['bringup_ego_fastlio'])
        self.assertEqual(contents['navigation_ego_fastlio'].count("LaunchConfiguration('external_localization')"), 3)

    def test_hybrid_execution_opt_in(self):
        # Extract the pure policy function; no ROS graph or flight owner starts.
        tree = ast.parse((LAUNCH/'inspection_scene.launch.py').read_text())
        helper = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                      and n.name == 'validate_hybrid_execution')
        scope = {}
        exec(compile(ast.Module(body=[helper],type_ignores=[]),'<hybrid_policy>','exec'),scope)
        check = scope['validate_hybrid_execution']
        check('inspection','sc_seeded',True,False,True,False)
        check('inspection','sc_seeded',True,True,True,True)
        check('inspection','sc_seeded',False,True,False,False)
        for args in (
                ('inspection','sc_seeded',True,True,True,False),
                ('inspection','sc_seeded',True,True,False,True),
                ('inspection','sc_seeded',True,True,False,False),
                ('mapping','sc_seeded',True,False,True,False),
                ('inspection','btc_seeded',True,True,True,True),
                ('inspection','sc_seeded',False,True,True,True)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                check(*args)


if __name__ == '__main__':
    unittest.main()
