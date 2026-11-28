"""Local fixtures only: never start ROS, an estimator, or a robot writer."""
import copy
import importlib.util
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('q1_odometry', ROOT/'crates/robot-runtime/src/adapters/q1/odometry_process.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

class OdometryInputTests(unittest.TestCase):
    def fixture(self):
        return ({'aimrt': {'plugin': {'plugins': [
            {'name':'iceoryx_plugin'}, {'name':'ros2_plugin','options':{'node_name':'vendor'}}]},
            'channel': {'backends':[{'type':'iceoryx'},{'type':'ros2'}],
                'sub_topics_options':[{'topic_name':t,'enable_backends':['iceoryx']} for t in sorted(mod.SENSOR_TOPICS)],
                'pub_topics_options':[{'topic_name':t,'enable_backends':['ros2']} for t in ['/odom','/odom/status','/tf']]},
            'log':{'backends':[{'type':'rotate_file'}]}},
            'OnlineLeggedOdomModule':{'odom_topic':'/odom','odom_status_topic':'/odom/status'}},
            {'legged_odom':{'enable_init_robot_state_gate':True,
                'enable_gyro_bias_calibration':True,'gyro_bias_calibration_frames':300,
                'enable_accel_bias_calibration':True,'accel_bias_calibration_frames':300}})

    def test_ros2_input_and_isolated_output_preserve_calibration_and_vendor_sources(self):
        main,params=self.fixture();before=copy.deepcopy((main,params))
        result,settings=mod.render(main,params,Path('/vendor'),Path('/project/state'))
        self.assertEqual((main,params),before)
        self.assertEqual(settings['legged_odom']['enable_init_robot_state_gate'],False)
        self.assertFalse(settings['legged_odom']['in_plane_assumption'])
        self.assertEqual(settings['legged_odom']['gyro_bias_calibration_frames'],300)
        self.assertEqual(settings['legged_odom']['accel_bias_calibration_frames'],300)
        self.assertEqual(result['OnlineLeggedOdomModule']['odom_topic'],mod.NAMESPACE+'/odom')
        self.assertFalse(result['OnlineLeggedOdomModule']['enable_tf'])
        self.assertEqual([p['name'] for p in result['aimrt']['plugin']['plugins']],['ros2_plugin'])
        self.assertTrue(all(r['enable_backends']==['ros2'] for r in result['aimrt']['channel']['sub_topics_options']))
        self.assertTrue(all(r['topic_name'].startswith(mod.NAMESPACE+'/') for r in result['aimrt']['channel']['pub_topics_options']))

    def test_unexpected_sensor_subscription_is_rejected(self):
        main,params=self.fixture();main['aimrt']['channel']['sub_topics_options'].append({'topic_name':'/command','enable_backends':['ros2']})
        with self.assertRaisesRegex(ValueError,'unexpected estimator input'):
            mod.render(main,params,Path('/vendor'),Path('/project/state'))

    def test_missing_initialization_checks_are_rejected(self):
        main,params=self.fixture();params['legged_odom']['enable_gyro_bias_calibration']=False
        with self.assertRaisesRegex(ValueError,'sensor startup calibration'):
            mod.render(main,params,Path('/vendor'),Path('/project/state'))
