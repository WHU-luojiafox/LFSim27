"""Frame/geometry contracts for the imported robot integration."""
import math
import copy
import unittest
from pathlib import Path
import numpy as np
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Quaternion
from description.model import load_config
from description.inspection import joint_transforms
import xml.etree.ElementTree as ET
import yaml
from simulator.pose_math import body_from_sensor, quaternion, rotation
from simulator.integration import navigation_overrides, hole_settings
from simulator.simulation import simulation_model, slope_assist_settings, bridge_config


class IntegrationContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_config(Path(get_package_share_directory('description'))/'config/desktop_robot.yaml')

    def test_sensor_yaw_and_lever_arm_do_not_move_stationary_body(self):
        source = ET.parse(self.model['_urdf_file']).getroot()
        body = np.eye(4);angle=.7
        body[:3,:3]=[[math.cos(angle),-math.sin(angle),0.],[math.sin(angle),math.cos(angle),0.],[0.,0.,1.]]
        body[:3,3]=[2.,3.,.274]
        for angle in (0.,.7,2.8,-3.1,6.4):
            mount = joint_transforms(source,{'gimbal_big_yaw':angle})['Link_17']
            reconstructed = body_from_sensor(body@mount,mount)
            np.testing.assert_allclose(reconstructed,body,atol=1e-9)

    def test_quaternion_roundtrip_near_pi(self):
        for angle in (0.,1.,math.pi,-math.pi,math.pi-.000001):
            q=Quaternion(z=math.sin(angle/2),w=math.cos(angle/2));r=rotation(q)
            x,y,z,w=map(float,quaternion(r))
            np.testing.assert_allclose(rotation(Quaternion(x=x,y=y,z=z,w=w)),r,atol=1e-12)

    def test_navigation_profile_covers_real_geometry_and_speed_caps(self):
        path=Path(__file__).parents[1]/'config/autonomy.yaml'
        config=yaml.safe_load(path.read_text());params,geometry=navigation_overrides(self.model,config)
        self.assertAlmostEqual(geometry['length'],.594,places=5)
        self.assertAlmostEqual(geometry['width'],.594,places=5)
        self.assertAlmostEqual(params['omni.hole.deformed_height'],.23955,places=4)
        self.assertAlmostEqual(params['omni.hole.height'],config['navigation']['hole']['height'])
        self.assertGreater(params['omni.hole.height'],
                           geometry['folded_height']+config['navigation']['clearance'])
        for direction in ('up','down'):
            self.assertEqual(params['terrain_traversal.directional_labels.hole.'+direction],['deform_passage'])
        maximum=params['capability_management.profiles.high.command_envelope.velocity.max']
        self.assertLessEqual(math.hypot(maximum,maximum),self.model['simulation']['max_linear_speed']+1e-12)
        self.assertLess(params['mpc.hold.goal_weights.goal_deadzone'],
                        params['path_planner.endpoint_handling.goal_reached_distance'])
        self.assertEqual(params['omni.slope.prepare_distance'],config['navigation']['slope_prepare_distance'])
        # Slope entry/exit keep their existing 1 cm minimum independently of clearance.
        self.assertEqual(params['omni.slope.entry_margin'],.01)
        self.assertEqual(params['omni.slope.exit_margin'],.01)
        config['navigation']['hole']['height']=geometry['folded_height']+config['navigation']['clearance']
        with self.assertRaises(ValueError):navigation_overrides(self.model,config)
        config['navigation']['hole'].update(enabled=False,height=None)
        disabled,_=navigation_overrides(self.model,config)
        for direction in ('up','down'):
            self.assertEqual(disabled['terrain_traversal.directional_labels.hole.'+direction],['disabled'])

    def test_hole_configuration_validates_passages_and_caps_speeds(self):
        config=yaml.safe_load((Path(__file__).parents[1]/'config/autonomy.yaml').read_text())
        hole=config['navigation']['hole']
        hole.update(max_speed=100.,retreat_speed=100.)
        hole['tunnels']={'test_passage':dict(x=14.,y=1.1,yaw=0.,length=.6,width=.8,height=.25)}
        params,geometry=navigation_overrides(self.model,config)
        self.assertEqual(params['omni.tunnel_names'],['test_passage'])
        self.assertEqual(params['omni.tunnels.test_passage.width'],.8)
        self.assertLessEqual(params['omni.hole.max_speed'],self.model['simulation']['max_linear_speed'])
        self.assertLessEqual(params['omni.hole.blockage.retreat_speed'],self.model['simulation']['max_linear_speed'])
        hole['tunnels']['test_passage']['width']=geometry['width']
        with self.assertRaises(ValueError):navigation_overrides(self.model,config)
        hole['tunnels']['test_passage'].update(width=.8,height=.20)
        with self.assertRaises(ValueError):navigation_overrides(self.model,config)

    def test_hole_configuration_rejects_invalid_values_and_legacy_conflicts(self):
        config=yaml.safe_load((Path(__file__).parents[1]/'config/autonomy.yaml').read_text())
        for field,value in [('height',float('nan')),('height',None),('enabled','true'),('max_speed',0.),
                            ('lateral_speed',float('inf')),('tunnels',[])]:
            invalid=copy.deepcopy(config);invalid['navigation']['hole'][field]=value
            with self.assertRaises(ValueError):hole_settings(invalid)
        invalid=copy.deepcopy(config);invalid['navigation']['passage_height']=.30
        with self.assertRaises(ValueError):hole_settings(invalid)
        legacy=copy.deepcopy(config);legacy['navigation'].pop('hole');legacy['navigation']['passage_height']=.25
        self.assertTrue(hole_settings(legacy)['enabled'])
        legacy['navigation']['passage_height']=None
        self.assertFalse(hole_settings(legacy)['enabled'])

    def test_goal_deadzone_must_allow_arrival(self):
        config=yaml.safe_load((Path(__file__).parents[1]/'config/autonomy.yaml').read_text())
        for tolerance,deadzone in ((.15,.20),(.15,.15),(0.,0.),(.15,-.01),(.15,float('nan'))):
            config['navigation'].update(goal_tolerance=tolerance,goal_deadzone=deadzone)
            with self.assertRaises(ValueError):navigation_overrides(self.model,config)

    def test_slope_assist_uses_physical_mass_and_sensor_mapping(self):
        drive=yaml.safe_load((Path(__file__).parents[1]/'config/omni_drive.yaml').read_text())
        generated=ET.fromstring(simulation_model(self.model,drive,self.model['name']))
        assist=generated.find("model/plugin[@name='rmoss::OmniDrive']/slope_assist")
        self.assertEqual(assist.findtext('enabled'),'true')
        self.assertEqual(assist.findtext('imu_link'),self.model['sensors']['lidar_imu']['link'])
        mass=sum(float(m.text) for m in generated.findall('model/link/inertial/mass'))
        self.assertAlmostEqual(float(assist.findtext('robot_mass')),mass)
        self.assertAlmostEqual(mass,24.)
        bridges=bridge_config(self.model['name'],imu=True)
        self.assertTrue(any(b['ros_topic_name']=='/sim/drive_status' for b in bridges))

    def test_slope_assist_configuration_rejects_invalid_thresholds(self):
        drive=yaml.safe_load((Path(__file__).parents[1]/'config/omni_drive.yaml').read_text())
        invalid=copy.deepcopy(drive);invalid['slope_assist']['exit_angle']=invalid['slope_assist']['enter_angle']
        with self.assertRaises(ValueError):slope_assist_settings(self.model,invalid)
        legacy=copy.deepcopy(self.model);legacy['sensors']['lidar_imu']['enabled']=False
        self.assertFalse(slope_assist_settings(legacy,drive)['enabled'])
        drive.pop('slope_assist')
        self.assertFalse(slope_assist_settings(self.model,drive)['enabled'])


if __name__=='__main__':unittest.main()
