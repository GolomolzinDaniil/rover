"""Geometry/TF contracts; runnable without a ROS installation."""
from pathlib import Path
import math
import unittest
import tempfile
import shutil
import xml.etree.ElementTree as ET
import collada
import numpy as np
import xacro
from urdf_parser_py.urdf import URDF

PKG = Path(__file__).resolve().parents[1]

def expand(**args):
    return xacro.process_file(str(PKG/'urdf/robocar.urdf.xacro'), mappings=args).toxml()

def vec(element, name):
    return np.fromstring(element.get(name), sep=' ')

class DescriptionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.xml = expand()
        cls.tree = ET.fromstring(cls.xml)
        cls.robot = URDF.from_xml_string(cls.xml)

    def test_tree_and_tf_ownership(self):
        self.assertEqual(self.robot.get_root(), 'base_footprint')
        names = set(self.robot.link_map)
        self.assertTrue({'base_link','laser_frame','camera_link','camera_optical_frame','imu_link'} <= names)
        self.assertTrue({'odom','map'}.isdisjoint(names))
        self.assertEqual(len(self.robot.joints), len(self.robot.links)-1)
        for name in names:
            self.robot.get_chain('base_footprint', name)
        moving = {j.name for j in self.robot.joints if j.type != 'fixed'}
        self.assertEqual(moving, {'left_wheel_joint','right_wheel_joint'})
        self.assertEqual(len(self.tree.findall('.//inertial')), 4)
        self.assertEqual(self.tree.findall('.//sensor'), [])
        self.assertEqual(self.tree.findall('.//plugin'), [])

    def test_wheel_dimensions_and_positive_forward_rotation(self):
        for side,sign in [('left',1),('right',-1)]:
            joint = self.robot.joint_map[side+'_wheel_joint']
            np.testing.assert_allclose(joint.origin.xyz, [0,sign*.0969,0], atol=1e-8)
            np.testing.assert_allclose(joint.axis, [0,1,0])
            # For no slip: v_base = -(omega cross contact_radius).
            np.testing.assert_allclose(-np.cross(joint.axis,[0,0,-.0425]),[.0425,0,0])
            c = self.tree.find(f"link[@name='{side}_wheel_link']/collision/geometry/cylinder")
            self.assertAlmostEqual(float(c.get('radius')), .0425)
            self.assertAlmostEqual(float(c.get('length')), .022)
        self.assertAlmostEqual(self.robot.joint_map['base_height_joint'].origin.xyz[2], .0425)

    def test_optical_axes_and_scan_height(self):
        r,p,y = self.robot.joint_map['camera_optical_joint'].origin.rpy
        def Rx(a):return np.array([[1,0,0],[0,math.cos(a),-math.sin(a)],[0,math.sin(a),math.cos(a)]])
        def Rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
        self.assertEqual(p,0)
        R=Rz(y)@Rx(r)
        np.testing.assert_allclose(R[:,2],[1,0,0],atol=1e-10)
        np.testing.assert_allclose(R[:,0],[0,-1,0],atol=1e-10)
        np.testing.assert_allclose(R[:,1],[0,0,-1],atol=1e-10)
        laser_origin=self.robot.joint_map['laser_joint'].origin
        np.testing.assert_allclose(laser_origin.rpy,[0,0,math.pi],atol=1e-10)
        z=laser_origin.xyz[2]+.0425
        self.assertAlmostEqual(z,.156)

    def test_parameters_change_wheels_and_sensor_frames(self):
        doc=ET.fromstring(expand(wheel_radius='0.05',wheel_width='0.025',track='0.22',
                                laser_xyz='-0.12 0.01 0.11',laser_rpy='0 0 0.3',
                                camera_xyz='0.08 -0.01 0.07',imu_rpy='0 0 0.2'))
        self.assertAlmostEqual(vec(doc.find("joint[@name='left_wheel_joint']/origin"),'xyz')[1], .11)
        self.assertAlmostEqual(vec(doc.find("joint[@name='base_height_joint']/origin"),'xyz')[2], .05)
        s=vec(doc.find("link[@name='left_wheel_link']/visual/geometry/mesh"),'scale')
        np.testing.assert_allclose(s,[.05/.0425,.025/.022,.05/.0425])
        np.testing.assert_allclose(vec(doc.find("joint[@name='laser_joint']/origin"),'xyz'),[-.12,.01,.11])
        self.assertAlmostEqual(vec(doc.find("joint[@name='laser_joint']/origin"),'rpy')[2],.3)
        np.testing.assert_allclose(vec(doc.find("joint[@name='camera_joint']/origin"),'xyz'),[.08,-.01,.07])
        self.assertAlmostEqual(vec(doc.find("joint[@name='imu_joint']/origin"),'rpy')[2],.2)

    def test_optional_gazebo_sensor_profile(self):
        tree = ET.fromstring(expand(gazebo_sensors='true', camera_rpy='0 0.20 0'))
        sensor = tree.find("gazebo[@reference='camera_link']/sensor")
        self.assertEqual(sensor.get('type'), 'camera')
        self.assertEqual(sensor.findtext('frame_id'), 'camera_optical_frame')
        self.assertAlmostEqual(float(sensor.findtext('camera/horizontal_fov')), 2.007128639793479)
        self.assertEqual(sensor.findtext('camera/image/width'), '640')
        self.assertEqual(sensor.findtext('camera/image/height'), '480')
        self.assertIsNotNone(tree.find("gazebo[@reference='laser_frame']/sensor[@type='gpu_lidar']"))
        self.assertIsNotNone(tree.find("gazebo[@reference='imu_link']/sensor[@type='imu']"))

    def test_meshes_are_portable_z_up_and_physically_scaled(self):
        for mesh in self.tree.findall('.//visual/geometry/mesh'):
            uri=mesh.get('filename')
            self.assertTrue(uri.startswith('package://robocar_description/meshes/'))
            path=PKG/uri.split('package://robocar_description/')[1]
            model=collada.Collada(str(path))
            self.assertEqual(model.assetInfo.upaxis, 'Z_UP')
            self.assertEqual(model.assetInfo.unitmeter, 1.0)
            self.assertGreater(len(model.materials),0)
            verts=[]
            for geometry in model.geometries:
                for primitive in geometry.primitives:
                    self.assertGreater(len(primitive),0)
                    self.assertTrue(np.isfinite(primitive.vertex).all())
                    self.assertTrue(np.isfinite(primitive.normal).all())
                    self.assertLess(primitive.vertex_index.max(),len(primitive.vertex))
                    verts.append(primitive.vertex)
            bounds=np.concatenate(verts).max(axis=0)-np.concatenate(verts).min(axis=0)
            self.assertTrue((bounds>0).all())
            self.assertLess(bounds.max(),.6)
            if path.stem.startswith('wheel_'):
                np.testing.assert_allclose(bounds[[0,2]],[.085,.085],atol=1e-5)
                # The seated hub adapter stays within the 22 mm wheel envelope.
                self.assertAlmostEqual(bounds[1],.022,places=5)

    def test_description_can_be_relocated(self):
        with tempfile.TemporaryDirectory() as tmp:
            package=Path(tmp)/'robocar_description'
            for directory in ['urdf','config']:
                shutil.copytree(PKG/directory,package/directory)
            xml=xacro.process_file(str(package/'urdf/robocar.urdf.xacro')).toxml()
            moved=URDF.from_xml_string(xml)
            self.assertEqual(set(moved.link_map),set(self.robot.link_map))
            self.assertEqual(moved.get_root(),'base_footprint')

    def test_plain_urdf_matches_default_xacro(self):
        plain=URDF.from_xml_string((PKG/'urdf/robocar.urdf').read_text())
        self.assertEqual(set(plain.link_map),set(self.robot.link_map))
        for joint in plain.joints:
            np.testing.assert_allclose(joint.origin.xyz,self.robot.joint_map[joint.name].origin.xyz)
            np.testing.assert_allclose(joint.origin.rpy,self.robot.joint_map[joint.name].origin.rpy)

if __name__=='__main__':unittest.main()
