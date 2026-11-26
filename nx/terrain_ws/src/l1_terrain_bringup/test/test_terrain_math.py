"""Offline geometry and rejection fixtures. They are not robot accuracy tests."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1] / 'scripts'))
from terrain_math import base_pose, gravity_alignment, rotation, quaternion, rigid, ExactPairBuffer, cloud_xyz


def Rz(angle):
    c,s = math.cos(angle),math.sin(angle)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


class Geometry(unittest.TestCase):
    def test_tilted_initial_imu_is_rotated_to_gravity_and_preserves_tilt(self):
        # LIO starts with identity despite sensor being tilted in the room.
        theta = math.radians(20)
        measured_up = np.array([-math.sin(theta),0,math.cos(theta)])
        A = gravity_alignment(np.eye(4),np.eye(4),measured_up)
        np.testing.assert_allclose(A[:3,:3] @ measured_up,[0,0,1],atol=1e-12)
        self.assertGreater(abs(A[0,2]),.3)
        self.assertFalse(np.allclose(A[:3,:3],np.eye(3)))

    def test_rigid_mount_rotation_and_lever_arm_do_not_create_base_translation(self):
        Tbi = np.eye(4)
        Tbi[:3,:3] = Rz(.3)
        Tbi[:3,3] = [.22085,.02329,.1254]
        for theta in (0,.3,1.7,math.pi):
            Twb = np.eye(4)
            Twb[:3,:3] = Rz(theta)
            Twb[:3,3] = [2,3,.4]
            Twi = Twb @ Tbi
            np.testing.assert_allclose(base_pose(Twi,Tbi),Twb,atol=1e-12)

    def test_future_full_z_and_pitch_are_preserved(self):
        A = gravity_alignment(np.eye(4),np.eye(4),[0,0,1])
        T = np.eye(4)
        a = .25
        T[:3,:3] = [[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]]
        T[:3,3] = [1,2,.17]
        got = A @ base_pose(T,np.eye(4))
        self.assertAlmostEqual(got[2,3],.17)
        self.assertAlmostEqual(got[0,2],math.sin(a))

    def test_quaternion_roundtrip_including_180_degree_branches(self):
        for axis in ([1,0,0],[0,1,0],[0,0,1],[1,2,3]):
            axis = np.asarray(axis)/np.linalg.norm(axis)
            for angle in (0,.3,math.pi):
                q = np.r_[axis*math.sin(angle/2),math.cos(angle/2)]
                R = rotation(q)
                np.testing.assert_allclose(rotation(quaternion(R)),R,atol=1e-12)

    def test_bad_calibration_and_quaternion_rejected(self):
        bad = np.eye(4);bad[0,0] = -1
        with self.assertRaises(ValueError):rigid(bad)
        with self.assertRaises(ValueError):rotation([0,0,0,0])
        with self.assertRaises(ValueError):gravity_alignment(np.eye(4),np.eye(4),[0,0,0])


class Pairing(unittest.TestCase):
    def test_exact_nanosecond_pairing_does_not_use_nearest_or_float_time(self):
        b = ExactPairBuffer()
        s = 1_793_000_000_123_456_789
        b.add(0,s,'odom',1)
        b.add(1,s+1,'different scan',1.01)
        self.assertEqual(b.pairs(),[])
        with self.assertRaises(ValueError):b.check_expired(1.7,.6)

    def test_out_of_callback_order_pair_is_exact(self):
        b = ExactPairBuffer()
        b.add(1,123,'cloud',1)
        b.add(0,123,'odom',1.01)
        self.assertEqual(b.pairs(),[(123,'odom','cloud')])
        self.assertEqual([len(p) for p in b.pending],[0,0])

    def test_missing_first_cloud_is_counted_and_next_exact_pair_continues(self):
        b = ExactPairBuffer()
        b.add(0,100,'first odom without cloud',1)
        b.add(1,200,'next cloud',1.1)
        self.assertEqual(b.dropped_unmatched_by_stream,[1,0])
        self.assertEqual(b.pending[0],{})
        b.add(0,200,'next odom',1.11)
        self.assertEqual(b.pairs(),[(200,'next odom','next cloud')])
        b.check_expired(2,.6)
        self.assertEqual(b.dropped_unmatched_by_stream,[1,0])

    def test_no_other_stream_update_retains_pair_wait_timeout(self):
        b = ExactPairBuffer()
        b.add(0,100,'waiting',1)
        b.check_expired(1.59,.6)
        with self.assertRaises(ValueError):b.check_expired(1.61,.6)
        self.assertEqual(b.dropped_unmatched_by_stream,[0,0])

    def test_existing_exact_pair_is_not_discarded_by_newer_input(self):
        b = ExactPairBuffer()
        b.add(0,100,'odom1',1)
        b.add(1,100,'cloud1',1.01)
        b.add(0,200,'odom2',1.1)
        self.assertEqual(b.pairs(),[(100,'odom1','cloud1')])
        self.assertEqual(b.dropped_unmatched_by_stream,[0,0])

    def test_duplicate_regression_and_unbounded_pending_are_rejected(self):
        b = ExactPairBuffer(capacity=2)
        b.add(0,2,'a',1)
        with self.assertRaises(ValueError):b.add(0,2,'duplicate',1)
        with self.assertRaises(ValueError):b.add(0,1,'old',1)
        b.add(0,3,'b',1)
        with self.assertRaises(ValueError):b.add(0,4,'overflow',1)


class CloudLayout(unittest.TestCase):
    @staticmethod
    def cloud():
        # Two padded rows: a packed reshape would silently misread this.
        data = bytearray(32)
        for row,p in enumerate(([1,2,3],[4,5,6])):
            data[row*16:row*16+12] = np.array(p,dtype='<f4').tobytes()
        return SimpleNamespace(is_bigendian=False,width=1,height=2,point_step=12,row_step=16,data=data,
            fields=[SimpleNamespace(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))])

    def test_padded_organized_rows_read_correctly(self):
        np.testing.assert_array_equal(cloud_xyz(self.cloud()),[[1,2,3],[4,5,6]])

    def test_truncated_and_out_of_record_fields_rejected(self):
        c = self.cloud();c.data = c.data[:-1]
        with self.assertRaises(ValueError):cloud_xyz(c)
        c = self.cloud();c.fields[2].offset = 11
        with self.assertRaises(ValueError):cloud_xyz(c)

    def test_nonfinite_and_wrong_field_datatype_rejected(self):
        c = self.cloud();c.data[:4] = np.array([np.nan],dtype='<f4').tobytes()
        with self.assertRaises(ValueError):cloud_xyz(c)
        c = self.cloud();c.fields[0].datatype = 8
        with self.assertRaises(ValueError):cloud_xyz(c)


if __name__ == '__main__':
    unittest.main(verbosity=2)
