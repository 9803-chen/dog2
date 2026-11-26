#!/usr/bin/env python3
"""Full SE3 LiDAR/IMU state adapter, with fixed gravity reference and no control."""
import collections
import array
import json
import os
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from terrain_math import stamp_ns, cloud_xyz, rotation, quaternion, rigid, base_pose, gravity_alignment, ExactPairBuffer


class Adapter(Node):
    def __init__(self):
        if (os.environ.get('ROS_DOMAIN_ID') != '102' or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
                or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'):
            raise RuntimeError('Terrain adapter requires private domain102/localhost/FastDDS')
        super().__init__('terrain_lio_state_adapter')
        path = Path(self.declare_parameter('calibration_file', '/ota/calibration_results.yaml').value)
        data = yaml.safe_load(path.read_text())['extrinsic_transforms']
        self.Tbi = rigid(data['imu_front_to_base'])
        self.Tib = np.linalg.inv(self.Tbi)
        self.Til = rigid(data['lidar_front_to_imu_front'])
        self.alignment = None
        self.fault = None
        self.ended = False
        self.init_reason = 'Awaiting two seconds of stationary IMU and exact-time LIO/cloud pairs'
        self.imu_window = collections.deque(maxlen=600)
        self.last_imu_stamp = -1
        self.imu_input_count = 0
        self.zero_clock_skips = 0
        self.last_imu_arrival = None
        self.last_output = None
        self.last_pair_arrival = None
        self.began = time.monotonic()
        self.pairs = ExactPairBuffer(capacity=10)
        self.count = 0
        self.input_counts = [0,0]
        self.input_wall = [None,None]
        self.process_ms = collections.deque(maxlen=200)
        self.alignment_audit = None
        self.odom_pub = self.create_publisher(Odometry, '/terrain/odom', 10)
        self.points_pub = self.create_publisher(PointCloud2, '/terrain/points_odom', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/terrain/state_status', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform([
            self.transform('terrain_base','terrain_imu',self.Tbi,self.get_clock().now().to_msg()),
            self.transform('terrain_imu','terrain_lidar',self.Til,self.get_clock().now().to_msg())])
        self.create_subscription(Imu, '/front_lidar/imu', self.imu,
                                 QoSProfile(depth=400,reliability=ReliabilityPolicy.RELIABLE))
        # Streaming sensor state: preserve latest observations rather than
        # waiting behind a lost reliable sample. ExactPairBuffer explicitly
        # counts/discards unmatched samples; it never pairs approximate stamps.
        odom_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        cloud_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/terrain/lio/odom', lambda m:self.input(0,m), odom_qos)
        self.create_subscription(PointCloud2, '/terrain/lio/body_cloud', lambda m:self.input(1,m), cloud_qos)
        self.create_service(Trigger, '/terrain/end_preview', self.end_preview)
        self.create_timer(.2, self.watchdog)
        self.create_timer(1., self.report)

    @staticmethod
    def transform(parent, child, T, stamp):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float,T[:3,3])
        q = quaternion(T[:3,:3])
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float,q)
        return t

    def fail(self, reason):
        if self.fault is None:
            self.fault = str(reason)
            self.get_logger().error('Latched state FAULT: ' + self.fault)
            self.report()

    def fresh(self, stamp, discard_stale_lio=False):
        now = self.get_clock().now().nanoseconds
        sim = bool(self.get_parameter('use_sim_time').value)
        if sim and now == 0:
            # /clock discovery can lag the first replayed sensor messages.
            # Do not validate, pair or publish samples against an unset clock.
            # The existing 30-second startup watchdog still bounds this wait.
            self.zero_clock_skips += 1
            self.init_reason = 'Waiting for first nonzero simulated /clock'
            return False
        age = now - stamp
        if discard_stale_lio and age > 1_000_000_000:
            self.init_reason = f'Waiting for fresh LIO/cloud; discarded sample aged {age * 1e-9:.3f}s'
            return False
        if age > 1_000_000_000 or age < -100_000_000:
            raise ValueError('LIO/IMU timestamp stale or in the future: '
                             f'now_ns={now}, stamp_ns={stamp}, age_ns={now-stamp}, use_sim_time={sim}')
        return True

    def end_preview(self, request, response):
        if self.fault is not None:
            response.success = False
            response.message = 'Preview already FAULT; ending cannot clear the fault: ' + self.fault
            return response
        self.ended = True
        self.pairs.pending = [{}, {}]
        response.success = True
        response.message = 'ENDED_PREVIEW: trusted outputs stopped; explicit session restart required; no actuator interface'
        self.report()
        return response

    def imu(self, message):
        if self.fault or self.ended:
            return
        try:
            if message.header.frame_id != 'livox_frame':
                raise ValueError('Raw IMU mounting frame changed')
            stamp = stamp_ns(message.header.stamp)
            if not self.fresh(stamp):
                return
            if stamp <= self.last_imu_stamp:
                raise ValueError('IMU time repeated or moved backwards')
            if self.last_imu_stamp > 0 and stamp - self.last_imu_stamp > 200_000_000:
                raise ValueError('IMU input gap exceeds 0.2 seconds: '
                                 f'previous_ns={self.last_imu_stamp}, current_ns={stamp}, gap_ns={stamp-self.last_imu_stamp}')
            vals = np.array([message.linear_acceleration.x,message.linear_acceleration.y,message.linear_acceleration.z,
                             message.angular_velocity.x,message.angular_velocity.y,message.angular_velocity.z])
            if not np.isfinite(vals).all():
                raise ValueError('Nonfinite IMU values')
            self.last_imu_stamp = stamp
            self.imu_input_count += 1
            self.last_imu_arrival = time.monotonic()
            if self.alignment is None:
                self.imu_window.append((stamp,vals))
        except Exception as error:
            self.fail(error)

    def stationary(self, lio_stamp):
        # Mapping and DDS can deliver LIO after newer IMU samples arrive.
        # Estimate gravity from the stationary interval preceding this pose.
        window = [(stamp, vals) for stamp, vals in self.imu_window if stamp <= lio_stamp]
        if len(window) < 300 or window[-1][0] - window[0][0] < 2_000_000_000:
            self.init_reason = 'Collecting >=300 IMU samples covering >=2 seconds before LIO'
            return None
        gap = lio_stamp - window[-1][0]
        if gap > 200_000_000:
            self.init_reason = f'Waiting for IMU within 0.2s of LIO; gap {gap * 1e-9:.3f}s'
            return None
        values = np.array([v for _,v in window])
        mean = values.mean(axis=0)
        std = values.std(axis=0)
        norm = np.linalg.norm(mean[:3])
        # Raw factory Mid360 acceleration was audited in g, not SI m/s^2.
        # These are engineering gates, not statistically calibrated guarantees.
        if not .8 < norm < 1.2:
            raise ValueError('Raw IMU acceleration no longer matches audited g units')
        if np.max(std[:3]) >= .05 or np.linalg.norm(mean[3:]) >= .06 or np.max(std[3:]) >= .06:
            self.init_reason = 'Stationary IMU gate not met; keep robot still'
            return None
        self.alignment_audit = {'mean_accel_g':mean[:3].tolist(), 'accel_std_g':std[:3].tolist(),
                                'gyro_mean_rad_s':mean[3:].tolist(),'gyro_std_rad_s':std[3:].tolist(),
                                'samples':len(values),'span_seconds':(window[-1][0]-window[0][0])*1e-9,
                                'imu_to_lio_seconds':gap*1e-9}
        return mean[:3]

    def input(self, stream, message):
        self.input_counts[stream] += 1
        self.input_wall[stream] = time.monotonic()
        if self.fault or self.ended:
            return
        try:
            stamp = stamp_ns(message.header.stamp)
            if not self.fresh(stamp, discard_stale_lio=self.alignment is None):
                return
            self.pairs.add(stream, stamp, message, time.monotonic())
            for matched, odom, cloud in self.pairs.pairs():
                self.process(matched,odom,cloud)
        except Exception as error:
            self.fail(error)

    def process(self, stamp, odom, cloud):
        began_process = time.monotonic()
        if self.fault or self.ended:
            return
        self.last_pair_arrival = time.monotonic()
        if odom.header.frame_id != 'camera_init' or odom.child_frame_id != 'body' or cloud.header.frame_id != 'body':
            raise ValueError('LIO frame contract changed')
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        Twi = np.eye(4)
        Twi[:3,:3] = rotation([q.x,q.y,q.z,q.w])
        Twi[:3,3] = [p.x,p.y,p.z]
        rigid(Twi)
        xyz = cloud_xyz(cloud)
        if self.alignment is None:
            mean = self.stationary(stamp)
            if mean is None:
                return
            self.alignment = gravity_alignment(Twi,self.Tbi,mean)
            self.get_logger().info('Fixed gravity reference established; PREVIEW_ONLY; no actuator interface')
        Twb = Twi @ self.Tib
        Tob = self.alignment @ Twb
        if self.last_output:
            old_stamp, old_pose = self.last_output
            dt = (stamp-old_stamp)*1e-9
            if dt <= 0 or dt > 1:
                raise ValueError('Output time did not increase continuously')
            speed = np.linalg.norm(Tob[:3,3]-old_pose[:3,3])/dt
            angle = np.arccos(np.clip((np.trace(old_pose[:3,:3].T@Tob[:3,:3])-1)/2,-1,1))
            if speed > 2 or angle/dt > 3:
                raise ValueError('LIO state discontinuity exceeds preview gates')
        C = np.array(odom.pose.covariance).reshape(6,6)
        if not np.isfinite(C).all() or np.any(np.diag(C) < 0):
            raise ValueError('Invalid input model covariance')
        # Nominal covariance only: upstream publishes covariance one frame late,
        # and model/mounting uncertainty is uncalibrated. Status reports this.
        A = self.alignment[:3,:3]
        lever = Twb[:3,3]-Twi[:3,3]
        x,y,z = lever
        skew = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        J = np.zeros((6,6)); J[:3,:3]=A; J[:3,3:]=-A@skew; J[3:,3:]=A
        output = Odometry()
        output.header.stamp = odom.header.stamp
        output.header.frame_id = 'terrain_odom'
        output.child_frame_id = 'terrain_base'
        output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = map(float,Tob[:3,3])
        qo = quaternion(Tob[:3,:3])
        output.pose.pose.orientation.x,output.pose.pose.orientation.y,output.pose.pose.orientation.z,output.pose.pose.orientation.w = map(float,qo)
        output.pose.covariance = (J@C@J.T).ravel().tolist()
        if self.last_output:
            dt = (stamp-self.last_output[0])*1e-9
            vel = Tob[:3,:3].T @ ((Tob[:3,3]-self.last_output[1][:3,3])/dt)
            output.twist.twist.linear.x,output.twist.twist.linear.y,output.twist.twist.linear.z = map(float,vel)
            delta=self.last_output[1][:3,:3].T@Tob[:3,:3]
            angular=Rotation.from_matrix(delta).as_rotvec()/dt
            output.twist.twist.angular.x,output.twist.twist.angular.y,output.twist.twist.angular.z=map(float,angular)
        # Body cloud is already in the IMU end-of-scan frame. Transform once.
        Toi = self.alignment @ Twi
        transformed = np.asarray(xyz @ Toi[:3,:3].T + Toi[:3,3],dtype='<f4')
        if not np.isfinite(transformed).all():
            raise ValueError('Transformed point cloud invalid')
        points = PointCloud2()
        points.header = output.header
        points.height,points.width = 1,len(transformed)
        points.fields = [PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z'))]
        points.is_bigendian=False;points.is_dense=True;points.point_step=12;points.row_step=12*points.width
        points.data = array.array('B', transformed.tobytes())
        self.tf.sendTransform(self.transform('terrain_odom','terrain_base',Tob,odom.header.stamp))
        self.odom_pub.publish(output)
        self.points_pub.publish(points)
        self.last_output = (stamp,Tob.copy())
        self.count += 1
        self.process_ms.append((time.monotonic()-began_process)*1000)

    def watchdog(self):
        if self.fault:
            raise RuntimeError('LIO state session failed: ' + self.fault)
        if self.ended:
            return
        try:
            now = time.monotonic()
            self.pairs.check_expired(now)
            if self.alignment is None:
                if now-self.began > 30:
                    raise ValueError('Stationary initialization did not complete within 30 seconds')
            elif (self.last_imu_arrival is None or now-self.last_imu_arrival > .5
                    or self.last_pair_arrival is None or now-self.last_pair_arrival > 1):
                raise ValueError('Input stream stalled; explicit session restart required')
        except Exception as error:
            self.fail(error)

    def report(self):
        state = 'FAULT' if self.fault else ('ENDED_PREVIEW' if self.ended else ('PREVIEW_ONLY' if self.alignment is not None else 'INITIALIZING'))
        self.status_pub.publish(String(data=json.dumps({'state':state,'fault':self.fault,'actuator_connected':False,
            'calibrated_quality':False,'motion_allowed':False,'pairs_published':self.count,'map_epoch':0,
            'global_loop_closure':False,'gravity_gate_calibrated':False,'stationary_gate_calibrated':False,
            'raw_acceleration_units':'g (factory audit)','covariance':'nominal upstream model, one-frame late; not calibrated',
            'initialization':self.init_reason if self.alignment is None else self.alignment_audit,
            'height_reference':'initial base origin; not a calibrated ground plane',
            'twist_angular':'body-frame finite difference of consecutive LIO orientations',
            'zero_sim_clock_samples_skipped':self.zero_clock_skips,
            'last_pair_input_stamps_ns':self.pairs.last,
            'input_callback_counts':self.input_counts,
            'input_callback_wall':self.input_wall,
            'process_ms_max_recent':max(self.process_ms,default=0),
            'lio_input_qos':'odom best_effort_keep_last_5; body_cloud reliable_keep_last_3; exact-time loss accounting',
            'imu_input_qos':'reliable_keep_last_400; freshness and gap gates unchanged',
            'imu_samples_accepted':self.imu_input_count,
            'dropped_unmatched_by_stream':self.pairs.dropped_unmatched_by_stream,
            'pending_pair_stamps_ns':[sorted(p) for p in self.pairs.pending],
            'pending_pairs':[len(p) for p in self.pairs.pending]})))


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
