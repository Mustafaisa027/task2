import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool,Float32,Int32,String
from cv_bridge import CvBridge
from message_filters import Subscriber,ApproximateTimeSynchronizer
from tf2_ros import Buffer,TransformListener,TransformException
from tf2_geometry_msgs import do_transform_point
from gelidonya_task3_interfaces.msg import MarkerObservation
from .berth_occupancy import (
    BERTH_NAMES,
    EmptyBerthTracker,
    OccupancyConfig,
    analyze_all_berths,
    draw_berth_debug,
    resolve_normal_berth_rois,
)
from .depth_fusion import robust_depth
from .parkur_adapter import load_detector
from .final_clearance import FinalClearanceEstimator,anchor_structure_points,transform_to_matrix,ClearanceEstimate

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('task3_perception')
        defaults={'rgb_topic':'/zed/zed_node/rgb/color/rect/image','depth_topic':'/zed/zed_node/depth/depth_registered','camera_info_topic':'/zed/zed_node/rgb/color/rect/camera_info','base_frame':'base_link','parkur3_path':'/home/gelidonya_2/Downloads/parkur3.py','marker_size_m':0.0,'depth_polygon_shrink':.72,'depth_min_m':.25,'depth_max_m':12.,'depth_min_valid_ratio':.35,'depth_mad_scale':3.5,'pnp_stereo_disagreement_m':.75,
                  'berth_min_valid_depth_ratio':.45,'berth_confirmation_frames':10,'berth_stale_timeout_sec':1.0,'berth_candidate_reset_behavior':'restart','berth_clear_lock_on_stale':True,'berth_roi_near_marker_scale':1.0,'berth_roi_depth_spacing_scale':.90,'berth_geometry_max_spacing_ratio':2.5,'berth_background_quantile':.80,'berth_foreground_abs_delta_m':.45,'berth_foreground_relative_delta':.12,'berth_occupied_min_foreground_ratio':.10,'berth_empty_max_foreground_ratio':.03,'berth_empty_max_relative_mad':.08,'berth_grid_size':3,'berth_min_valid_cells':5,'berth_min_foreground_cells':2,'berth_cell_foreground_ratio':.12,'berth_min_cell_samples':12,'wall_bow_extent_m':.525,'wall_min_valid_ratio':.35,'wall_min_inlier_ratio':.55,'wall_max_residual_m':.12,'wall_max_normal_z':.45,'wall_min_forward_normal':.35,'wall_max_jump_m':.75,'wall_structure_band_scale':1.5,'wall_sample_stride':4,'camera_info_timeout_sec':2.0}
        for k,v in defaults.items(): self.declare_parameter(k,v)
        self.bridge=CvBridge(); self.info=None; self.info_received_at=None; self.detector=None; self.tf=Buffer(); self.listener=TransformListener(self.tf,self); self.selected_berth='none'
        self.pub=self.create_publisher(MarkerObservation,'/task3/marker_observation',10); self.debug=self.create_publisher(Image,'/task3/debug_image',2)
        self.berth_pubs={name:self.create_publisher(String,f'/task3/berth_{name}_occupancy',10) for name in BERTH_NAMES}
        self.berth_candidate_pub=self.create_publisher(String,'/task3/empty_berth_candidate',10); self.berth_count_pub=self.create_publisher(Int32,'/task3/empty_berth_confirmation_count',10); self.berth_locked_pub=self.create_publisher(String,'/task3/empty_berth_locked',10); self.berth_reason_pub=self.create_publisher(String,'/task3/empty_berth_reason',10)
        self.wall_valid_pub=self.create_publisher(Bool,'/task3/wall_clearance_valid',10); self.wall_reason_pub=self.create_publisher(String,'/task3/wall_clearance_reason',10); self.wall_distance_pub=self.create_publisher(Float32,'/task3/wall_distance_base_m',10); self.bow_clearance_pub=self.create_publisher(Float32,'/task3/bow_wall_clearance_m',10); self.wall_age_pub=self.create_publisher(Float32,'/task3/wall_clearance_age_sec',10)
        self.wall_estimator=FinalClearanceEstimator(self.p('wall_bow_extent_m'),self.p('wall_min_valid_ratio'),self.p('wall_min_inlier_ratio'),self.p('wall_max_residual_m'),self.p('wall_max_normal_z'),self.p('wall_min_forward_normal'),self.p('wall_max_jump_m'))
        self.berth_config=OccupancyConfig(min_depth_m=self.p('depth_min_m'),max_depth_m=self.p('depth_max_m'),min_valid_ratio=self.p('berth_min_valid_depth_ratio'),background_quantile=self.p('berth_background_quantile'),foreground_abs_delta_m=self.p('berth_foreground_abs_delta_m'),foreground_relative_delta=self.p('berth_foreground_relative_delta'),occupied_min_foreground_ratio=self.p('berth_occupied_min_foreground_ratio'),empty_max_foreground_ratio=self.p('berth_empty_max_foreground_ratio'),empty_max_relative_mad=self.p('berth_empty_max_relative_mad'),grid_size=self.p('berth_grid_size'),min_valid_cells=self.p('berth_min_valid_cells'),min_foreground_cells=self.p('berth_min_foreground_cells'),cell_foreground_ratio=self.p('berth_cell_foreground_ratio'),min_cell_samples=self.p('berth_min_cell_samples'))
        self.berth_tracker=EmptyBerthTracker(self.p('berth_confirmation_frames'),self.p('berth_stale_timeout_sec'),self.p('berth_candidate_reset_behavior'),self.p('berth_clear_lock_on_stale'))
        self.create_subscription(CameraInfo,self.p('camera_info_topic'),self.on_info,10)
        self.create_subscription(String,'/task3/selected_berth',lambda msg:setattr(self,'selected_berth',msg.data if msg.data in ('left','right') else 'none'),10)
        rgb=Subscriber(self,Image,self.p('rgb_topic')); depth=Subscriber(self,Image,self.p('depth_topic'))
        self.sync=ApproximateTimeSynchronizer([rgb,depth],queue_size=10,slop=.08); self.sync.registerCallback(self.on_images)
        self.berth_stale_timer=self.create_timer(.2,self.on_berth_stale_timer)
    def p(self,n): return self.get_parameter(n).value
    def on_info(self,msg):
        self.info=msg; self.info_received_at=self.now()
        if self.detector is None:
            marker_size=self.p('marker_size_m')
            if marker_size<=0: self.get_logger().warning('marker_size_m is TODO; 2D detection enabled, metric PnP disabled')
            try: self.detector=load_detector(self.p('parkur3_path'),marker_size,msg.k,msg.d)
            except Exception as e: self.get_logger().error(str(e))
    def on_images(self,rgb_msg,depth_msg):
        if self.detector is None or self.info is None: return
        try: rgb=self.bridge.imgmsg_to_cv2(rgb_msg,'bgr8'); depth=self.bridge.imgmsg_to_cv2(depth_msg,'passthrough')
        except Exception as e: self.get_logger().warning(f'cv_bridge: {e}'); return
        if depth_msg.encoding=='16UC1': depth=np.asarray(depth,dtype=float)*.001
        detections=self.detector.detect(rgb); K=np.asarray(self.info.k).reshape(3,3)
        for d in detections:
            z=robust_depth(depth,d.corners,K,self.p('depth_polygon_shrink'),self.p('depth_min_m'),self.p('depth_max_m'),self.p('depth_min_valid_ratio'),self.p('depth_mad_scale'))
            m=MarkerObservation(); m.header=rgb_msg.header; m.marker_id=d.marker_id; m.task=d.task; m.position=d.position
            m.corners=np.asarray(d.corners).reshape(-1).tolist(); m.center_pixel=list(d.center_px); m.pixel_error_x_norm=d.pixel_error_x_norm
            if d.rvec is not None: m.pnp_rvec=np.asarray(d.rvec).reshape(3).tolist(); m.pnp_tvec=np.asarray(d.tvec).reshape(3).tolist(); m.reprojection_error_px=float(d.reprojection_error_px)
            m.stereo_depth_m=float(z.depth_m); m.valid_depth_ratio=float(z.valid_ratio); m.stereo_valid=z.valid
            if z.valid:
                ps=PointStamped(); ps.header=rgb_msg.header; ps.point.x,ps.point.y,ps.point.z=z.point_optical
                try:
                    tr=self.tf.lookup_transform(self.p('base_frame'),rgb_msg.header.frame_id,rclpy.time.Time.from_msg(rgb_msg.header.stamp)); pb=do_transform_point(ps,tr); m.stereo_point=pb.point
                except TransformException as e: m.stereo_valid=False; self.get_logger().warning(f'missing camera->base_link TF: {e}',throttle_duration_sec=2.)
            if z.valid and d.tvec is not None: m.pose_confidence_degraded=abs(float(np.asarray(d.tvec).reshape(3)[2])-z.depth_m)>self.p('pnp_stereo_disagreement_m')
            self.pub.publish(m)
        self.publish_wall_clearance(depth,detections,K,rgb_msg)
        resolution=resolve_normal_berth_rois(detections,rgb.shape,self.p('berth_roi_near_marker_scale'),self.p('berth_roi_depth_spacing_scale'),self.p('berth_geometry_max_spacing_ratio'))
        evidence=analyze_all_berths(depth,resolution,self.berth_config)
        prerequisite_reason=resolution.reason if not resolution.valid else '; '.join(f'{name}: {evidence[name].reason}' for name in BERTH_NAMES if evidence[name].state.value=='unknown')
        decision=self.berth_tracker.update(evidence,self.now(),prerequisite_reason)
        self.publish_berth_decision(decision)
        annotated=self.detector.annotate(rgb,detections)
        draw_berth_debug(annotated,resolution,decision,self.p('berth_confirmation_frames'))
        debug_msg=self.bridge.cv2_to_imgmsg(annotated,'bgr8'); debug_msg.header=rgb_msg.header; self.debug.publish(debug_msg)
    def now(self): return self.get_clock().now().nanoseconds/1e9
    def publish_wall_clearance(self,depth,detections,K,rgb_msg):
        stamp=float(rgb_msg.header.stamp.sec)+float(rgb_msg.header.stamp.nanosec)*1e-9
        result=ClearanceEstimate(False,'no selected berth or parallel structure',stamp=stamp)
        parallel_positions={getattr(item,'position','') for item in detections if getattr(item,'task','')=='parallel'}
        pair=('left','middle') if self.selected_berth=='left' else ('middle','right') if self.selected_berth=='right' else ('left','right') if {'left','right'}.issubset(parallel_positions) else None
        task='berth' if self.selected_berth in ('left','right') else 'parallel'
        if pair is not None:
            if self.info_received_at is None or self.now()-self.info_received_at>self.p('camera_info_timeout_sec'):
                result=ClearanceEstimate(False,'CameraInfo stale',stamp=stamp)
            else:
                grouped={name:[] for name in ('left','middle','right')}
                for detection in detections:
                    position=getattr(detection,'position','')
                    if getattr(detection,'task','')==task and position in grouped:grouped[position].append(np.asarray(detection.corners,float))
                missing=next((name for name in pair if not grouped[name]),None)
                if missing:result=ClearanceEstimate(False,f'waiting for {missing} wall anchor',stamp=stamp)
                else:
                    try:
                        transform=self.tf.lookup_transform(self.p('base_frame'),rgb_msg.header.frame_id,rclpy.time.Time.from_msg(rgb_msg.header.stamp))
                        left=np.median(np.asarray(grouped[pair[0]]),axis=0); right=np.median(np.asarray(grouped[pair[1]]),axis=0)
                        points,total=anchor_structure_points(depth,K,left,right,transform_to_matrix(transform.transform),self.p('depth_min_m'),self.p('depth_max_m'),self.p('wall_structure_band_scale'),self.p('wall_sample_stride'))
                        result=self.wall_estimator.estimate_points(points,total,stamp)
                    except (TransformException,ValueError) as exc:result=ClearanceEstimate(False,f'wall TF/geometry unavailable: {exc}',stamp=stamp)
        self.wall_valid_pub.publish(Bool(data=result.valid)); self.wall_reason_pub.publish(String(data=result.reason)); self.wall_age_pub.publish(Float32(data=max(0.,self.now()-result.stamp)))
        if result.valid:self.wall_distance_pub.publish(Float32(data=result.wall_distance_base_m)); self.bow_clearance_pub.publish(Float32(data=result.bow_clearance_m))
    def publish_berth_decision(self,decision):
        for name in BERTH_NAMES:self.berth_pubs[name].publish(String(data=decision.states[name]))
        self.berth_candidate_pub.publish(String(data=decision.candidate)); self.berth_count_pub.publish(Int32(data=decision.confirmation_count)); self.berth_locked_pub.publish(String(data=decision.locked)); self.berth_reason_pub.publish(String(data=decision.reason))
    def on_berth_stale_timer(self):
        if self.berth_tracker.expire(self.now()):self.publish_berth_decision(self.berth_tracker.stale_snapshot())

def main():
    rclpy.init(); n=PerceptionNode()
    try:rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
