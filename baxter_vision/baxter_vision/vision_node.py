#!/usr/bin/env python3
"""Nodo de vision para pick and place con la camara de las wrists de Baxter.

Entrada   /baxter/right_hand_camera/image_raw  (lo publica baxter_bridge)
          TF  camera_frame -> target_frame      (robot_state_publisher + URDF)

Salida    /vision/detections    vision_msgs/Detection3DArray  (todos los objetos confirmados)
          /vision/target_pose   geometry_msgs/PoseStamped     (el objetivo elegido, en target_frame)
          /vision/debug_image   sensor_msgs/Image             (overlay para rqt_image_view)

La posicion sale de intersectar el rayo de cada pixel con el plano de la mesa. Por eso solo funca para objetos apoyados en la mesa, y la camara debe estar quieta al detectar
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovariance, Vector3
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import (Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose)
from rclpy.exceptions import ParameterUninitializedException

from .detector import ColorRange, detect, draw_debug
from .geometry import (CameraModel, box_size_on_plane, pixel_to_plane, pose_to_matrix, symmetry_period, wrap_yaw, yaw_on_plane)
from .tracker import ObjectTracker


class VisionNode( Node ):
  def __init__( self ):
    super( ).__init__( 'vision_node' )
    d = self.declare_parameter
    d( 'image_topic', '/baxter/right_hand_camera/image_raw' )
    d( 'camera_frame', 'right_hand_camera' )
    d( 'target_frame', 'world' )
    d( 'table_z', 0.636 )            # z de la superficie de la mesa en target_frame (m)
    d( 'object_height', 0.065 )     # alto de los objetos (m); se usa el punto medio
    d( 'K', [ 406.314, 0.0, 312.41, 0.0, 406.314, 172.97, 0.0, 0.0, 1.0 ] )
    d( 'D', [ 0.0165150874661, -0.0497674772114, 8.60160636983e-05, -0.000127671838404, 0.0122420877965 ] )
    d( 'min_area', 400.0 )
    d( 'max_area', 40000.0 )
    d( 'roi', [ 0, 0, 0, 0 ] )       # x, y, w, h. 0 = imagen completa
    d( 'colors', [ 'red', 'green', 'blue', 'yellow' ] )
    d( 'target_color', '' )        # '' = cualquiera
    d( 'target_shape', '' )
    d( 'min_hits', 3 )
    d( 'ema_alpha', 0.4 )
    d( 'assoc_dist', 0.04 )
    d( 'lost_timeout', 1.0 )
    d( 'publish_debug', True )

    p = lambda n: self.get_parameter( n ).value
    self.camera_frame, self.target_frame = p( 'camera_frame' ), p( 'target_frame' )
    self.plane_z = float( p( 'table_z' ) ) + float( p( 'object_height' ) ) / 2.0
    self.object_height = float( p( 'object_height' ) )
    self.min_area, self.max_area = float( p( 'min_area' ) ), float( p( 'max_area' ) )
    self.roi = tuple( p( 'roi' ) )
    self.target_color, self.target_shape = p( 'target_color' ), p( 'target_shape' )
    self.publish_debug = bool( p( 'publish_debug' ) )
    self.cam = CameraModel( p( 'K' ), p( 'D' ) )
    self.colors = self._load_colors( p( 'colors' ) )
    self.tracker = ObjectTracker( p( 'ema_alpha' ), p( 'assoc_dist' ), p( 'min_hits' ), p( 'lost_timeout' ) )
    self.tf_buffer = Buffer( )
    self.tf_listener = TransformListener( self.tf_buffer, self )
    self.det_pub = self.create_publisher( Detection3DArray, '/vision/detections', 10 )
    self.target_pub = self.create_publisher( PoseStamped, '/vision/target_pose', 10 )
    self.debug_pub = self.create_publisher( Image, '/vision/debug_image', 1 )
    self.create_subscription( Image, p( 'image_topic' ), self.on_image, qos_profile_sensor_data )
    self.get_logger( ).info(
      f'vision_node listo. colores={ list( self.colors ) } plano z={ self.plane_z:.3f } m '
      f'({ self.camera_frame } -> { self.target_frame })' )
  # end def

  def _load_colors( self, names ):
    """Lee hsv.<color>.{lower,upper,lower2,upper2} de los parametros."""
    colors = { }
    for name in names:
      vals = { }
      for key in ( 'lower', 'upper', 'lower2', 'upper2' ):
        full = f'hsv.{ name }.{ key }'
        self.declare_parameter( full, Parameter.Type.INTEGER_ARRAY )
        try:
          v = self.get_parameter( full ).value
        except ParameterUninitializedException:
          v = None
        vals[ key ] = tuple( int( x ) for x in v ) if v else None
      # end for
      if vals[ 'lower' ] is None or vals[ 'upper' ] is None:
        self.get_logger( ).warn( f'Color { name } sin hsv.{ name }.lower/upper, lo ignoro' )
        continue
      colors[ name ] = ColorRange( vals[ 'lower' ], vals[ 'upper' ], vals[ 'lower2' ], vals[ 'upper2' ] )
    # end for
    return colors
  # end def

  def _camera_matrix( self ):
    try:
      tf = self.tf_buffer.lookup_transform( self.target_frame, self.camera_frame, Time( ) )
    except TransformException as exc:
      self.get_logger( ).warn( f'Sin TF { self.target_frame } <- { self.camera_frame }: { exc }', throttle_duration_sec=2.0 )
      return None
    t, q = tf.transform.translation, tf.transform.rotation
    return pose_to_matrix( ( t.x, t.y, t.z ), ( q.x, q.y, q.z, q.w ) )
  # end def

  @staticmethod
  def _to_bgr( msg ):
    raw = np.frombuffer( msg.data, np.uint8 )
    if msg.encoding in ( 'bgr8', 'rgb8' ):
      img = raw.reshape( msg.height, msg.width, 3 )
      return img if msg.encoding == 'bgr8' else img[ :, :, ::-1 ].copy( )
    if msg.encoding in ( 'bgra8', 'rgba8' ):
      img = raw.reshape( msg.height, msg.width, 4 )[ :, :, :3 ]
      return img.copy( ) if msg.encoding == 'bgra8' else img[ :, :, ::-1 ].copy( )
    return None
  # end def

  @staticmethod
  def _bgr_to_msg( bgr, header ):
    out = Image( )
    out.header = header
    out.height, out.width = bgr.shape[ :2 ]
    out.encoding, out.is_bigendian, out.step = 'bgr8', 0, bgr.shape[ 1 ] * 3
    out.data = bgr.tobytes( )
    return out
  # end def

  def on_image( self, msg ):
    T = self._camera_matrix( )
    frame = self._to_bgr( msg )
    if T is None or frame is None:
      return
    dets = detect( frame, self.colors, self.min_area, self.max_area, self.roi )

    meas, kept, labels = [], [], []
    for det in dets:
      pos = pixel_to_plane( self.cam, T, det.center[0], det.center[1], self.plane_z )
      if pos is None:
        continue
      yaw = yaw_on_plane( self.cam, T, det.center, det.axis_angle, self.plane_z ) or 0.0
      yaw = wrap_yaw( yaw, det.shape )
      size = box_size_on_plane( self.cam, T, det.box, self.plane_z ) or ( 0.0, 0.0 )
      meas.append( ( f'{det.color}_{det.shape}', pos, yaw, symmetry_period( det.shape ), { 'size': size } ) )
      kept.append( det )
      labels.append( f'( { pos[ 0 ]:.2f },{ pos[ 1 ]:.2f } )' )
    # end for

    now = self.get_clock( ).now( ).nanoseconds * 1e-9
    tracks = self.tracker.update( meas, now )
    self._publish( tracks, msg.header.stamp, T[:3, 3] )
    if self.publish_debug:
      self.debug_pub.publish( self._bgr_to_msg( draw_debug( frame, kept, labels ), msg.header ) )
  # end def

  def _pose( self, track ):
    pose = Pose( )
    pose.position.x, pose.position.y, pose.position.z = ( float( v ) for v in track.pos )
    pose.orientation.z = math.sin( track.yaw / 2.0 )
    pose.orientation.w = math.cos( track.yaw / 2.0 )
    return pose
  # end def

  def _publish( self, tracks, stamp, cam_origin ):
    arr = Detection3DArray( )
    arr.header.stamp, arr.header.frame_id = stamp, self.target_frame
    for t in tracks:
      det = Detection3D( )
      det.header = arr.header
      det.id = str( t.id )
      hyp = ObjectHypothesisWithPose( )
      hyp.hypothesis = ObjectHypothesis( class_id=t.label, score=min( 1.0, t.hits / 10.0 ) )
      hyp.pose = PoseWithCovariance( pose=self._pose( t ) )
      det.results = [ hyp ]
      det.bbox.center = self._pose( t )
      length, short = t.extra.get( 'size', ( 0.0, 0.0 ) )
      det.bbox.size = Vector3( x=float( length ), y=float( short ), z=self.object_height )
      arr.detections.append( det )
    # end for
    self.det_pub.publish( arr )

    wanted = [ t for t in tracks
              if (not self.target_color or t.label.startswith( self.target_color + '_' ) )
              and (not self.target_shape or t.label.endswith( '_' + self.target_shape ) ) ]
    if wanted:
      best = min( wanted, key=lambda t: float( np.linalg.norm( t.pos[ :2 ] - cam_origin[ :2 ] ) ) )
      out = PoseStamped( )
      out.header = arr.header
      out.pose = self._pose( best )
      self.target_pub.publish( out )
  # end def
# end class


def main( args=None ):
  rclpy.init( args=args )
  node = VisionNode( )
  try:
    rclpy.spin( node )
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node( )
    rclpy.try_shutdown( )
# end def


if __name__ == '__main__':
  main( )
