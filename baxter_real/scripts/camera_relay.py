#!/usr/bin/env python3
import base64

import rclpy
import roslibpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class CameraRelay( Node ):
  def __init__( self ):
    super( ).__init__( 'camera_relay' )
    self.declare_parameter( 'host', 'localhost' )
    self.declare_parameter( 'port', 9090 )
    self.declare_parameter( 'src_topic', '/cam_right/compressed' )
    self.declare_parameter( 'out_topic', '/right_hand_camera/image/compressed' )
    self.declare_parameter( 'frame_id', 'right_hand_camera' )
    self.declare_parameter( 'throttle_ms', 0 )

    self.frame_id = self.get_parameter( 'frame_id' ).value
    out_topic = self.get_parameter( 'out_topic' ).value
    src_topic = self.get_parameter( 'src_topic' ).value

    self.pub = self.create_publisher( CompressedImage, out_topic, 1 )
    self.count = 0

    self.client = roslibpy.Ros( host=self.get_parameter( 'host' ).value, port=int( self.get_parameter( 'port' ).value ) )
    self.client.run( timeout=10 )

    self.sub = roslibpy.Topic(
      self.client, src_topic, 'sensor_msgs/CompressedImage',
      queue_length=1,
      throttle_rate=int( self.get_parameter( 'throttle_ms' ).value ) )
    self.sub.subscribe( self._on_msg )

    self.create_timer( 5.0, self._report )
    self.get_logger( ).info( f'{ src_topic } (rosbridge) -> { out_topic }' )
  # end def

  def _on_msg( self, msg ):
    try:
      out = CompressedImage( )
      # el reloj del robot esta en 2014, se re-estampa con el del host
      out.header.stamp = self.get_clock( ).now( ).to_msg( )
      out.header.frame_id = self.frame_id
      out.format = msg[ 'format' ]
      out.data = base64.b64decode( msg[ 'data' ] )
      self.pub.publish( out )
      self.count += 1
    except Exception as e:
      self.get_logger( ).warn( f'frame descartado: { e }' )
    # end try
  # end def

  def _report( self ):
    self.get_logger( ).info( f'{ self.count / 5.0:.1f } frames/s' )
    self.count = 0
  # end def

  def destroy_node( self ):
    try:
      self.sub.unsubscribe( )
      self.client.terminate( )
    except Exception:
      pass
    # end try
    super( ).destroy_node( )
  # end def
# end class


def main( ):
  rclpy.init( )
  node = CameraRelay( )
  try:
      rclpy.spin( node )
  except KeyboardInterrupt:
      pass
  finally:
    node.destroy_node( )
    if rclpy.ok( ):
      rclpy.shutdown( )
    # end if
  # end try
# end def


if __name__ == '__main__':
  main( )

