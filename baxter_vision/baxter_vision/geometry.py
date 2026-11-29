#!/usr/bin/env python3
# Pixel -> mundo con una camara monocular y un plano de mesa conocido. No ROS solo CV	
import math

import cv2
import numpy as np


class CameraModel:
  def __init__( self, K, D ):
    self.K = np.array( K, dtype=np.float64 ).reshape( 3, 3 )
    self.D = np.array( D, dtype=np.float64 ).reshape( -1 )
  # end def

  def pixel_to_ray( self, u, v ):
    # Rayo unitario en el frame optico (z hacia adelante), ya sin distorsion
    xn = cv2.undistortPoints( np.array( [ [ [ u, v ] ] ], dtype=np.float64 ), self.K, self.D )[ 0, 0 ]
    d = np.array( [xn[ 0 ], xn[ 1 ], 1.0 ] )
    return d / np.linalg.norm( d )
  # end def
# end class


def pose_to_matrix( t, q ):
  # t = (x, y, z), q = (x, y, z, w) -> matriz homogenea 4x4
  x, y, z, w = q
  n = x * x + y * y + z * z + w * w
  s = 2.0 / n
  R = np.array( [
    [ 1 - s * ( y * y + z * z ), s * ( x * y - z * w ),     s * ( x * z + y * w ) ],
    [ s * ( x * y + z * w ),     1 - s * ( x * x + z * z ), s * ( y * z - x * w ) ],
    [ s * ( x * z - y * w ),     s * ( y * z + x * w ),     1 - s * ( x * x + y * y ) ] ] )
  T = np.eye( 4 )
  T[ :3, :3 ] = R
  T[ :3, 3 ] = t
  return T
# end def


def pixel_to_plane( cam, T_world_cam, u, v, plane_z ):
  # Intersecta el rayo del pixel (u, v) con el plano z = plane_z (frame mundo)
  d = T_world_cam[ :3, :3 ] @ cam.pixel_to_ray( u, v )
  o = T_world_cam[ :3, 3 ]
  if abs( d[ 2 ] ) < 1e-6:
    return None
  # end if
  s = ( plane_z - o[ 2 ] ) / d[ 2 ]
  if s <= 0:
    return None  # el plano queda detras de la camara
  # end if
  return o + s * d
# end def


def yaw_on_plane( cam, T_world_cam, center_px, image_angle, plane_z, step_px=20.0 ):
  # Yaw en mundo de un eje dibujado en la imagen (manda dos rayos y mide la direccion)
  p0 = pixel_to_plane( cam, T_world_cam, center_px[ 0 ], center_px[ 1 ], plane_z )
  p1 = pixel_to_plane( cam, T_world_cam,
                      center_px[ 0 ] + step_px * math.cos( image_angle ),
                      center_px[ 1 ] + step_px * math.sin( image_angle ), plane_z )
  if p0 is None or p1 is None:
    return None
  # end if
  return math.atan2( p1[1] - p0[1], p1[0] - p0[0] )
# end def


def box_size_on_plane( cam, T_world_cam, box_px, plane_z ):
  # (largo, corto) en metros del rectangulo minimo proyectado al plano
  pts = [ pixel_to_plane( cam, T_world_cam, p[ 0 ], p[ 1 ], plane_z ) for p in box_px ]
  if any( p is None for p in pts ):
    return None
  # end if
  e = sorted( [ np.linalg.norm( pts[ 1 ] - pts[ 0 ] ), np.linalg.norm( pts[ 2 ] - pts[ 1 ] ) ], reverse=True )
  return float( e[ 0 ] ), float( e[ 1 ] )
# end def


def wrap_yaw( yaw, shape ):
  #Reduce el yaw segun la simetria de la figura (el agarre es equivalente)
  if shape == 'square':
    period = math.pi / 2.0
  elif shape == 'rectangle':
    period = math.pi
  else:
    return 0.0
  return ( yaw + period / 2.0 ) % period - period / 2.0
# end def


def symmetry_period( shape ):
  return { 'square': math.pi / 2.0, 'rectangle': math.pi }.get( shape )
# end def
