#!/usr/bin/env python3
"""Afina la deteccion sobre una foto guardada, sin ROS ni robot.

  python3 -m baxter_vision.tune ~/baxter_verify/right_hand_camera.jpg
  python3 -m baxter_vision.tune foto.jpg --probe 320,200 --probe 410,180
"""
import argparse
import os

import cv2

from .detector import DEFAULT_COLORS, detect, draw_debug


def main( argv=None ):
  ap = argparse.ArgumentParser( )
  ap.add_argument( 'image' )
  ap.add_argument( '--probe', action='append', default=[], help='u,v: imprime el HSV de ese pixel (para elegir umbrales)' )
  ap.add_argument( '--min-area', type=float, default=400.0 )
  ap.add_argument( '--out', default=None )
  args = ap.parse_args( argv )

  bgr = cv2.imread( os.path.expanduser( args.image ) )
  if bgr is None:
    raise SystemExit( f'No pude leer { args.image }' )
  # end if
  hsv = cv2.cvtColor( bgr, cv2.COLOR_BGR2HSV )
  for p in args.probe:
    u, v = ( int( x ) for x in p.split( ',' ) )
    print( f'pixel ({ u },{ v })  HSV = { tuple( int( x ) for x in hsv[ v, u ] ) }' )
  # end for

  dets = detect( bgr, DEFAULT_COLORS, min_area=args.min_area )
  print( f'{ len( dets ) } detecciones' )
  for d in dets:
    print( f'  { d.color:7s } { d.shape:9s } centro=({ d.center[ 0 ]:.0f },{ d.center[ 1 ]:.0f }) '
      f'area={ d.area:.0f }px  lado={ d.size_px[ 0 ]:.0f }x{ d.size_px[ 1 ]:.0f }px' )
  # end for
  out = args.out or os.path.splitext( os.path.expanduser( args.image ) )[ 0 ] + '_debug.png'
  cv2.imwrite( out, draw_debug( bgr, dets ) )
  print( f'Overlay guardado en { out }' )
# end def


if __name__ == '__main__':
  main( )
