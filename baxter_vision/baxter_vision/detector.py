#!/usr/bin/env python3
# Deteccion por color y forma con OpenCV - NO ROS
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class ColorRange:
  lower: tuple
  upper: tuple
  lower2: tuple = None  # el rojo envuelve el hue en 0/180 y necesita dos rangos
  upper2: tuple = None
# end class


@dataclass
class Detection:
  color: str
  # triangle | square | rectangle | circle | unknown
  shape: str
  # center (u, v) en pixeles
  center: tuple
  # area en pixeles^2
  area: float    
  # box 4x2, esquinas del rectangulo minimo, en pixeles     
  box: np.ndarray
  # angulo rad direccion del lado largo en la imagen
  axis_angle: float
  # (largo, corto) en pixeles
  size_px: tuple
# end class


# Punto de partida. Ajustalos con baxter_vision.tune sobre una foto real de tu escena.
DEFAULT_COLORS = {
  'red': ColorRange( ( 0, 120, 70 ), ( 10, 255, 255 ), ( 170, 120, 70 ), ( 180, 255, 255 ) ),
  'green': ColorRange( ( 40, 80, 60 ), ( 85, 255, 255 ) ),
  'blue': ColorRange( ( 100, 120, 60 ), ( 130, 255, 255 ) ),
  'yellow': ColorRange( ( 20, 100, 100 ), ( 35, 255, 255 ) ),
}


def color_mask( hsv, rng ):
  mask = cv2.inRange( hsv, np.array( rng.lower ), np.array( rng.upper ) )
  if rng.lower2 is not None and rng.upper2 is not None:
    mask |= cv2.inRange( hsv, np.array( rng.lower2 ), np.array( rng.upper2 ) )
  # end if
  return mask
# end def


def classify_shape( contour, edge_lengths, square_ratio=1.25 ):
  area = cv2.contourArea( contour )
  perim = cv2.arcLength( contour, True )
  if perim <= 0:
    return 'unknown'
  # end if
  circularity = 4.0 * math.pi * area / ( perim * perim )
  n = len( cv2.approxPolyDP( contour, 0.04 * perim, True ) )
  if n == 3:
    return 'triangle'
  # end if
  if n == 4:
    ratio = max( edge_lengths ) / max( 1e-6, min( edge_lengths ) )
    return 'square' if ratio < square_ratio else 'rectangle'
  # end if
  if circularity > 0.78:
    return 'circle'
  # end if
  return 'unknown'
# end def


def detect( bgr, colors, min_area=400.0, max_area=40000.0, roi=None, blur=5, kernel=5, border_margin=3 ):
  # Descarta contornos que tocan el borde de la imagen (o del roi) - estan cortados y su centroide no corresponde al objeto
  img, ox, oy = bgr, 0, 0
  if roi is not None and roi[ 2 ] > 0 and roi[ 3 ] > 0:
    ox, oy = int( roi[ 0 ] ), int( roi[ 1 ] )
    img = bgr[ oy:oy + int( roi[ 3 ] ), ox:ox + int( roi[ 2 ] ) ]
  # end if
  hsv = cv2.cvtColor( cv2.GaussianBlur( img, ( blur, blur ), 0 ), cv2.COLOR_BGR2HSV )
  k = cv2.getStructuringElement( cv2.MORPH_ELLIPSE, ( kernel, kernel ) )
  found = []
  for name, rng in colors.items( ):
    mask = color_mask( hsv, rng )
    mask = cv2.morphologyEx( mask, cv2.MORPH_OPEN, k )
    mask = cv2.morphologyEx( mask, cv2.MORPH_CLOSE, k )
    contours, _ = cv2.findContours( mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE )
    for c in contours:
      area = cv2.contourArea( c )
      if area < min_area or area > max_area:
        continue
      # end if
      bx, by, bw, bh = cv2.boundingRect( c )
      if ( bx <= border_margin or by <= border_margin or bx + bw >= img.shape[ 1 ] - border_margin or by + bh >= img.shape[ 0 ] - border_margin ):
        continue
      # end if
      m = cv2.moments( c )
      if m[ 'm00' ] <= 0:
        continue
      # end if
      center = ( m[ 'm10' ] / m[ 'm00' ] + ox, m[ 'm01' ] / m[ 'm00' ] + oy )
      box = cv2.boxPoints( cv2.minAreaRect( c ) ) + np.array( [ ox, oy ], dtype=np.float32 )
      edges = [ box[ 1 ] - box[ 0 ], box[ 2 ] - box[ 1 ] ]
      lens = [ float( np.linalg.norm( e ) ) for e in edges ]
      v = edges[ int( np.argmax( lens ) ) ]
      found.append( Detection(
        color=name, shape=classify_shape( c, lens ), center=center, area=area, box=box,
        axis_angle=math.atan2( float( v[ 1 ] ), float( v[ 0 ] ) ),
        size_px=( max( lens ), min( lens ) ) ) )
    # end for
  # end for
  return found
# end def


def draw_debug(bgr, detections, labels=None):
  # Dibuja cajas y etiquetas. lista opcional de texto extra por deteccion
  out = bgr.copy( )
  for i, d in enumerate( detections ):
    cv2.polylines( out, [ d.box.astype( np.int32 ) ], True, ( 0, 255, 0 ), 2 )
    cv2.circle( out, ( int( d.center[ 0 ] ), int( d.center[ 1 ] ) ), 4, ( 0, 0, 255 ), -1 )
    text = f'{ d.color } { d.shape }' + ( f' { labels[ i ] }' if labels else '' )
    cv2.putText( out, text, ( int( d.center[ 0 ] ) + 8, int( d.center[ 1 ] ) - 8 ), cv2.FONT_HERSHEY_SIMPLEX, 0.5, ( 255, 255, 255 ), 1, cv2.LINE_AA )
  # end for
  return out
# end def
