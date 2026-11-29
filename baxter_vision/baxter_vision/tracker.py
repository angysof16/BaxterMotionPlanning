#!/usr/bin/env python3
# Seguimiento simple de objetos en el mundo. Asocia, suaviza y confirma. No ROS
import cmath
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Track:
  id: int
  label: str
  pos: np.ndarray
  # periodo de simetria del yaw (None = sin yaw)
  period: float
  # yaw promediado como numero complejo (evita saltos en el wrap)
  zyaw: complex
  hits: int
  last_seen: float
  extra: dict = field( default_factory=dict )

  @property
  def yaw( self ):
    if self.period is None:
      return 0.0
    # end if
    return cmath.phase( self.zyaw ) * self.period / ( 2.0 * math.pi )
  # end def
# end class


class ObjectTracker:
  def __init__( self, alpha=0.4, assoc_dist=0.04, min_hits=3, timeout=1.0 ):
    self.alpha, self.assoc_dist = alpha, assoc_dist
    self.min_hits, self.timeout = min_hits, timeout
    self._tracks, self._next_id = [], 0
  # end def

  def update( self, measurements, now ):
    # measurements: lista de (label, pos[3], yaw, period, extra). Devuelve tracks confirmados
    used = set( )
    for label, pos, yaw, period, extra in measurements:
      pos = np.asarray( pos, dtype=float )
      z = cmath.exp( 1j * 2.0 * math.pi * yaw / period ) if period else 1.0 + 0j
      best, best_d = None, self.assoc_dist
      for t in self._tracks:
        if t.label != label or t.id in used:
          continue
        d = float( np.linalg.norm( t.pos[ :2 ] - pos[ :2 ] ) )
        if d < best_d:
          best, best_d = t, d
      # end for
      if best is None:
        best = Track( self._next_id, label, pos, period, z, 0, now )
        self._next_id += 1
        self._tracks.append( best )
      else:
        a = self.alpha
        best.pos = ( 1 - a ) * best.pos + a * pos
        best.zyaw = ( 1 - a ) * best.zyaw + a * z
      # end if
      best.hits += 1
      best.last_seen = now
      best.extra = extra
      used.add( best.id )
    # end for
    self._tracks = [ t for t in self._tracks if now - t.last_seen <= self.timeout]
    return [ t for t in self._tracks if t.hits >= self.min_hits]
  # end def
# end class
