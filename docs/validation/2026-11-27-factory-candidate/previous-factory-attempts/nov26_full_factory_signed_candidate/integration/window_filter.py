"""Bounded local Grid Markov belief on a global, unchanged learned map.

This is local tracking, not global kidnapped-robot recovery. Recentring copies
the existing distribution, and rejects a crop that would discard appreciable
probability. No simulator pose or artificial reinitialisation is used.
"""
import math
import numpy as np
from localisation import GridMap, GridMarkov


class WindowMarkov:
    def __init__(self, grid, window_m=12., max_discarded_mass=1e-6, **settings):
        if window_m <= 2 or not 0 <= max_discarded_mass <= 1e-4:
            raise ValueError('Invalid local tracking window')
        self.map = grid
        self.window = math.ceil(window_m/grid.resolution)
        self.tolerance = max_discarded_mass
        self.settings = settings
        self.local = None
        self.discarded_mass = 0.
        self.recentres = 0

    @property
    def bin_width(self):
        return self.local.bin_width

    def _make(self, pose):
        cell = np.floor((np.asarray(pose[:2])-self.map.origin)/self.map.resolution).astype(int)
        widths = np.array([self.map.width, self.map.height])
        lo = np.maximum(0, np.minimum(cell-self.window//2, np.maximum(0,widths-self.window)))
        hi = np.minimum(widths,lo+self.window)
        x,y = lo; xx,yy = hi
        # GridMap's global distance field must not be recomputed at artificial
        # tile boundaries, which would create fictitious walls or lose walls.
        tile = object.__new__(GridMap)
        tile.data = self.map.data[y:yy,x:xx]
        tile.free = self.map.free[y:yy,x:xx]
        tile.occupied = self.map.occupied[y:yy,x:xx]
        tile.distance = self.map.distance[y:yy,x:xx]
        tile.resolution = self.map.resolution
        tile.origin = self.map.origin+lo*self.map.resolution
        tile.frame = self.map.frame
        tile.height,tile.width = tile.data.shape
        return GridMarkov(tile, **self.settings), lo

    def initialise(self, pose, position_sigma_m=.35, heading_sigma_rad=.25):
        # A broad SLAM prior needs a larger explicit window, not silent clipping.
        if position_sigma_m*6 > self.window*self.map.resolution/2:
            raise ValueError('SLAM uncertainty exceeds tracking window; enlarge window_m')
        self.local,self.offset = self._make(pose)
        self.local.initialise(pose, position_sigma_m, heading_sigma_rad)

    def _recenter(self):
        e = self.local.estimate()
        pose = [e['x_m'],e['y_m'],e['theta_rad']]
        cell = np.floor((np.array(pose[:2])-self.local.map.origin)/self.map.resolution)
        dims = np.array([self.local.map.width,self.local.map.height])
        if np.all(cell > dims*.3) and np.all(cell < dims*.7):
            return
        candidate, offset = self._make(pose)
        if np.array_equal(offset,self.offset):
            return
        lo = np.maximum(offset,self.offset)
        hi = np.minimum(offset+[candidate.map.width,candidate.map.height],
                        self.offset+[self.local.map.width,self.local.map.height])
        ox,oy = lo-self.offset; ex,ey = hi-self.offset
        nx,ny = lo-offset; xx,yy = hi-offset
        transferred = self.local.belief[oy:ey,ox:ex]
        lost = max(0.,1.-float(transferred.sum()))
        if lost > self.tolerance:
            raise RuntimeError('Tracking uncertainty spans window boundary; stop and enlarge window')
        candidate.belief.fill(0)
        candidate.belief[ny:yy,nx:xx] = transferred
        candidate.belief /= candidate.belief.sum()
        self.local,self.offset = candidate,offset
        self.discarded_mass += lost
        self.recentres += 1

    def predict(self, *motion):
        if not np.isfinite(motion).all() or math.hypot(*motion[:2]) > self.window*self.map.resolution*.15:
            raise RuntimeError('Motion exceeds tracking-window budget')
        self._recenter()
        # Check probability close to artificial boundaries before prediction can
        # clip and renormalise it. Real global-map edges remain map constraints.
        travel=math.hypot(*motion[:2])
        noise=self.local.translation_noise*(travel+.1*abs(motion[2]))
        rim=max(1,math.ceil((travel+6*noise)/self.map.resolution))
        boundary=np.zeros(self.local.valid.shape,dtype=bool)
        x,y=self.offset
        if x>0: boundary[:,:rim]=True
        if y>0: boundary[:rim,:]=True
        if x+self.local.map.width<self.map.width: boundary[:,-rim:]=True
        if y+self.local.map.height<self.map.height: boundary[-rim:,:]=True
        if float(self.local.belief[boundary].sum())>self.tolerance:
            raise RuntimeError('Tracking probability reaches window boundary; enlarge window')
        self.local.predict(*motion)

    def correct(self, *scan):
        return self.local.correct(*scan)

    def estimate(self):
        value = self.local.estimate()
        value.update(tracking_window=True, recentres=self.recentres,
                     cumulative_discarded_mass=self.discarded_mass)
        return value
