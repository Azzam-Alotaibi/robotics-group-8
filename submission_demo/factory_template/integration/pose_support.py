"""Exact measured-map support for the padded Pioneer configuration."""
import math
import numpy as np
from integration.robot_geometry import PIONEER_DISCS


def feasible_poses(grid, poses):
    """Match known_footprint for arbitrary world-frame poses, in batches.

    Unknown cells and the outside of the map stay blocked. This does not
    alter the occupancy map or grant an occupied-margin escape exemption.
    """
    poses=np.asarray(poses,dtype=float)
    if poses.ndim!=2 or poses.shape[1]!=3 or not np.isfinite(poses).all():
        raise ValueError('Expected finite N by 3 map-frame poses')
    valid=np.ones(len(poses),dtype=bool)
    c,s=np.cos(poses[:,2]),np.sin(poses[:,2])
    resolution=grid.resolution
    for bx,by,radius in PIONEER_DISCS:
        px=poses[:,0]+c*bx-s*by;py=poses[:,1]+s*bx+c*by
        lx=np.floor((px-radius-grid.origin[0])/resolution).astype(int)
        ly=np.floor((py-radius-grid.origin[1])/resolution).astype(int)
        hx=np.floor((px+radius-grid.origin[0])/resolution).astype(int)
        hy=np.floor((py+radius-grid.origin[1])/resolution).astype(int)
        valid&=(lx>=0)&(ly>=0)&(hx<grid.width)&(hy<grid.height)
        # Extra offsets are ignored using the same exact rectangle-disc test.
        width=math.ceil(2*radius/resolution)+1
        for dy in range(width):
            iy=ly+dy
            for dx in range(width):
                ix=lx+dx
                in_box=(ix<=hx)&(iy<=hy)
                distance=np.hypot(np.maximum(0,np.abs(grid.origin[0]+(ix+.5)*resolution-px)-resolution/2),
                                  np.maximum(0,np.abs(grid.origin[1]+(iy+.5)*resolution-py)-resolution/2))
                intersects=in_box&(distance<=radius)
                inside=(ix>=0)&(iy>=0)&(ix<grid.width)&(iy<grid.height)
                free=inside&grid.free[np.clip(iy,0,grid.height-1),np.clip(ix,0,grid.width-1)]
                valid&=~intersects|free
    return valid


def condition_configuration(filter_, navigation_map, motion, minimum_retained_mass=.05):
    """Condition existing belief mass on the same full-body map constraint.

    Coordinates come from the likelihood map, whose origin can differ from
    the body map. Pending encoder motion is applied once to each hypothesis.
    No new probability, pose reset, ground truth or map edits are introduced.
    Less than five percent feasible mass is a model conflict. The original
    belief is then retained, and the caller must report an uncorrected scan.
    """
    motion=np.asarray(motion,dtype=float)
    if motion.shape!=(3,) or not np.isfinite(motion).all():raise ValueError('Expected finite encoder increment')
    if (isinstance(minimum_retained_mass,bool) or not isinstance(minimum_retained_mass,(int,float))
            or not math.isfinite(minimum_retained_mass) or not 0<minimum_retained_mass<=1):
        raise ValueError('Invalid belief support threshold')
    active=getattr(filter_,'local',filter_)
    yy,xx,kk=np.nonzero(active.belief>0)
    h=active.headings[kk];c,s=np.cos(h),np.sin(h)
    poses=np.column_stack((active.x[0,xx,0]+c*motion[0]-s*motion[1],
                           active.y[yy,0,0]+s*motion[0]+c*motion[1],h+motion[2]))
    feasible=feasible_poses(navigation_map,poses)
    mass=float(active.belief[yy[feasible],xx[feasible],kk[feasible]].sum())
    result={'status':'conditioned' if mass>=minimum_retained_mass else 'configuration_support_conflict',
            'retained_mass':mass,'hypotheses_checked':len(poses),'feasible_hypotheses':int(feasible.sum())}
    # More than 95 percent infeasible mass is a model conflict, not a
    # licence to renormalise a tiny remote mode into false confidence.
    if mass>=minimum_retained_mass:
        active.belief[yy[~feasible],xx[~feasible],kk[~feasible]]=0.
        active.belief/=mass
    return result
