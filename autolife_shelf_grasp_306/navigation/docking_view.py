"""停靠前预测目标在头部相机中的完整位置；不移动相机或底盘。"""
import itertools
import numpy as np
import cv2


def observation(ground,T,frame):
    h,w=frame['image'].shape[:2]
    return dict(camera_ground=(ground@T).tolist(),K=np.asarray(frame['K']).tolist(),D=np.asarray(frame['D']).tolist(),width=w,height=h)


def quality(point,product,T,view):
    """目标中心和外接角点都保留在图像内部；边缘位置降权。"""
    extent=np.asarray(product.get('bbox_extents_m',[product.get('diameter_m',.06),product.get('depth_m',.06),product.get('height_m',.06)]))
    axes=np.asarray(product.get('bbox_axes_torso',np.eye(3)))
    offsets=np.array(list(itertools.product((-1.,1.),repeat=3)))*extent/2
    corners=np.vstack([point,point+offsets@axes.T])
    cam=corners@T[:3,:3].T+T[:3,3]
    if np.any(cam[:,2]<.20) or np.any(cam[:,2]>1.8):return None
    uv=cv2.projectPoints(cam,np.zeros(3),np.zeros(3),np.asarray(view['K']),np.asarray(view['D']))[0][:,0,:]
    w,h=view['width'],view['height'];edge=.08
    if np.any(uv[:,0]<edge*w) or np.any(uv[:,0]>(1-edge)*w) or np.any(uv[:,1]<edge*h) or np.any(uv[:,1]>(1-edge)*h):return None
    norm=(uv[0]-np.array([w/2,h/2]))/np.array([w/2,h/2])
    return dict(score=float(norm@norm),pixel=uv[0].tolist(),edge_margin_px=float(min(uv[:,0].min(),w-uv[:,0].max(),uv[:,1].min(),h-uv[:,1].max())))


def candidate_options(candidate,ctx,ground,point,product,view):
    from .operation_docking import se2
    if view is None:return [(dict(candidate),0.,None)]
    # Evaluate visibility at the very same heading that navigation will execute.
    pose=[candidate[k] for k in ('x','y','yaw')]
    camera=np.asarray(view['camera_ground'])
    transform=np.linalg.inv(camera) @ np.linalg.inv(se2(pose)) @ se2(ctx['pose']) @ ground
    value=quality(np.asarray(point),product,transform,view)
    return [] if value is None else [(dict(candidate),value['score'],value)]
