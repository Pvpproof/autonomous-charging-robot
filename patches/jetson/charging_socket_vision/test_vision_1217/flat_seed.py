"""Initialize ICP roll from the flat lip measured in the current color frame."""
import numpy as np
import cv2

# Inside the CAD's flat lip. Omit the corners to avoid the fillets.
_X=np.linspace(-11.,11.,23)
_Y=18.8+np.arange(-4.,4.01,.25)
_GRID=np.stack(np.meshgrid(_X,_Y,indexing='ij'),axis=-1)*.001

def corrected_seed(gray,K,T,max_angle_deg=8.):
    """Resample the current image in the projected lip plane; rotate about socket Z only."""
    xyz=T[:3,3]+_GRID@T[:3,:2].T
    uv=xyz[...,:2]/xyz[...,2:]*K[[0,1],[0,1]]+K[:2,2]
    if np.any(uv<0) or np.any(uv>np.array(gray.shape[::-1])-1):
        return T
    line=cv2.remap(gray,np.float32(uv),None,cv2.INTER_LINEAR).astype(float)
    gradient=line[:,6:]-line[:,:-6]
    row=np.arange(len(line))
    peak=gradient.argmax(axis=1)
    valid=(peak>0)&(peak<gradient.shape[1]-1)&(gradient[row,peak]>=3)
    if valid.sum()<16 or valid[:7].sum()<4 or valid[-7:].sum()<4:
        return T
    # Refine each signed maximum without interpolating across frames.
    weights=gradient.clip(min=0)**2
    weights*=abs(np.arange(gradient.shape[1])-peak[:,None])<=3
    x=_X[valid]
    y=(weights[valid]@(_Y[3:-3]-18.8))/weights[valid].sum(axis=1)
    design=np.column_stack((x,np.ones(len(x))))
    slope,offset=np.linalg.lstsq(design,y,rcond=None)[0]
    keep=abs(y-(slope*x+offset))<=.55
    if keep.sum()<15 or np.ptp(x[keep])<17:
        return T
    slope,offset=np.linalg.lstsq(design[keep],y[keep],rcond=None)[0]
    residual=np.sqrt(np.mean((y[keep]-slope*x[keep]-offset)**2))
    if abs(slope)>np.tan(np.deg2rad(max_angle_deg)) or abs(offset)>2 or residual>.35:
        return T
    out=T.copy()
    out[:3,:2]=T[:3,:2]@np.array([[1.,-slope],[slope,1.]])/np.hypot(1.,slope)
    return out

def tracking_start(plate_seed,frame,trace,features,K,max_angle_deg=8.):
    if (plate_seed is None or frame.get('source')!='projected_layers' or
            frame.get('initial_failure')!='No opposite frame-edge hypotheses' or
            trace.get('source')=='image_edges'):
        return plate_seed
    return corrected_seed(features['gray'],K,plate_seed,max_angle_deg)
