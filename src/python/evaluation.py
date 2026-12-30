import numpy as np
import cv2


def read_matrix(data_path, ignore_cols=[],has_header=False):
    # data_path= "../data/exp_0326/circle_1/left/gradient.txt"
    with open(data_path, 'r') as f:
        if has_header:
            f.readline()
        lines = f.readlines()
    len_col=len(lines[0].split('\t'))
    data= np.zeros([len(lines),len_col])

    for i in range(len(lines)):
        line = lines[i][:-1]
        tokens = line.split('\t')
        for j in range(len_col):
            data[i,j]=float(tokens[j])

    ignore_cols= sorted(ignore_cols, reverse=True)
    for col in ignore_cols:
        data = np.delete(data, col, axis=1)

    return data

def parameter_covariance(params,ignore_scenes=[], measure_unc=True):
    """Measured points and the covariance of (fx, fy, cx, cy, skew, d1, ..., d_nd)"""
    root_dir = params['results_dir']

    n_d =params['n_d']
    measurements = read_matrix(root_dir+"measurements.txt",has_header=True)
    Jacob_original = read_matrix(root_dir+"jacob.txt")
    mask =np.ones(measurements.shape[0])>0
    for scene_i in ignore_scenes:
        mask[12*scene_i:12*(scene_i+1)]=False

    Jacob_mask = np.stack([mask,mask]).T.flatten()
    Jacob_train = Jacob_original[Jacob_mask]
    Jacob_col_mask = np.sum(Jacob_train!=0,axis=0)>0
    Jacob_train = Jacob_train[:,Jacob_col_mask]
    measurements = measurements[mask]

    # Jacob_train = Jacob_original
    Y_train = measurements[:,:2]

    Cov_y = measurements[:,2:]
    Cov_Y  = np.zeros([Cov_y.shape[0]*2,Cov_y.shape[0]*2])
    for i in range(Cov_y.shape[0]):
        Cov_Y[2*i,2*i]= Cov_y[i,0]
        Cov_Y[2*i+1,2*i]= Cov_y[i,1]
        Cov_Y[2*i,2*i+1]= Cov_y[i,1]
        Cov_Y[2*i+1,2*i+1]= Cov_y[i,2]

    param_range = 5+n_d
    X = Jacob_train
    info_m = np.linalg.inv(Cov_Y)
    if measure_unc:
        A_info = X.T@info_m@X
    else:
        A_info = X.T@X

    A_inv = np.linalg.inv(A_info)[:param_range,:param_range]
    return Y_train, A_inv


def undistortion_table(d, max_distorted):
    """Samples (distorted radius, undistorted radius) of r_d = r*(1 + d1*r^2 + d2*r^4 + ...).

    The table ends where r_d stops increasing: the distortion model has no solution beyond that radius.
    """
    r_max = 2*max_distorted
    while True:
        r = np.linspace(0, r_max, 100001)
        r_d = r*(1+sum(d_i*r**(2*i+2) for i, d_i in enumerate(d)))
        folded = np.flatnonzero(np.diff(r_d)<=0)
        if len(folded)>0:
            return r_d[:folded[0]+1], r[:folded[0]+1]
        if r_d[-1]>=max_distorted or r_max>1e3:
            return r_d, r
        r_max *= 2


def uncertainty_map(params, A_inv):
    """Uncertainty of every pixel, nan where the distortion model is not defined"""
    width, height = params['width'], params['height']
    fx, fy, cx, cy, skew = (params[name] for name in ('fx','fy','cx','cy','skew'))
    d = [params[f'd{i+1}'] for i in range(params['n_d'])]
    L = np.linalg.cholesky(A_inv)

    def normalize(u, v):
        y = (v-cy)/fy
        return (u-cx-skew*y)/fx, y

    corners = normalize(np.array([0,width-1,0,width-1.0]), np.array([0,0,height-1.0,height-1]))
    table_d, table_r = undistortion_table(d, np.hypot(*corners).max())

    Z = np.full([height,width], np.nan)
    u = np.arange(width, dtype=np.float64)
    for v in range(height):
        xd, yd = normalize(u, np.full(width, float(v)))
        r_d = np.hypot(xd, yd)
        valid = r_d<=table_d[-1]
        if not np.any(valid):
            continue
        xd, yd, r_d = xd[valid], yd[valid], r_d[valid]
        s = np.interp(r_d, table_d, table_r)**2
        k = 1+sum(d_i*s**(i+1) for i, d_i in enumerate(d))
        zero, one = np.zeros_like(xd), np.ones_like(xd)
        # derivative of the pixel (u,v) with respect to (fx, fy, cx, cy, skew, d1, ..., d_nd); k*x_n = x_d
        temp_u, temp_v = (fx*xd+skew*yd)/k, fy*yd/k
        J_u = np.stack([xd, zero, one, zero, yd]+[s**(i+1)*temp_u for i in range(len(d))], axis=1)
        J_v = np.stack([zero, yd, zero, one, zero]+[s**(i+1)*temp_v for i in range(len(d))], axis=1)
        trace = np.sum((J_u@L)**2, axis=1)+np.sum((J_v@L)**2, axis=1)
        Z[v,valid] = 2*np.sqrt(trace/2) # same as cov2unc()
    return Z

def cov2unc(cov):
    unc = 2*np.sqrt(np.trace(cov)/2)
    return unc
    
def cov_geo(cov):
    assert ~np.any(np.isnan(cov))
    assert np.all((cov- cov.T)<1e-8)
    evd = np.linalg.eigh(cov)
    assert np.all(evd[0]>0)
    m0_index= np.argmax(evd[0])
    m1_index = 1- m0_index
    m0 = max(0, evd[0][m0_index])
    m1 = max(0, evd[0][m1_index])
    v0 = evd[1][:,m0_index]
    # v1 = evd[1][:,m1_index]
    angle = int(np.arctan2(v0[1],v0[0])*180/np.pi)
    axis = 2*np.sqrt(np.array([m0,m1]))
    return axis, angle


def draw_map(Z, vmax, points):
    """Color image with the resolution of Z. Gray: outside of the distortion model"""
    outside = np.isnan(Z)
    gray = np.clip(np.where(outside,0,Z)/vmax*255, 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(gray, cv2.COLORMAP_VIRIDIS)
    img[outside] = (190,190,190)
    radius = max(2, round(max(Z.shape)/300))
    for x, y in points:
        center = (int(round(x)), int(round(y)))
        cv2.circle(img, center, radius+max(1,radius//3), (255,255,255), -1, cv2.LINE_AA)
        cv2.circle(img, center, radius, (180,119,31), -1, cv2.LINE_AA)
    return img


def add_colorbar(img, vmax, clipped):
    """Attach a color scale to the right of the map. The map itself is not resized."""
    height, width = img.shape[:2]
    font, scale = cv2.FONT_HERSHEY_SIMPLEX, max(0.4, width/1150)
    thickness = max(1, round(scale*1.5))
    labels = [f"{vmax*i/4:.2f} px" for i in range(5)]
    if clipped:
        labels[-1] = f"{vmax:.2f}+ px" # larger values have the same color
    sizes = [cv2.getTextSize(label, font, scale, thickness)[0] for label in labels]
    text_w, text_h = max(w for w, _ in sizes), max(h for _, h in sizes)

    gap, bar_w, tick = text_h, round(text_h*1.5), max(3, text_h//2)
    top, bottom = text_h, height-1-text_h
    x0 = gap
    x1 = x0+bar_w
    panel = np.full([height, x1+tick+gap//2+text_w+gap, 3], 255, np.uint8)
    values = np.linspace(255, 0, bottom-top+1).round().astype(np.uint8)
    panel[top:bottom+1, x0:x1] = cv2.applyColorMap(values.reshape(-1,1), cv2.COLORMAP_VIRIDIS)
    for i, label in enumerate(labels):
        y = round(bottom-(bottom-top)*i/4)
        cv2.line(panel, (x1,y), (x1+tick,y), (0,0,0), thickness)
        cv2.putText(panel, label, (x1+tick+gap//2, y+text_h//2), font, scale, (0,0,0), thickness, cv2.LINE_AA)
    return np.hstack([img, panel])


def evaluate(params):
    """Save the uncertainty map. Returns its path and the ratio of the area outside of the distortion model"""
    measurements, A_inv = parameter_covariance(params)
    Z = uncertainty_map(params, A_inv)
    cv2.imwrite(params['results_dir']+"unc_map.tif", Z)

    vmax = float(max(2, np.nanpercentile(Z, 80)))
    img_save_path = params["results_dir"]+"calibration_uncertainty.png"
    img = draw_map(Z, vmax, measurements[:,:2])
    cv2.imwrite(img_save_path, add_colorbar(img, vmax, clipped=np.nanmax(Z)>vmax))

    outside = float(np.isnan(Z).mean())
    print(f"Uncertainty map: {img_save_path}")
    if outside>0:
        print(f"The gray area ({max(outside*100,0.1):.1f}% of the image) is outside of the estimated distortion model."
              + (" Try a larger n_d." if params['n_d']<4 else ""))
    return {"path": img_save_path, "outside": outside, "n_d": params['n_d']}
