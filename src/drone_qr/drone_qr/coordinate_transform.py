"""Camera-ray to world-plane localization; no simulation ground truth is used."""
import math
import numpy as np

def quaternion_matrix(q):
    x, y, z, w = map(float, q); n = math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(n) or n < 1e-9: raise ValueError('invalid quaternion')
    x,y,z,w = x/n,y/n,z/n,w/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def pixel_to_world(u, v, camera_matrix, drone_position, drone_quaternion,
                   camera_translation=(0,0,-.08), camera_rotation=None, plane_z=0.51):
    k = np.asarray(camera_matrix, dtype=float).reshape(3,3)
    if not np.all(np.isfinite(k)) or min(k[0,0],k[1,1]) <= 0 or abs(np.linalg.det(k)) < 1e-12: raise ValueError('invalid K')
    ray = np.linalg.inv(k) @ np.array([float(u), float(v), 1.0])
    ray /= np.linalg.norm(ray)
    r_body_world = quaternion_matrix(drone_quaternion)
    # ROS optical +Z is the viewing direction.  A belly camera mounted
    # straight down maps optical +Z to body -Z (and optical +Y to body -X).
    r_cam_body = np.array(((0, -1, 0), (-1, 0, 0), (0, 0, -1)), dtype=float) if camera_rotation is None else np.asarray(camera_rotation, dtype=float)
    origin = np.asarray(drone_position, dtype=float) + r_body_world @ np.asarray(camera_translation, dtype=float)
    direction = r_body_world @ r_cam_body @ ray
    if not np.isfinite(origin).all() or abs(direction[2]) < 1e-9: raise ValueError('ray parallel to plane')
    t = (plane_z - origin[2]) / direction[2]
    if t <= 0 or not math.isfinite(t): raise ValueError('invalid plane intersection')
    return origin + t * direction

def qr_center(points):
    p = np.asarray(points, dtype=float).reshape(-1,2)
    if len(p) < 4: raise ValueError('need four corners')
    return tuple(np.mean(p[:4], axis=0))
