"""Rigid transforms used by the sensor-to-body localization bridge."""
import math
import numpy as np


def rotation(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if not np.isfinite(values).all() or abs(np.linalg.norm(values)-1.) > .01:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = values/np.linalg.norm(values)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quaternion(r):
    # Select the largest diagonal term to remain stable near 180 degrees.
    candidates = [1+r[0, 0]+r[1, 1]+r[2, 2], 1+r[0, 0]-r[1, 1]-r[2, 2],
                  1-r[0, 0]+r[1, 1]-r[2, 2], 1-r[0, 0]-r[1, 1]+r[2, 2]]
    index = int(np.argmax(candidates)); s = 2*math.sqrt(max(candidates[index], 0.))
    if index == 0:
        q = [(r[2, 1]-r[1, 2])/s, (r[0, 2]-r[2, 0])/s, (r[1, 0]-r[0, 1])/s, s/4]
    elif index == 1:
        q = [s/4, (r[0, 1]+r[1, 0])/s, (r[0, 2]+r[2, 0])/s, (r[2, 1]-r[1, 2])/s]
    elif index == 2:
        q = [(r[0, 1]+r[1, 0])/s, s/4, (r[1, 2]+r[2, 1])/s, (r[0, 2]-r[2, 0])/s]
    else:
        q = [(r[0, 2]+r[2, 0])/s, (r[1, 2]+r[2, 1])/s, s/4, (r[1, 0]-r[0, 1])/s]
    return np.asarray(q)/np.linalg.norm(q)


def matrix(position, orientation):
    result = np.eye(4); result[:3, :3] = rotation(orientation)
    result[:3, 3] = [position.x, position.y, position.z]
    if not np.isfinite(result).all():
        raise ValueError('Nonfinite position')
    return result


def inverse(transform):
    result = np.eye(4); result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3]@transform[:3, 3]
    return result


def fill_pose(transform, position, orientation):
    position.x, position.y, position.z = map(float, transform[:3, 3])
    orientation.x, orientation.y, orientation.z, orientation.w = map(float, quaternion(transform[:3, :3]))


def body_from_sensor(odom_sensor, body_sensor):
    return odom_sensor@inverse(body_sensor)
