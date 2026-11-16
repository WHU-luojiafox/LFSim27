"""Render matching SDF / URDF geometry from one validated configuration."""
import argparse
import copy
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml


def element(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, {k: str(v) for k, v in attributes.items()})
    if text is not None:
        node.text = str(text)
    return node


def values(numbers):
    return " ".join(f"{v:.12g}" for v in numbers)


def positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", value):
        raise ValueError(f"Invalid model/link/wheel name: {value!r}")
    return value


def validate(config):
    if config.get('type') in ('urdf_three_axis', 'urdf_four_axis'):
        from description.imported import validate_profile
        return validate_profile(config)
    config = copy.deepcopy(config)
    identifier(config["name"])
    identifier(config["base_link"])
    body = config["body"]
    for key in ("length", "width", "height", "mass", "ground_clearance"):
        body[key] = positive(body[key], "body." + key)
    if body["ground_clearance"] >= body["height"]:
        raise ValueError("body.height must exceed ground_clearance")
    color = body.get("color", [0.15, 0.35, 0.65, 1.0])
    if len(color) != 4 or any(not math.isfinite(float(c)) or not 0 <= float(c) <= 1 for c in color):
        raise ValueError("body.color must contain four numbers in [0, 1]")
    body["color"] = [float(c) for c in color]
    if "mesh" in body:
        if not isinstance(body["mesh"].get("uri"), str) or not body["mesh"]["uri"]:
            raise ValueError("body.mesh.uri is required")
        scale = body["mesh"].get("scale", [1, 1, 1])
        if len(scale) != 3:
            raise ValueError("mesh.scale must have three entries")
        body["mesh"]["scale"] = [positive(v, "mesh.scale") for v in scale]
    if "mesh_pose" in body:
        if len(body["mesh_pose"]) != 6 or not all(math.isfinite(float(v)) for v in body["mesh_pose"]):
            raise ValueError("mesh_pose must be finite xyz rpy")
        body["mesh_pose"] = [float(v) for v in body["mesh_pose"]]
    names = {config["base_link"]}
    wheels = []
    for entry in config["wheels"]:
        wheel = {**config.get("wheel_defaults", {}), **entry}
        name = identifier(wheel["name"])
        for generated in (name + "_wheel", name + "_joint"):
            if generated in names:
                raise ValueError("Duplicate generated name: " + generated)
            names.add(generated)
        for key in ("radius", "width", "mass", "max_angular_speed"):
            wheel[key] = positive(wheel[key], name + "." + key)
        for key in ("x", "y", "rolling_angle"):
            wheel[key] = float(wheel[key])
            if not math.isfinite(wheel[key]):
                raise ValueError("Nonfinite wheel geometry: " + name)
        wheels.append(wheel)
    if len(wheels) < 3:
        raise ValueError("At least three wheels are required")
    # Check rank without numpy: a full-rank 3-column matrix has a nonzero 3x3 minor.
    rows = []
    for w in wheels:
        c, s = math.cos(w["rolling_angle"]), math.sin(w["rolling_angle"])
        row = [c, s, w["x"] * s - w["y"] * c]
        norm = math.sqrt(sum(v * v for v in row))
        rows.append([v / norm for v in row])
    import itertools
    def determinant(a, b, c):
        return (a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0])
                + a[2]*(b[0]*c[1]-b[1]*c[0]))
    if not any(abs(determinant(*triple)) > 1e-8 for triple in itertools.combinations(rows, 3)):
        raise ValueError("Wheel layout cannot control vx, vy and yaw independently")
    config["wheels"] = wheels
    return config


def load_config(path):
    with open(path, encoding="utf-8") as stream:
        return validate(yaml.safe_load(stream))


def inertia(parent, mass, diagonal, pose, urdf=False):
    node = element(parent, "inertial")
    if urdf:
        element(node, "origin", xyz=values(pose[:3]), rpy=values(pose[3:]))
        element(node, "mass", value=mass)
        element(node, "inertia", ixx=diagonal[0], iyy=diagonal[1], izz=diagonal[2], ixy=0, ixz=0, iyz=0)
    else:
        element(node, "pose", values(pose))
        element(node, "mass", mass)
        tensor = element(node, "inertia")
        for key, value in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), (*diagonal, 0, 0, 0)):
            element(tensor, key, value)


def shape(link, kind, pose, geometry, color, urdf=False):
    node = element(link, kind, name=link.attrib["name"] + "_" + kind)
    if urdf:
        element(node, "origin", xyz=values(pose[:3]), rpy=values(pose[3:]))
    else:
        element(node, "pose", values(pose))
    geo = element(node, "geometry")
    tag, dimensions = geometry
    if urdf:
        element(geo, tag, **dimensions)
    else:
        item = element(geo, tag)
        for key, value in dimensions.items():
            element(item, "uri" if key == "filename" else key, value)
    if kind == "visual":
        material = element(node, "material", **({"name": link.attrib["name"] + "_material"} if urdf else {}))
        if urdf:
            element(material, "color", rgba=values(color))
        else:
            element(material, "ambient", values(color))
            element(material, "diffuse", values(color))
    elif not urdf:
        # Equivalent traction is supplied by OmniDrive, not these surrogate cylinders.
        surface = element(node, "surface")
        ode = element(element(surface, "friction"), "ode")
        element(ode, "mu", 0)
        element(ode, "mu2", 0)
    return node


def render(config, urdf=False):
    config = validate(config)
    if config.get('type') in ('urdf_three_axis', 'urdf_four_axis'):
        from description.imported import render_profile
        return render_profile(config, urdf)
    root = ET.Element("robot" if urdf else "sdf", {"name": config["name"]} if urdf else {"version": "1.7"})
    model = root if urdf else element(root, "model", name=config["name"], canonical_link=config["base_link"])
    body = config["body"]
    base = element(model, "link", name=config["base_link"])
    l, w = body["length"], body["width"]
    h = body["height"] - body["ground_clearance"]
    center = body["ground_clearance"] + h/2
    mass = body["mass"]
    pose = [0, 0, center, 0, 0, 0]
    inertia(base, mass, [mass*(w*w+h*h)/12, mass*(l*l+h*h)/12, mass*(l*l+w*w)/12], pose, urdf)
    box = ("box", {"size": values([l, w, h])})
    visual = box
    if "mesh" in body:
        mesh = body["mesh"]
        visual = ("mesh", {"filename": mesh["uri"], "scale": values(mesh["scale"])})
    shape(base, "visual", body.get("mesh_pose", pose) if "mesh" in body else pose,
          visual, body["color"], urdf)
    shape(base, "collision", pose, box, body["color"], urdf)
    for wheel in config["wheels"]:
        name, angle = wheel["name"], wheel["rolling_angle"]
        r, width, m = wheel["radius"], wheel["width"], wheel["mass"]
        wheel_pose = [wheel["x"], wheel["y"], r, 0, 0, angle]
        link = element(model, "link", name=name + "_wheel")
        if not urdf:
            element(link, "pose", values(wheel_pose))
        inertia(link, m, [m*(3*r*r+width*width)/12, m*r*r/2, m*(3*r*r+width*width)/12], [0]*6, urdf)
        cylinder = ("cylinder", {"radius": r, "length": width})
        for kind in ("visual", "collision"):
            shape(link, kind, [0, 0, 0, math.pi/2, 0, 0], cylinder, [0.12, 0.12, 0.12, 1], urdf)
        joint = element(model, "joint", name=name + "_joint", type="continuous" if urdf else "revolute")
        if urdf:
            element(joint, "origin", xyz=values(wheel_pose[:3]), rpy=values(wheel_pose[3:]))
            element(joint, "parent", link=config["base_link"])
            element(joint, "child", link=name + "_wheel")
            element(joint, "axis", xyz="0 1 0")
            element(joint, "limit", effort=100, velocity=wheel["max_angular_speed"])
        else:
            element(joint, "parent", config["base_link"])
            element(joint, "child", name + "_wheel")
            axis = element(joint, "axis")
            element(axis, "xyz", "0 1 0")
            limit = element(axis, "limit")
            element(limit, "effort", 100)
            element(limit, "velocity", wheel["max_angular_speed"])
    add_articulation(model, config, urdf)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config")
    parser.add_argument("--format", choices=["sdf", "urdf"], default="sdf")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    xml = render(load_config(args.config), urdf=args.format == "urdf") + "\n"
    if args.output:
        args.output.write_text(xml, encoding="utf-8")
    else:
        print(xml, end="")





def add_articulation(model, config, urdf):
    a = config['articulation']
    for key in ('pivot_height', 'upper_height', 'upper_width', 'upper_mass', 'joint_speed', 'joint_effort', 'position_gain'):
        positive(a[key], 'articulation.' + key)
    if not all(math.isfinite(float(a[k])) for k in ('roll_offset_y', 'roll_lower', 'roll_upper')) or not a['roll_lower'] < a['roll_upper']:
        raise ValueError('Invalid roll bounds or offset')
    # Each pose is relative to its parent. SDF joint frame defaults to child frame.
    chain = [
        ('big_yaw_link', config['base_link'], 'big_yaw_joint', [0,0,a['pivot_height']], '0 0 1', -math.pi, math.pi),
        ('roll_link', 'big_yaw_link', 'roll_joint', [0,a['roll_offset_y'],0], '1 0 0', a['roll_lower'], a['roll_upper']),
        ('small_yaw_link', 'roll_link', 'small_yaw_joint', [0,0,a['upper_height']], '0 0 1', -math.pi, math.pi),
        ('pitch_link', 'small_yaw_link', 'pitch_joint', [0,0,0], '0 1 0', -1.0, 1.0),
        ('lidar_link', config['base_link'], 'lidar_joint', [0,0,config['sensors']['lidar_height']], '0 0 1', 0, 0),
    ]
    for name, parent, joint_name, xyz, axis_xyz, lo, hi in chain:
        link = element(model, 'link', name=name)
        if not urdf: element(link, 'pose', values(xyz+[0,0,0]), relative_to=parent)
        moving = lo != hi
        mass = a['upper_mass'] if name == 'roll_link' else .05
        width = a['upper_width']; height = a['upper_height']
        center = [0,0,height/2,0,0,0] if name == 'roll_link' else [0]*6
        inertia(link, mass, [mass*(width*width+height*height)/12]*2+[mass*width*width/6], center, urdf)
        if name == 'roll_link':
            for kind in ('visual','collision'):
                shape(link, kind, center, ('box', {'size':values([width,width,height])}), [0.9,.55,.1,1], urdf)
        joint = element(model, 'joint', name=joint_name, type='revolute' if moving else 'fixed')
        if urdf:
            element(joint,'parent',link=parent); element(joint,'child',link=name)
            element(joint,'origin',xyz=values(xyz),rpy='0 0 0')
            if moving:
                element(joint,'axis',xyz=axis_xyz)
                element(joint,'limit',lower=lo,upper=hi,effort=a['joint_effort'],velocity=a['joint_speed'])
        else:
            element(joint,'parent',parent); element(joint,'child',name)
            if moving:
                axis=element(joint,'axis');element(axis,'xyz',axis_xyz)
                limit=element(axis,'limit')
                for k,v in dict(lower=lo,upper=hi,effort=a['joint_effort'],velocity=a['joint_speed']).items(): element(limit,k,v)

if __name__ == "__main__":
    main()
