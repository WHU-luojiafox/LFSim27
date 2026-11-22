"""Compose controllers and bridges without depending on a competition robot."""
import xml.etree.ElementTree as ET

from description.model import element, identifier, positive, render, validate

DRIVE_KEYS = {
    "command_timeout", "odom_frequency", "max_linear_speed", "max_yaw_rate",
    "linear_gain", "angular_gain", "max_force", "max_torque",
}
SLOPE_KEYS = {'enabled', 'enter_angle', 'exit_angle', 'max_angle', 'filter_time',
              'enter_time', 'exit_time', 'imu_timeout', 'support_timeout', 'gravity_gain', 'force_rate',
              'slip_speed', 'slip_ratio', 'slip_time', 'clear_time', 'integral_gain', 'integral_limit'}

# Rendering layers reserved for visuals absent from the lidar scene.
LIDAR_HOUSING_VISIBILITY = 1 << 0
SIM_SUPPORT_PLANE_VISIBILITY = 1 << 1  # Matches rmuc_2027_world.sdf.


def slope_assist_settings(config, drive):
    settings = drive.get('slope_assist', {'enabled': False})
    if not isinstance(settings, dict) or type(settings.get('enabled')) is not bool:
        raise ValueError('slope_assist.enabled must be a boolean')
    if not settings['enabled']:
        return {'enabled': False}
    if set(settings) != SLOPE_KEYS:
        raise ValueError('Slope assist configuration keys do not match its controller')
    settings = {k: (v if k == 'enabled' else positive(v, 'slope_assist.'+k))
                for k, v in settings.items()}
    if not (settings['exit_angle'] < settings['enter_angle'] < settings['max_angle'] < 1.2
            and settings['gravity_gain'] <= 1. and settings['slip_ratio'] < 1.
            and settings['integral_limit'] <= drive['max_force']):
        raise ValueError('Invalid slope assist thresholds')
    imu = config.get('sensors', {}).get('lidar_imu', {})
    settings['enabled'] = bool(imu.get('enabled', False))
    return settings


def simulation_model(config, drive, name, frame_prefix="", sdf_xml=None):
    config = validate(config)
    imported = config.get('type') in ('urdf_three_axis', 'urdf_four_axis')
    identifier(name)
    if set(drive)-{'slope_assist'} != DRIVE_KEYS:
        raise ValueError(f"Drive configuration keys must be {sorted(DRIVE_KEYS)}")
    if imported:
        drive = {**drive, **{key: config['simulation'][key]
                            for key in ('max_linear_speed', 'max_yaw_rate')}}
    root = ET.fromstring(sdf_xml if sdf_xml else render(config))
    if root.tag != "sdf" or len(root.findall("model")) != 1 or root.find("world") is not None:
        raise ValueError("model_sdf must contain one top-level model")
    model = root.find("model")
    model.set("name", name)
    if model.find(f"link[@name='{config['base_link']}']") is None:
        raise ValueError("Configured base_link is absent from model_sdf")
    for plugin in model.findall("plugin"):
        if any(word in plugin.get("filename", "").lower() for word in ("omnidrive", "mecanum", "diff-drive", "diffdrive")):
            raise ValueError("Remove the existing drive plugin before adding OmniDrive")
    controller = element(model, "plugin", filename="OmniDrive", name="rmoss::OmniDrive")
    element(controller, "chassis_link", config["base_link"])
    element(controller, "topic", f"/model/{name}/cmd_vel")
    element(controller, "odom_topic", f"/model/{name}/odometry")
    element(controller, "odom_frame", frame_prefix + "odom")
    element(controller, "base_frame", frame_prefix + config.get('base_frame', config["base_link"]))
    for key in sorted(DRIVE_KEYS):
        element(controller, key, positive(drive[key], key))
    slope = slope_assist_settings(config, drive)
    assist = element(controller, 'slope_assist')
    element(assist, 'enabled', str(slope['enabled']).lower())
    if slope['enabled']:
        imu = config['sensors']['lidar_imu']
        element(assist, 'imu_link', imu['link'])
        element(assist, 'imu_topic', f'/model/{name}/lidar_imu')
        mass = sum(float(item.text) for item in model.findall('link/inertial/mass'))
        element(assist, 'robot_mass', positive(mass, 'physical robot mass'))
        for key in sorted(SLOPE_KEYS-{'enabled'}): element(assist, key, slope[key])
    for wheel in config["wheels"]:
        joint = wheel.get('joint', wheel["name"] + "_joint")
        if model.find(f"joint[@name='{joint}']") is None:
            raise ValueError(f"Configured wheel joint {joint} is absent from model_sdf")
        node = element(controller, "wheel")
        element(node, "joint", joint)
        for key in ("x", "y", "rolling_angle", "radius", "max_angular_speed"):
            element(node, key, wheel[key])
    if any("JointStatePublisher" in p.get("name", "") for p in model.findall("plugin")):
        raise ValueError("Remove existing JointStatePublisher; bringup supplies a scoped publisher")
    publisher = element(model, "plugin", filename="ignition-gazebo-joint-state-publisher-system",
                        name="ignition::gazebo::systems::JointStatePublisher")
    element(publisher, "topic", f"/model/{name}/joint_state")
    if imported:
        controls = [('yaw','big_yaw_cmd'),('fold','roll_cmd'),('pitch','pitch_hold_cmd')]
        if config['type'] == 'urdf_four_axis':
            controls = [('big_yaw','big_yaw_cmd'),('fold','roll_cmd'),
                        ('yaw','small_yaw_hold_cmd'),('pitch','pitch_hold_cmd')]
        for role, topic in controls:
            joint = config['roles'][role]['joint']
            if model.find(f"joint[@name='{joint}']") is None:
                raise ValueError('Missing imported role joint: '+joint)
            plugin = element(model, 'plugin', filename='ignition-gazebo-joint-position-controller-system',
                             name='ignition::gazebo::systems::JointPositionController')
            settings = config['simulation']
            for key, value in dict(joint_name=joint, topic=f'/model/{name}/{topic}',
                                   p_gain=settings['hold_position_gain'], i_gain=0.,
                                   d_gain=settings['hold_derivative_gain'], cmd_max=settings['hold_effort'],
                                   cmd_min=-settings['hold_effort']).items(): element(plugin,key,value)
        lidar = config.get('sensors', {}).get('lidar', {})
        if lidar.get('enabled', False):
            add_lidar(model, name, lidar['link'], lidar['frame'], lidar)
        imu = config.get('sensors', {}).get('lidar_imu', {})
        if imu.get('enabled', False):
            link = model.find(f"link[@name='{imu['link']}']")
            if link is None: raise ValueError('Missing lidar IMU physical link: '+imu['link'])
            sensor = element(link, 'sensor', name='lidar_imu', type='imu')
            element(sensor, 'pose', '0 0 0 0 0 0')
            element(sensor, 'ignition_frame_id', imu['frame'])
            element(sensor, 'topic', f'/model/{name}/lidar_imu')
            element(sensor, 'update_rate', imu['rate'])
            element(sensor, 'always_on', 'true')
            reference = element(element(sensor, 'imu'), 'orientation_reference_frame')
            element(reference, 'localization', 'ENU')
    else:
        add_sentry_plugins(model, config, name)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def bridge_config(name, namespace="", bridge_clock=True, sensors=True, imu=False):
    namespace = namespace.strip("/")
    prefix = "/" + namespace + "/" if namespace else "/"
    def bridge(ros, gz, ros_type, gz_type, direction):
        return dict(ros_topic_name=ros, gz_topic_name=gz, ros_type_name=ros_type,
                    gz_type_name=gz_type, direction=direction)
    # Controls and odometry use gz_module directly; bridge sensors and diagnostics.
    entries = [bridge(prefix + "joint_states", f"/model/{name}/joint_state", "sensor_msgs/msg/JointState",
                      "ignition.msgs.Model", "GZ_TO_ROS")]
    entries.append(bridge(prefix+'sim/drive_status', f'/model/{name}/drive_status',
                          'std_msgs/msg/String', 'ignition.msgs.StringMsg', 'GZ_TO_ROS'))
    if sensors:
        entries.append(bridge(prefix+'sim/points', f'/model/{name}/lidar/points', 'sensor_msgs/msg/PointCloud2',
                              'ignition.msgs.PointCloudPacked', 'GZ_TO_ROS'))
    if imu:
        entries.append(bridge(prefix+'sim/imu', f'/model/{name}/lidar_imu', 'sensor_msgs/msg/Imu',
                              'ignition.msgs.IMU', 'GZ_TO_ROS'))
    if bridge_clock:
        entries.append(bridge("/clock", "/clock", "rosgraph_msgs/msg/Clock",
                              "ignition.msgs.Clock", "GZ_TO_ROS"))
    return entries


def add_sentry_plugins(model, config, name):
    a = config['articulation']
    for joint, topic in [('roll_joint','roll_cmd'),('big_yaw_joint','big_yaw_cmd')]:
        if model.find(f"joint[@name='{joint}']") is None: raise ValueError('Missing articulated joint: '+joint)
        plugin = element(model,'plugin',filename='ignition-gazebo-joint-position-controller-system',
                         name='ignition::gazebo::systems::JointPositionController')
        for k,v in dict(joint_name=joint,topic=f'/model/{name}/{topic}',p_gain=a['position_gain'],
                        i_gain=0.,d_gain=2.,cmd_max=a['joint_effort'],cmd_min=-a['joint_effort']).items(): element(plugin,k,v)
    for joint, topic in [('pitch_joint','pitch_cmd_vel'),('small_yaw_joint','yaw_cmd_vel')]:
        plugin=element(model,'plugin',filename='ignition-gazebo-joint-controller-system',
                       name='ignition::gazebo::systems::JointController')
        element(plugin,'joint_name',joint);element(plugin,'topic',f'/model/{name}/{topic}')
    imu=element(model.find("link[@name='pitch_link']"),'sensor',name='gimbal_imu',type='imu')
    element(imu,'topic',f'/model/{name}/gimbal_imu');element(imu,'update_rate',100);element(imu,'always_on','true')
    add_lidar(model, name, 'lidar_link', 'lidar_link', {
        **config['sensors'], 'horizontal_min_angle': -3.14159265,
        'horizontal_max_angle': 3.14159265, 'vertical_min_angle': -.35,
        'vertical_max_angle': .35, 'min_range': .1,
        'max_range': config['sensors']['range'], 'range_resolution': .01})


def add_lidar(model, name, link_name, frame, settings):
    # Generate real scene returns in the same local frame exported through TF.
    link = model.find(f"link[@name='{link_name}']")
    if link is None: raise ValueError('Missing lidar physical link: '+link_name)
    excluded_visibility = SIM_SUPPORT_PLANE_VISIBILITY
    if settings.get('ignore_housing', False):
        # A solid exported housing has no transmissive optical window. Reserve
        # bit 0 for this housing; ordinary cameras still see it, lidar does not.
        # Other robot links and all collision geometry remain unchanged.
        for visual in link.findall('visual'):
            flags = visual.find('visibility_flags')
            if flags is None: flags = element(visual, 'visibility_flags')
            flags.text = str(LIDAR_HOUSING_VISIBILITY)
        excluded_visibility |= LIDAR_HOUSING_VISIBILITY
    sensor = element(link,'sensor',name='lidar',type='gpu_lidar')
    element(sensor,'pose','0 0 0 0 0 0')
    element(sensor,'ignition_frame_id',frame)
    element(sensor,'topic',f'/model/{name}/lidar'); element(sensor,'update_rate',settings['rate'])
    element(sensor,'always_on','true'); element(sensor,'visualize','false')
    lidar=element(sensor,'lidar'); scan=element(lidar,'scan')
    element(lidar, 'visibility_mask', 0xffffffff & ~excluded_visibility)
    for tag,samples in [('horizontal',settings['samples']), ('vertical',settings['vertical_samples'])]:
        axis=element(scan,tag)
        for k,v in dict(samples=samples,resolution=1,min_angle=settings[tag+'_min_angle'],
                        max_angle=settings[tag+'_max_angle']).items():element(axis,k,v)
    r=element(lidar,'range')
    for k,v in dict(min=settings['min_range'],max=settings['max_range'],
                    resolution=settings['range_resolution']).items():element(r,k,v)
