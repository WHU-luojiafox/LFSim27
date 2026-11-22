"""Integrated sensing/localization/perception/native control; semantics optional."""
from pathlib import Path
from datetime import datetime
import hashlib
import json
import os
import shutil
import yaml

from ament_index_python.packages import get_package_share_directory as share
from description.imported import resolve_resource
from description.model import load_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from simulator.integration import navigation_overrides, initial_alignment, resource, hole_settings
from simulator.simulation import slope_assist_settings


def setup(context):
    def arg(name): return LaunchConfiguration(name).perform(context)
    config = yaml.safe_load(resolve_resource(arg('config')).read_text())
    model_uri = arg('model_config') or config['model_config']
    model = load_config(resolve_resource(model_uri))
    scene_path = resolve_resource(config['scene_config']); scene = yaml.safe_load(scene_path.read_text())
    robot = scene['robots'][scene['world']][0]
    demo_argument = arg('hole_demo').lower()
    if demo_argument not in ('true', 'false'): raise ValueError('hole_demo must be true or false')
    demo_enabled = demo_argument == 'true'
    hole = hole_settings(config)
    demo = hole.get('demo', {})
    default_spawn = demo.get('spawn') if demo_enabled else [robot[k] for k in ('x_pose','y_pose','z_pose','yaw')]
    if not isinstance(default_spawn, list) or len(default_spawn) != 4:
        raise ValueError('The hole demo requires navigation.hole.demo.spawn: [x, y, z, yaw]')
    spawn = [float(arg(name) or value) for name,value in zip(('x','y','z','yaw'),default_spawn)]
    localization = arg('localization') or config['localization']
    if localization not in ('lio','truth'): raise ValueError('localization must be lio or truth')
    semantic = arg('semantic_map') or config['semantic_map']
    prior = arg('prior_cloud') or config['prior_cloud']
    semantic = '' if semantic == 'none' else resource(semantic)
    prior = '' if prior == 'none' else resource(prior)
    mapping_config = config.get('mapping', {})
    def boolean(name, default):
        value = arg(name).lower()
        if not value: return default
        if value not in ('true', 'false'): raise ValueError(name+' must be true or false')
        return value == 'true'
    mapping = boolean('mapping', mapping_config.get('enabled', False))
    recording = boolean('record', mapping and mapping_config.get('record', True))
    show_rviz = boolean('rviz', mapping and mapping_config.get('rviz', True))
    if mapping and localization != 'lio': raise ValueError('Mapping requires localization=lio')
    session = None
    if mapping:
        session = Path(arg('output_root') or mapping_config['output_root']).expanduser().resolve() / (
            'session_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+str(os.getpid()))
        session.mkdir(parents=True)
        sources = {'integration':resolve_resource(arg('config')), 'model':resolve_resource(model_uri),
                   'scene':scene_path, 'urdf':Path(model['_urdf_file'])}
        manifest = {'session_directory':str(session),'source_files':{},'prior_cloud':prior,
                    'odom_frame':'slam_odom','export_frame':mapping_config['export_frame'],
                    'recording':recording,'bag_directory':str(session/'bag') if recording else None}
        for name,path in sources.items():
            shutil.copyfile(path, session/(name+path.suffix))
            manifest['source_files'][name] = {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
        if prior: manifest['prior_sha256'] = hashlib.sha256(Path(prior).read_bytes()).hexdigest()
        (session/'session.json').write_text(json.dumps(manifest,indent=2))
    for name,path in [('semantic_map',semantic),('prior_cloud',prior)]:
        if path and not Path(path).is_file(): raise ValueError(name+' is not a readable file: '+path)
    nav, geometry = navigation_overrides(model,config)
    nav['execution.require_status'] = True
    nav['execution.status_timeout_s'] = .5
    if demo_enabled and (not hole['enabled'] or not semantic):
        raise ValueError('The hole demo requires enabled hole traversal and a semantic map')
    if demo_enabled:
        # The demonstration starts aligned with its passage; preserve that body
        # heading instead of asking the flat-ground controller to turn to zero.
        nav['omni.body_yaw'] = spawn[3]
    package = Path(share('simulator')); actions = []
    drive_config = yaml.safe_load((package/'config/omni_drive.yaml').read_text())
    require_drive = slope_assist_settings(model,drive_config)['enabled']
    spawn_args = {'gz_world_path':str(scene_path),'model_config':model_uri,
                  'headless':arg('headless'),'integrated_control':'true',
                  'publish_tf':'false' if localization=='lio' else 'true',
                  **dict(zip(('x','y','z','yaw'),map(str,spawn)))}
    if arg('world'): spawn_args['world'] = resource(arg('world'))
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/bringup_sim.launch.py')),
                                           launch_arguments=spawn_args.items()))
    actions.append(Node(package='tf2_ros',executable='static_transform_publisher',
        name='perception_gravity_frame',arguments=['--x','0','--y','0','--z','0','--roll','0','--pitch','0','--yaw','0',
        '--frame-id','map','--child-frame-id','imu_world'],parameters=[{'use_sim_time':True}]))
    if localization=='lio':
        lio = config.get('lio', {})
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/small_glim_sim.launch.py')),
            launch_arguments={'model_config':model_uri,'body_tf':'true','self_filter':'true',
                'imu_saturation_mult':str(lio.get('imu_saturation_mult', 3.)),
                'max_body_linear_speed':str(2.*float(model['simulation']['max_linear_speed'])+.5),
                'max_body_angular_speed':str(2.*float(model['simulation']['max_yaw_rate'])+.5),
                'mapping':str(mapping).lower(),
                'output_root':str(session/'maps') if session else mapping_config.get('output_root','~/mapping'),
                'publish_period':str(mapping_config.get('publish_period',1.)),
                'autosave_period':str(mapping_config.get('autosave_period',30.)),
                'downsample_every_n_keyframes':str(mapping_config.get('downsample_every_n_keyframes',20))}.items()))
        initial = initial_alignment(model,spawn)
        actions.append(Node(package='odom_localizer',executable='odom_localizer_node',output='screen',parameters=[
            str(Path(share('odom_localizer'))/'config/params.yaml'),{
                'use_sim_time':True,'general.enable_debug':False,'general.publish_rate_hz':20.,
                'frames.odom':'slam_odom','map.cloud_filename':prior,'map.downsample_resolution':float(lio.get('registration_map_voxel', .10)),
                'startup.robot_color_wait_timeout_s':.1,'startup.bootstrap_duration_s':3.,
                **{'startup.initial_transform.'+color:initial for color in ('blue','red','default')},
                'source.max_age_s':config['health']['source_timeout'],
                'source.min_points_raw':200,'source.min_points_downsampled':100,
                'source.downsample_resolution':float(lio.get('registration_source_voxel', .10)),
                'source.fallback_downsample_resolutions':list(map(float,lio.get('registration_fallback_voxels', [.075,.05]))),
                'registration.recovery_successes':int(lio.get('registration_recovery_successes',3)),
                'source.prefer_recent':bool(lio.get('prefer_recent_registration', True)),
                'source.registered_window_frames':int(lio.get('registration_window_frames', 1)),
                'registration.period_s':float(lio.get('registration_period', .3)),
                'registration.failure_timeout_s':float(lio.get('registration_failure_timeout', 1.)),
                'registration.quality.min_overlap_ratio':float(lio.get('registration_min_overlap', .35)),
                'registration.quality.max_normalized_error':float(lio.get('registration_max_error', .10)),
                'registration.quality.min_inliers':int(lio.get('registration_min_inliers', 300)),
                'registration.gicp.max_iterations':32,
                'registration.prior.enabled':True,
                'registration.prior.translation_std':float(lio.get('registration_prior_translation_std', .05)),
                'registration.prior.rotation_std':float(lio.get('registration_prior_rotation_std', .03)),
                'update.max_translation_step':float(lio.get('registration_max_translation_step', .10)),
                'update.max_rotation_step':float(lio.get('registration_max_rotation_step', .05)),
                'registration.quality.reference_frame':model['base_frame'],
                'registration.quality.characteristic_length_m':float(lio.get('registration_information_length',1.)),
                'registration.quality.min_information_per_inlier':float(lio.get('registration_min_information_per_inlier',.10)),
                'registration.quality.min_horizontal_std_m':float(lio.get('registration_min_horizontal_std',.10)),
                'registration.quality.min_information_eigenvalue':float(lio.get('registration_min_local_information',100.)),
                'registration.quality.max_information_condition_number':float(lio.get('registration_max_information_condition',1.e8))}]))
    if mapping:
        actions.append(Node(package='simulator', executable='mapping_session', output='screen', parameters=[{
            'use_sim_time':True, 'session_directory':str(session),
            'export_frame':mapping_config['export_frame'],'require_alignment':bool(prior),
            'fix_timeout':float(config['health']['global_fix_timeout'])}]))
        actions.append(LogInfo(msg='Mapping session: '+str(session)))
    if recording:
        if session is None: raise ValueError('record=true requires mapping=true')
        actions.append(Node(package='rosbag_recorder',executable='rosbag_recorder_node',output='screen',
            parameters=[{'use_sim_time':True,'record_use_sim_time':True,'autostart':True,
                'use_comp_stage_trigger':False,'comp_stage_sub_topic':'/serial_bridge/comp_stage',
                'save_prefix':str(session/'bag_'),'output_directory':str(session/'bag'),
                'record_topics':mapping_config['record_topics']}],
            sigterm_timeout='50',sigkill_timeout='10'))
    if show_rviz:
        actions.append(Node(package='rviz2',executable='rviz2',output='log',
            arguments=['-d',str(package/'config/mapping.rviz')],parameters=[{'use_sim_time':True}]))
    perception = config['perception']; clearance = float(config['navigation']['clearance'])
    map_params = {'use_sim_time':True,'debug.enable':False,
        'global_map.perception_only':not bool(semantic),
        'global_map.perception_width':int(perception['width']),
        'global_map.perception_height':int(perception['height']),
        'global_map.perception_resolution':float(perception['resolution']),
        **{'global_map.'+key:semantic for key in ('blue_nav_map_filename','red_nav_map_filename','default_nav_map_filename')},
        'global_map.cloud_filename':prior,'global_map.downsample_voxel_size':.10,
        'global_map.robot_color_wait_timeout':.5,
        'local_map.cloud_sub_topic':'/small_glim/registered_cloud' if localization=='lio' else '/sim/points',
        'local_map.body_frame':model['base_frame'],
        'local_map.accumulation_frame':'slam_odom' if localization=='lio' else 'map',
        'local_map.shape_filter.enable':bool(perception.get('shape_filter',True)),
        'local_map.shape_filter.half_length':geometry['length']/2.,
        'local_map.shape_filter.half_width':geometry['width']/2.,
        'local_map.shape_filter.z_min':geometry['z_min'],
        'local_map.shape_filter.z_max':geometry['z_max'],
        'local_map.shape_filter.folded_z_max':geometry['folded_z_max'],
        'local_map.shape_filter.margin':clearance,
        'local_map.shape_filter.feedback_timeout':float(config['health']['feedback_timeout']),
        'local_map.shape_filter.folded_joint_positions':[
            float(model['calibration']['fold_down'][role])*float(model['roles'][role]['feedback_sign'])
            for role in ('big_yaw','fold','yaw','pitch')],
        'local_map.max_cloud_age':float(perception['max_cloud_age']),
        # LIO scans were already filtered against every moving collision link.
        # A second enclosing circle would erase the narrow passage side walls.
        'local_map.self_filter_radius':0. if localization=='lio' else geometry['radius']+clearance,
        'local_map.self_filter_z_min':geometry['z_min']-clearance,
        'local_map.self_filter_z_max':geometry['z_max']+clearance,
        'local_map.roi_xy_radius_min':0. if localization=='lio' else geometry['radius']+clearance,
        'local_map.roi_z_min':float(perception['roi_z_min']),
        'local_map.roi_z_max':geometry['height'],
        'local_map.min_projected_point_density_per_m2':float(perception['obstacle_point_density_per_m2']),
        'local_map.min_obstacle_cluster_area_m2':float(perception['obstacle_cluster_area_m2'])}
    for group in ('global_map','local_map'):
        map_params.update({group+'.inflation.full_cost_radius_m':0.,
                           group+'.inflation.cutoff_radius_m':.30,
                           group+'.inflation.decay_rate_per_m':20.})
    actions.extend([
        Node(package='map_server',executable='map_server_node',output='screen',parameters=[
            str(Path(share('map_server'))/'config/params.yaml'),map_params]),
        Node(package='nav_executor_omni',executable='nav_executor_omni_node',output='screen',parameters=[
            str(Path(share('nav_executor_omni'))/'config/navigation.yaml'),nav]),
        Node(package='simulator',executable='integration_supervisor',output='screen',parameters=[{
            'use_sim_time':True,'localization':localization,'require_drive_status':require_drive,**config['health']}]),
        LogInfo(msg=f'Integrated stack: localization={localization}, semantic_map={semantic or "DEFERRED: automatic motion blocked"}, '
                    f'body={geometry["length"]:.3f}x{geometry["width"]:.3f}m, height={geometry["height"]:.3f}/{geometry["folded_height"]:.3f}m; initial control mode=manual'),
    ])
    if demo_enabled:
        actions.append(Node(package='simulator', executable='hole_traversal_demo', output='screen', parameters=[{
            'use_sim_time': True, 'goal': list(map(float, demo['goal'])),
            'hole_point': list(map(float, demo['hole_point'])), 'semantic_map': semantic,
            'body_radius': geometry['radius']+float(config['navigation']['clearance']),
            'goal_tolerance': float(config['navigation']['goal_tolerance']),
            'settle_seconds': float(demo.get('settle_seconds', 3.)),
            'timeout': float(demo.get('timeout', 180.))}]))
    return actions


def generate_launch_description():
    defaults = {'config':'package://simulator/config/autonomy.yaml','headless':'false',
                'model_config':'','localization':'','semantic_map':'','prior_cloud':'','world':'',
                'x':'','y':'','z':'','yaw':'','hole_demo':'false'}
    defaults.update({'mapping':'','record':'','rviz':'','output_root':''})
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             +[OpaqueFunction(function=setup)])
