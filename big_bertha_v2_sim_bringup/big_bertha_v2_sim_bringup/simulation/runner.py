"""Run the v2 scene with the training-configured Isaac Lab DC motors."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

if __package__:
    from .scene import create_scene, load_config
else:
    # Support running this file directly with Isaac Lab's Python interpreter.
    from scene import create_scene, load_config
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


def start_simulation(args):
    """Launch Isaac and create a scene; the caller owns the returned app."""
    from isaaclab.app import AppLauncher

    config = load_config(args.config or args.package_dir / "config/simulation.yaml")
    args.headless = False if args.gui else (
        args.headless or config.get("runtime", {}).get("headless", False))
    extensions = []
    if args.ros_bridge:
        extensions.append("--enable isaacsim.ros2.bridge")
    if config["sensors"].get("imu", False) or config["sensors"].get("foot_contacts", False):
        extensions.append("--enable isaacsim.sensors.physics")
    if config["sensors"].get("lidar", False):
        extensions.append("--enable isaacsim.sensors.physx")
    args.kit_args = " ".join([args.kit_args, *extensions])
    app = AppLauncher(args).app
    try:
        scene = create_scene(
            config, package_dir=args.package_dir, output_dir=args.output_dir,
            urdf_path=args.urdf, device=args.device, export_scene=False,
        )
        if not args.headless:
            # Select Isaac's built-in default viewport light rig on each GUI
            # launch; the scene's dome light remains available in stage mode.
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension('omni.kit.viewport.menubar.lighting')
            import omni.kit.actions.core
            app.update()
            result = omni.kit.actions.core.execute_action(
                'omni.kit.viewport.menubar.lighting', 'set_lighting_mode_rig', -1)
            if not result or not result[0]:
                print('Could not activate the default viewport light rig', flush=True)
            else:
                print(f'Viewport light rig: {result[1]}', flush=True)
    except BaseException:
        app.close()
        raise
    return app, config, scene


def create_robot(config):
    """Attach Isaac Lab's explicit DC motor model to the existing robot prim."""
    from isaaclab.actuators import DCMotorCfg
    from isaaclab.assets import Articulation, ArticulationCfg

    physics = config['physics']
    motor = dict(physics['actuator_configuration'])
    if motor.pop('model') != 'DCMotor':
        raise ValueError('Only the training DCMotor model is supported')
    robot_cfg = ArticulationCfg(
        prim_path=config['scene']['robot_prim_path'],
        spawn=None,
        init_state=ArticulationCfg.InitialStateCfg(
            pos=tuple(physics['spawn_position']),
            rot=tuple(physics['spawn_orientation_wxyz']),
            joint_pos=physics['default_joint_positions'],
            joint_vel={'.*': 0.0},
        ),
        actuators={'servos': DCMotorCfg(**motor)},
    )
    return Articulation(robot_cfg)


def create_foot_switch_reader(config):
    """Create GPU-compatible contact readers for the foot-mounted switches."""
    from isaaclab.sensors import ContactSensor, ContactSensorCfg
    import omni.usd

    root = config['scene']['robot_prim_path']
    mounts = config['sensors']['foot_switches']['mounts']
    paths = [root + '/' + mounts[name]['parent_link'] + '/foot_switch'
             for name in ('front_right', 'front_left', 'rear_left', 'rear_right')]
    stage = omni.usd.get_context().get_stage()
    for path in paths:
        if not stage.GetPrimAtPath(path).IsValid():
            raise ValueError(f'Foot switch not found: {path}')
    # Isaac Lab's tensor contact view works on the GPU physics backend used in
    # training; legacy raw contact events can be empty on that backend.
    surfaces = ['/World/GroundPlane/collisionPlane']
    if config['scene'].get('room', {}).get('enabled', True):
        from big_bertha_v2_sim_bringup.simulation.world import maze_wall_segments
        surfaces += ['/World/Room/' + name for name, _, _ in
                     maze_wall_segments(float(config['scene']['room']['size']))]
    readers = [ContactSensor(ContactSensorCfg(
        prim_path=root + '/' + mounts[name]['parent_link'], update_period=float(config['physics']['dt']),
        filter_prim_paths_expr=surfaces, track_contact_points=True, track_friction_forces=True,
        max_contact_data_count_per_prim=64))
        for name in ('front_right', 'front_left', 'rear_left', 'rear_right')]
    return readers, paths


def read_foot_switches(robot, readers, paths, config):
    """Return digital states from local compressive normal contact forces."""
    import torch
    from isaaclab.utils.math import quat_apply

    switches = config['sensors']['foot_switches']
    names = ('front_right', 'front_left', 'rear_left', 'rear_right')
    mounts = [switches['mounts'][name] for name in names]
    body_ids = [robot.body_names.index(mount['parent_link']) for mount in mounts]
    offsets = torch.tensor([mount['position'] for mount in mounts],
                           dtype=robot.data.body_link_pos_w.dtype, device=robot.device)
    centres = (robot.data.body_link_pos_w[0, body_ids] +
               quat_apply(robot.data.body_link_quat_w[0, body_ids], offsets))
    from big_bertha_v2_sim_bringup.simulation.foot_switch_contact import switch_press_forces

    axes_local = torch.tensor([mount['press_axis'] for mount in mounts],
                              dtype=offsets.dtype, device=robot.device)
    axes_local = torch.nn.functional.normalize(axes_local, dim=-1)
    axes_world = quat_apply(robot.data.body_link_quat_w[0, body_ids], axes_local)
    press_forces = []
    for index, reader in enumerate(readers):
        forces, points, normals, _, counts, starts = reader.contact_physx_view.get_contact_data(
            dt=float(config['physics']['dt']))
        press_forces.append(switch_press_forces(
            forces, points, normals, counts, starts, centres[index:index + 1],
            axes_world[index:index + 1], float(switches['radius']),
            friction=reader.contact_physx_view.get_friction_data(dt=float(config['physics']['dt'])))[0])
    return (torch.stack(press_forces) >= float(switches['threshold'])).cpu().tolist()


def reset_robot(robot, config):
    """Reset state and hold the named training pose until a command arrives."""
    expected = set(config['physics']['default_joint_positions'])
    actual = set(robot.joint_names)
    if actual != expected or len(robot.joint_names) != len(expected):
        raise ValueError(f'Joint mismatch: expected {sorted(expected)}, got {robot.joint_names}')
    root = robot.data.default_root_state.clone()
    robot.write_root_pose_to_sim(root[:, :7])
    robot.write_root_velocity_to_sim(root[:, 7:])
    positions = robot.data.default_joint_pos.clone()
    robot.write_joint_state_to_sim(positions, robot.data.default_joint_vel.clone())
    robot.reset()
    robot.set_joint_position_target(positions)


def apply_robot_material(robot, config):
    """Match the saved run's friction on every robot collision shape."""
    import torch

    props = config['physics']['robot_material']
    materials = robot.root_physx_view.get_material_properties()
    materials[..., 0] = float(props['static_friction'])
    materials[..., 1] = float(props['dynamic_friction'])
    materials[..., 2] = float(props['restitution'])
    robot.root_physx_view.set_material_properties(materials, torch.arange(robot.num_instances, device='cpu'))


def apply_joint_commands(robot, names, positions):
    """Apply only a complete, finite named target for the whole articulation."""
    if not names and not positions:
        return False
    if (len(names) != len(robot.joint_names) or len(positions) != len(names)
            or len(set(names)) != len(names) or set(names) != set(robot.joint_names)
            or not all(math.isfinite(float(value)) for value in positions)):
        return False
    import torch

    targets = dict(zip(names, positions))
    ordered = torch.tensor([[targets[name] for name in robot.joint_names]],
                           dtype=robot.data.default_joint_pos.dtype, device=robot.device)
    robot.set_joint_position_target(ordered)
    return True


def main():
    """Run physics and the motor model; optionally connect Isaac's ROS graph."""
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package-dir", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--config", type=Path, help="Defaults to PACKAGE_DIR/config/simulation.yaml")
    parser.add_argument("--output-dir", type=Path, default=Path(".cache/big_bertha_v2_scene"))
    parser.add_argument("--urdf", type=Path, help="Override conversion YAML asset_path")
    parser.add_argument("--ros-bridge", action="store_true", help="Enable Isaac ROS 2 graph")
    parser.add_argument("--gui", action="store_true", help="Override configuration and open the GUI")
    parser.add_argument("--steps", type=int, default=0, help="Stop after N steps; 0 runs until closed")
    parser.add_argument("--diagnostics", action="store_true", help="Log joint command acceptance and tracking")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.gui and args.headless:
        parser.error('--gui and --headless cannot be used together')
    app, config, scene = start_simulation(args)
    try:
        from big_bertha_v2_sim_bringup.bridge.ros_bridge import (
            create_ros_bridge, read_joint_commands, write_foot_switches, write_joint_states)

        robot = create_robot(config)
        if args.ros_bridge:
            switch_readers, switch_paths = create_foot_switch_reader(config)
            create_ros_bridge(config['scene']['robot_prim_path'])
        # Physics reset initializes the articulation and its actuator buffers.
        scene.simulation.reset()
        apply_robot_material(robot, config)
        reset_robot(robot, config)
        training_damping = float(config['physics']['actuator_configuration']['damping'])
        standing_damping = float(config['physics'].get('standing_damping', training_damping))
        # Use the quieter standing setting until valid policy commands arrive.
        # The policy always gets the same motor damping used in training.
        active_damping = standing_damping
        robot.actuators['servos'].damping.fill_(active_damping)
        dt = float(config['physics']['dt'])
        decimation = int(config['physics']['policy_decimation'])
        if decimation < 1:
            raise ValueError('policy_decimation must be positive')
        steps = 0
        accepted = 0
        observed = 0
        while app.is_running() and (args.steps <= 0 or steps < args.steps):
            if args.ros_bridge and steps % decimation == 0:
                names, positions, stamp, sim_time = read_joint_commands()
                # Explicitly copy state from the physics device; Isaac's
                # dedicated joint-state node assumes CPU tensor buffers.
                write_joint_states(robot.joint_names, robot.data.joint_pos[0].cpu().tolist(),
                                   robot.data.joint_vel[0].cpu().tolist(),
                                   robot.data.applied_torque[0].cpu().tolist(), sim_time)
                observed += bool(names)
                # A stale or invalid policy target must not be held indefinitely.
                command_ok = (0.0 <= sim_time - stamp <= 0.5 and
                              apply_joint_commands(robot, names, positions))
                desired_damping = training_damping if command_ok else standing_damping
                if desired_damping != active_damping:
                    robot.actuators['servos'].damping.fill_(desired_damping)
                    active_damping = desired_damping
                if command_ok:
                    accepted += 1
                else:
                    robot.set_joint_position_target(robot.data.default_joint_pos)
                if args.diagnostics and steps % 500 == 0:
                    import omni.graph.core as og
                    odom_local = og.Controller.get(og.Controller.attribute(
                        '/World/ROS2Bridge/ComputeOdom.outputs:linearVelocity'))
                    odom_world = og.Controller.get(og.Controller.attribute(
                        '/World/ROS2Bridge/ComputeOdom.outputs:globalLinearVelocity'))
                    print(f'JOINT_DIAGNOSTICS sim={sim_time:.3f} stamp={stamp:.3f} '
                          f'observed={observed} accepted={accepted} '
                          f'q0={robot.data.joint_pos[0, 0].item():.3f} '
                          f'target0={robot.data.joint_pos_target[0, 0].item():.3f} '
                          f'effort0={robot.data.applied_torque[0, 0].item():.3f} '
                          f'z={robot.data.root_pos_w[0, 2].item():.3f} '
                          f'body_vel={robot.data.root_lin_vel_b[0].tolist()} '
                          f'odom_local={odom_local} odom_world={odom_world}', flush=True)
                write_foot_switches(read_foot_switches(robot, switch_readers, switch_paths, config))
            # DCMotor computes effort from the current state and held targets.
            robot.write_data_to_sim()
            # Train with 500 Hz physics, rendering/ROS exchange at 50 Hz.
            scene.simulation.step(render=(steps + 1) % decimation == 0)
            robot.update(dt)
            if args.ros_bridge:
                for reader in switch_readers:
                    reader.update(dt)
            steps += 1
    finally:
        app.close()


# TODO: Expose reset handling and coordinate policy reset in the separate node.


if __name__ == "__main__":
    main()
