"""Build the Isaac scene from a URDF and its saved conversion settings.

Run with Isaac Lab's Python environment (see the package README). Importing
this module does not start Isaac Sim. Call create_scene only after AppLauncher
or SimulationApp has initialized the simulator. The supplied example USD is
not used as an input.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass
class Scene:
    """Authored scene handles; no policy or actuator controller yet."""

    simulation: Any
    stage: Any
    robot_prim: Any
    robot_usd: Path
    scene_usd: Path | None
    imu_prim: Any = None
    lidar_prim: Any = None


def load_config(path: str | Path) -> dict:
    """Read an application YAML mapping without importing simulator modules."""
    with Path(path).open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError(f"Expected a YAML mapping in {path}")
    return config


def _resolve(path: str | Path, root: Path) -> Path:
    path = Path(path).expanduser()
    return (path if path.is_absolute() else root / path).resolve()


def create_foot_switches(stage, robot_path, config, dt):
    """Attach one localized contact sensor to each foot's rigid link."""
    import carb
    import omni.kit.commands
    from pxr import Gf, PhysxSchema, UsdPhysics

    # Isaac Lab disables CPU contact reports by default; the switches need them.
    carb.settings.get_settings().set_bool('/physics/disableContactProcessing', False)
    for name, mount in config['mounts'].items():
        parent_path = str(robot_path) + '/' + mount['parent_link']
        parent = stage.GetPrimAtPath(parent_path)
        if not parent.IsValid() or not parent.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError(f'Foot switch parent is not a rigid robot link: {parent_path}')
        ok, sensor = omni.kit.commands.execute(
            'IsaacSensorCreateContactSensor', path='/foot_switch', parent=parent_path,
            min_threshold=float(config['threshold']), max_threshold=100000.0,
            # Read the parent body's contact points. The runner limits them to
            # the switch region using the switch position and sensing radius.
            radius=-1.0, sensor_period=dt,
            translation=Gf.Vec3d(*mount['position']))
        if not ok or not sensor:
            raise RuntimeError(f'Failed to create foot switch: {name}')
        # Report all contact impulses; the runner applies the axial press threshold.
        PhysxSchema.PhysxContactReportAPI.Get(stage, parent_path).CreateThresholdAttr().Set(0.0)


def create_scene(
    config: dict,
    *,
    package_dir: str | Path,
    output_dir: str | Path,
    urdf_path: str | Path | None = None,
    device: str = "cpu",
    export_scene: bool = True,
) -> Scene:
    """Convert the URDF, build a flat scene, and export scene.usd.

    All importer options come from scene.urdf_conversion_config. Only the
    output directory is redirected, so the original training assets are never
    overwritten. An explicit urdf_path overrides the YAML's source URDF.
    Relative application paths are resolved against package_dir; relative
    asset_path in the conversion YAML is resolved beside that YAML.

    Requires a fresh Isaac stage with no existing SimulationContext. Does not
    reset/play physics: the YAML's zero drive gains do not hold a standing pose.
    If export_scene is true, the export flattens USD layers, preserving
    instanceable geometry, so the scene can be opened independently.
    """
    root = Path(package_dir).expanduser().resolve()
    output = Path(output_dir).expanduser().resolve()
    scene_cfg = config["scene"]
    physics = config["physics"]
    conversion_path = _resolve(scene_cfg["urdf_conversion_config"], root)
    conversion = load_config(conversion_path)
    source = (
        Path(urdf_path).expanduser().resolve()
        if urdf_path is not None
        else _resolve(conversion["asset_path"], conversion_path.parent)
    )
    if not source.is_file():
        raise FileNotFoundError(f"URDF not found: {source}. Supply --urdf to override asset_path.")
    dt = float(physics["dt"])
    if dt <= 0:
        raise ValueError("physics.dt must be positive")
    if scene_cfg.get("world_usd"):
        raise ValueError("This scene builder currently supports flat ground only; world_usd must be null")

    # Isaac/Omniverse imports must follow simulator application initialization.
    import isaaclab.sim as sim_utils
    from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
    from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdLux

    prim_path = Sdf.Path(scene_cfg["robot_prim_path"])
    if not prim_path.IsAbsoluteRootOrPrimPath() or not prim_path.HasPrefix(Sdf.Path("/World")):
        raise ValueError("robot_prim_path must be an absolute prim path beneath /World")
    if prim_path == Sdf.Path("/World"):
        raise ValueError("robot_prim_path must be beneath /World")

    # Reconstruct the nested config objects rather than passing YAML dicts to
    # the converter, which reads joint_drive.gains as typed config objects.
    conversion["asset_path"] = str(source)
    conversion["usd_dir"] = str(output / "robot")
    drive = conversion.pop("joint_drive", None)
    collision_from_visuals = conversion.pop("collision_from_visuals", False)
    if drive is not None:
        drive = dict(drive)
        gains = drive.pop("gains")
        gain_cls = (
            UrdfConverterCfg.JointDriveCfg.NaturalFrequencyGainsCfg
            if "natural_frequency" in gains
            else UrdfConverterCfg.JointDriveCfg.PDGainsCfg
        )
        drive = UrdfConverterCfg.JointDriveCfg(gains=gain_cls(**gains), **drive)
    converter_cfg = UrdfConverterCfg(joint_drive=drive, **conversion)
    # This field is unannotated in the installed Isaac Lab config class.
    converter_cfg.collision_from_visuals = collision_from_visuals
    converter_cfg.validate()
    converter = UrdfConverter(converter_cfg)

    material_cfg = sim_utils.RigidBodyMaterialCfg(**physics["ground_material"])
    simulation = sim_utils.SimulationContext(sim_utils.SimulationCfg(
        dt=dt,
        device=device,
        use_fabric=False,
        physics_prim_path="/World/physicsScene",
        physics_material=material_cfg,
        physx=sim_utils.PhysxCfg(enable_external_forces_every_iteration=True),
    ))
    stage = sim_utils.get_current_stage()
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(1.0 / dt)

    # Local ground geometry avoids a dependency on the online terrain library.
    ground_path = "/World/GroundPlane"
    PhysicsSchemaTools.addGroundPlane(
        stage, ground_path, "Z", float(scene_cfg["ground_size"]),
        Gf.Vec3f(0.0, 0.0, 0.0), Gf.Vec3f(0.5, 0.5, 0.5),
    )
    # The maze tiles provide the visible floor. Keep the plane for physics,
    # but hide its large white visual outside the maze.
    UsdGeom.Imageable(stage.GetPrimAtPath(ground_path)).MakeInvisible()
    material_path = ground_path + "/PhysicsMaterial"
    material_cfg.func(material_path, material_cfg)
    sim_utils.bind_physics_material(ground_path + "/collisionPlane", material_path)
    if scene_cfg.get('room', {}).get('enabled', True):
        if __package__:
            from .world import create_room
        else:
            from world import create_room
        create_room(stage, float(scene_cfg.get('room', {}).get('size', 8.0)))
    light = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    light.CreateIntensityAttr(2000.0)

    robot_cfg = sim_utils.UsdFileCfg(
        usd_path=converter.usd_path,
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, solver_position_iteration_count=4,
            solver_velocity_iteration_count=1))
    robot_prim = robot_cfg.func(
        str(prim_path), robot_cfg,
        translation=tuple(physics["spawn_position"]),
        orientation=tuple(physics["spawn_orientation_wxyz"]),
    )
    if not robot_prim.IsValid():
        raise RuntimeError(f"Failed to spawn robot at {prim_path}")
    # A contact sensor at each foot acts as a simulated pressed/released switch.
    # Positions come from the named switch actuator meshes in the training model.
    if config['sensors'].get('foot_contacts', False):
        create_foot_switches(stage, prim_path, config['sensors']['foot_switches'], dt)
    imu_prim = None
    if config["sensors"].get("imu", False):
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.sensors.physics")
        import omni.isaac.IsaacSensorSchema as SensorSchema
        from pxr import UsdPhysics

        mount = config["sensors"]["imu_mount"]
        parent = stage.GetPrimAtPath(str(prim_path) + "/" + mount["parent_link"])
        if not parent.IsValid() or not parent.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError("IMU parent must be a simulated rigid robot link")
        imu = SensorSchema.IsaacImuSensor.Define(stage, str(parent.GetPath()) + "/imu")
        imu.CreateEnabledAttr(True)
        imu.CreateSensorPeriodAttr().Set(dt)
        imu.CreateLinearAccelerationFilterWidthAttr().Set(1)
        imu.CreateAngularVelocityFilterWidthAttr().Set(1)
        imu.CreateOrientationFilterWidthAttr().Set(1)
        transform = UsdGeom.Xformable(imu.GetPrim())
        transform.AddTranslateOp().Set(Gf.Vec3d(*mount["position"]))
        w, x, y, z = mount["orientation_wxyz"]
        transform.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
        imu_prim = imu.GetPrim()
    lidar_prim = None
    if config["sensors"].get("lidar", False):
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.sensors.physx")
        import omni.isaac.RangeSensorSchema as RangeSchema
        from pxr import UsdPhysics

        mount = config["sensors"]["lidar_mount"]
        scan = config["sensors"]["lidar_scan"]
        parent = stage.GetPrimAtPath(str(prim_path) + "/" + mount["parent_link"])
        if not parent.IsValid() or not parent.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError("Lidar parent must be a simulated rigid robot link")
        lidar = RangeSchema.Lidar.Define(stage, str(parent.GetPath()) + "/lidar")
        lidar.CreateEnabledAttr(True)
        lidar.CreateMinRangeAttr(scan["min_range"])
        lidar.CreateMaxRangeAttr(scan["max_range"])
        lidar.CreateHorizontalFovAttr(scan["horizontal_fov"])
        lidar.CreateHorizontalResolutionAttr(scan["horizontal_resolution"])
        lidar.CreateVerticalFovAttr(scan["vertical_fov"])
        lidar.CreateVerticalResolutionAttr(scan["vertical_resolution"])
        lidar.CreateRotationRateAttr(scan["rotation_rate"])
        lidar.CreateYawOffsetAttr(0.0)
        lidar.CreateHighLodAttr(False)
        lidar.CreateDrawPointsAttr(False)
        lidar.CreateDrawLinesAttr(False)
        transform = UsdGeom.Xformable(lidar.GetPrim())
        transform.AddTranslateOp().Set(Gf.Vec3d(*mount["position"]))
        w, x, y, z = mount["orientation_wxyz"]
        transform.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
        lidar_prim = lidar.GetPrim()
    simulation.set_camera_view(eye=(1.5, 1.5, 1.0), target=(0.0, 0.0, 0.1))
    scene_usd = None
    if export_scene:
        output.mkdir(parents=True, exist_ok=True)
        scene_usd = output / "scene.usd"
        if not stage.Flatten().Export(str(scene_usd)):
            raise RuntimeError(f"Failed to export scene: {scene_usd}")
    return Scene(simulation, stage, robot_prim, Path(converter.usd_path), scene_usd, imu_prim, lidar_prim)


def main() -> None:
    """Launch Isaac manually, generate the scene, and optionally inspect it."""
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package-dir", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--config", type=Path, help="Defaults to PACKAGE_DIR/config/simulation.yaml")
    parser.add_argument("--output-dir", type=Path, default=Path(".cache/big_bertha_v2_scene"))
    parser.add_argument("--urdf", type=Path, help="Override conversion YAML asset_path")
    parser.add_argument("--preview", action="store_true", help="Keep the generated scene open, with physics paused")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    config = load_config(args.config or args.package_dir / "config/simulation.yaml")
    # Honor application headless setting unless the CLI explicitly enables it.
    args.headless = args.headless or (
        config.get("runtime", {}).get("headless", False) and not args.preview
    )
    # Load sensor schemas at startup, before USD caches its type registry.
    sensor_extensions = []
    if config["sensors"].get("imu", False) or config["sensors"].get("foot_contacts", False):
        sensor_extensions.append("--enable isaacsim.sensors.physics")
    if config["sensors"].get("lidar", False):
        sensor_extensions.append("--enable isaacsim.sensors.physx")
    args.kit_args = " ".join([args.kit_args, *sensor_extensions])
    app = AppLauncher(args).app
    try:
        scene = create_scene(
            config, package_dir=args.package_dir, output_dir=args.output_dir,
            urdf_path=args.urdf, device=args.device,
        )
        print(f"Generated scene: {scene.scene_usd}", flush=True)
        if args.preview:
            while app.is_running():
                app.update()
    except Exception:
        # Kit shutdown may terminate Python before it prints a pending error.
        import traceback

        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
