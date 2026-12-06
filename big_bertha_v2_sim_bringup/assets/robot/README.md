# Robot import inputs

`urdf_conversion.yaml` is the saved training URDF converter configuration,
originally copied from
`/home/jayesh/Projects/spider_bot_training/assets/usd/big_bertha_v2/config.yaml`.
It supplies the robot import settings for `simulation/scene.py`.

`asset_path` identifies the source URDF. The builder preserves importer options
and redirects `usd_dir` into its generated output directory. An explicit
`--urdf` argument can override the source path without editing this YAML.

`big_bertha_v2.usd` is the manually authored scene supplied as a visual
reference. The builder does not load or overwrite it. It generates its own
robot USD and flat-ground scene from the URDF and conversion settings.

The ROS description and packaged meshes live in `big_bertha_v2_description`.
Runtime actuator control, policy playback, and sensors are separate from
URDF conversion and are not implemented by this scene-generation step.
