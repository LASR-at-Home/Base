# LASR BASE development guide

## Creating a new package
1. `cd` to the relevent directory (this will be one of the folders in common)
2. Run `ros2 pkg create --build-type ament_python <package_name>`
    - Use `--build-type ament_cmake`instead for C++ packages or interface packages
3. Add virtual environment support for your package (refer to: [venv guide](ament_virtualenv_guide.md)) 
4. Add API documentation support: run `rosdoc2 default_config --package-path <package_path>` (or copy the
   `rosdoc2.yaml` of a similar package), add `<rosdoc2>rosdoc2.yaml</rosdoc2>` to the `<export>` section of
   `package.xml`, and write a `README.md` (see [Building API documentation](#building-api-documentation-rosdoc2))


## Supporting Documentation
- [YASMIN](YASMIN_PORT.md)
- [Virtual Environment](ament_virtualenv_guide.md)
- [Building API documentation](#building-api-documentation-rosdoc2)

## Key Do's and Don't

### Do's
 - For state machine (YASMIN) 
    - set sigint_handler true only for top level SM. 
    - Always use dedicated states for service clients, subscriber states and so on. This is becuase spins and threading is handled under the hood hence is more reliable.

### Dont's
 - Prevent using rclpy.spin() as can cause issues with callbacks

## Building API documentation (rosdoc2)

API documentation is generated with [rosdoc2](https://github.com/ros-infrastructure/rosdoc2).
Every Python package has a `rosdoc2.yaml` (referenced from its `package.xml` via
`<rosdoc2>rosdoc2.yaml</rosdoc2>`) that tells rosdoc2 where the Python sources live.
Interface (`ament_cmake`) packages use rosdoc2's defaults.

To build all packages locally:

```bash
python3 -m pip install rosdoc2
source /opt/ros/humble/setup.bash   # optional, lets autodoc import rclpy etc.
documentation/build_docs.sh         # output in docs_output/, open docs_output/index.html
```

To build a single package:

```bash
rosdoc2 build --package-path skills
rosdoc2 open ./docs_output
```

Modules that need heavy third-party dependencies not installed in the docs environment
(e.g. `torch`, `whisper`) are skipped by autodoc with a warning. Add the `rosdoc2.yaml`
reference to any new package's `package.xml`; run `rosdoc2 default_config --package-path <pkg>`
to generate a starting config.

The `Continuous` GitHub workflow builds and deploys the documentation to `lasr-at-home/docs`
on every push to `main`.
