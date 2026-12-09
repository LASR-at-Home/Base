# Manipulation

Arm and gripper control for TIAGo.

## Packages

- `lasr_manipulation_actions`: grasping pipeline (open-vocabulary detection → pregrasp → arm
  alignment → gripper) driven by commands on `/command`, with a Tk GUI (`grasp_gui`) and a
  terminal tool (`arm_cli`) for testing. See its README.

Simpler human-assisted object exchange (the robot holds out its gripper and a person places or
takes the object) is provided by the `ReceiveObject` and `HandoverObject` skills in `skills`.
