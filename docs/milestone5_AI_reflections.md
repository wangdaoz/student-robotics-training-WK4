Bugs that crash or misbehave:
  ● Backend
    1. Line 73: JointCommandError(e) is never raised, so a bad model path continues with model = None.
       I checked backend source file and verified that in line 73, the 'JointCommandError(e)' is never raised. It should be modified into 'raise JointCommandError(e)'

    2. stop_actuators uses "position" mode, but your actuators are torque motors (resolve_joint requires that). So stopping applied a torque equal to each joint's angle in radians.
       
       I checked the method 'stop_actuators' in the class: MujocoBackend and discovered that the default actuator mode is indeed 'position'; I also checked the model file again and verified that all motors are torque motors. 
       Thus, the default actuator mode should be changed to the 'torque' mode.

    3. stop_joint: low, high are undefined when there's no ctrlrange, which raises a NameError.
       I browsed the 'stop_joint(self)' method and discovered that 'low' and 'high' are local variable within a 'if' block. So 
       when there is no ctrlrange, 'low' and 'high' are unnecessary. Furthermore, next two lines of codes should be indented into the 'if' block.

    4. check_joint_state reloads the default scene and creates a new MjData. It always reports the starting pose of bhl_scene.xml, ignoring the live simulation and your --support choice.
        I browsed the function: 'check_joint_state(name, model, data) and found that I had forgotten to eliminate the first two lines of codes; They should have been removed when I was modifiying my first version codes.

    5. check_joint_limits uses joint_name, which is undefined (NameError). It also doesn't check for mj_name2id == -1, so an unknown name silently reads the last joint.
       I checked codes among the 'check_joint_limits(name, model, data)' and discovered that the variable was left in previous versions of codes and I forgot to change it to the arguement 'name'.

    6. run_joint (the M3 demo): the main loop never adds to saturated_steps and never updates the margin warning. The logged time is after the step while the logged state is from before it. The final row uses a P-only law that differs from the loop's.
       I checked corresponding segments of codes in the function; 'run_joint(args)' and discovered that loop never adds to saturated_steps and never updates the margin warning; The logged time should be recorded before the position and velocity were recorded; The final row indeed used a P-only law that differs from the loop's. 

       Then I thought about how to modify the codes to revise these problems; Finaly, 

    7. For --support freeze, __init__ loads the scene without removing the free joint.
          I checked the '__init__(...) and found that if the base is supported by freeze, the free joint should be because the freeze indeicates that the free base joint of the model should be fixed, which is equivalent to remove this free joint from the model. 