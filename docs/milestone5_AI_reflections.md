Bugs that crash or misbehave:
  ● Backend
   ## 1st version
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
   ## Improvement Version
       ● stop_actuators(self)
         <target = float(np.clip(target, *m.actuator_ctrlrange[act_id]))>
            
         The * is Python's argument-unpacking operator. It takes the two numbers stored in m.actuator_ctrlrange[act_id] and passes them to np.clip as two separate arguments: the lower bound and the upper bound.

         2. What m.actuator_ctrlrange[act_id] holds: 
            model.actuator_ctrlrange is an array with one row per actuator and two columns, [lower, upper], taken from the ctrlrange="..." attribute in the MJCF. Indexing it with act_id gives that actuator's row, for example:

                 m.actuator_ctrlrange[act_id]    # -> array([-10., 10.])

         3. What np.clip expects
            np.clip(value, lower, upper)
            That's three separate arguments, but the bounds arrive packed together as one two-element array.

         4. What the * does
           unpacks the array into separate arguments

       ● _monitor_update(self)
         <pos, quat = self.data.xpos[self._root], self.data.xquat[self._root]>
         what is variable: 'quat' and what is "self.data.xquat[self._root]"?

         # 'quat' is a variable that stores root body's orientation(robot's base faceing, leaning) relative to its parent body, stored as a quaternion

         # data.xquat
           MuJoCo computes two world-frame arrays for every body after each step:

           ● data.xpos: position of each body: [x, y, z] in metres

           ● data.xquat: Orientation of each body: a quaternion [w, x, y, z]

           world frame: both are measured relative to fixed world
             pos  = self.data.xpos[self._root]    # e.g. [0.0, 0.0, 0.80]      where the base is
             quat = self.data.xquat[self._root]   # e.g. [1.0, 0.0, 0.0, 0.0]  how the base is rotated

           Both arrays are filled in by mj_step (or mj_forward), which is why reset_simulation() calls mj_forward before _monitor_start() copies the starting values.

         # What quaternion is
           
           Four numbers: A rotation by angle θ around a unit axis (ax, ay, az)

           w = cos(θ/2)
           x, y, z = ax·sin(θ/2), ay·sin(θ/2), az·sin(θ/2)

           MuJoCo uses quaternions instead of roll/pitch/yaw angles because they have no singularities (no "gimbal lock") and are cheap to combine. MuJoCo always stores them in the order [w, x, y, z], with w first.

         # How _monitor_update() uses it
            The code compares the current orientation with the one saved at reset (self._start_quat):
            """
                dot = min(1.0, abs(float(np.dot(quat, self._start_quat))))
                self._max_tilt = max(self._max_tilt, math.degrees(2 * math.acos(dot)))
            """
            For two unit quaternions, the dot product equals cos(θ/2), where θ is the rotation angle between them. So 2 * acos(dot) recovers θ, which the code converts to degrees:
              ● Same orientation as at reset: dot = 1, so the tilt is 0°.
              ● Base fallen 90° onto its side: dot ≈ 0.707, so the tilt is 90°.

            Two small details:

                1. abs(...): q and -q describe the same rotation, so taking the absolute value avoids reporting about 360° for what is really no rotation.
                2. min(1.0, ...): rounding can push the dot product to something like 1.0000000002, and acos would then raise an error. Capping it at 1.0 prevents that.

       ● _monitor_update(self)
       """
        np.linalg.norm(pos - self._start_pos) 
        np.dot(quat, self._start_quat)
       """

        # np.linalg.norm(...): the length of a vector
          For a vector [a, b, c] it returns sqrt(a² + b² + c²), which is the straight-line (Euclidean) length

        # np.dot(...): the dot product of two vectors
          It multiplies matching entries and adds the results:
          < np.dot([a1, a2, a3, a4], [b1, b2, b3, b4]) = a1·b1 + a2·b2 + a3·b3 + a4·b4 >

          Line	   Operation	                     Input	                  Output	         Means
           drift	np.linalg.norm(pos - start_pos)	3D position difference	one distance (m)	how far the base moved
           tilt	np.dot(quat, start_quat)	      two orientations	      cos(θ/2)	         how far the base rotated

       ●  support_report(self)
           # round(...)

           round(...) is Python's built-in function for rounding a number to a fixed number of decimal places. round(x, n) returns x rounded to n digits after the decimal point:
           e.gs.
               """
                  round(2.68237194, 3)   # -> 2.682
                  round(0.19216, 3)      # -> 0.192
                  round(0.80003117, 4)   # -> 0.8
                  round(3.7)             # -> 4   (no second argument: rounds to a whole number, returns an int)
               """

           # How support_report() uses it:
              "max_base_drift_mm":   round(1000 * self._max_drift, 3),                       # mm, 3 decimals
              "max_base_tilt_deg":   round(self._max_tilt, 3),                               # degrees, 3 decimals
              "final_base_height_m": round(float(self.data.xpos[self._root][2]), 4),         # m, 4 decimals

            Note:
                 Halfway values go to the even neighbour
                 Python uses "banker's rounding": round(0.5) is 0, round(1.5) is 2 and round(2.5) is 2. Also, a value like 2.675 is stored as slightly less than that in binary, so round(2.675, 2) gives 2.67. Neither matters for a diagnostic report, but it's worth knowing in case a rounded result ever looks surprising.

● Robot Interface
   ## 1st version
    1. 'sys' isn't imported, so every error branch would itself crash with a NameError.

        I checked back to my robot interface and verified that I had indeed forgotten to import the 'sys' library. Furthermore, I didn't know that the exceptions/errors were reported by system and I need to import the 'sys' library.

    2. self._backend().stop_joint() calls the backend object as a function, which raises a TypeError.
       I reviewed the corresponding lines of codes and discovered that I wrote 'self._backend' with extra brace '()' by mistake.

    3. stop() deletes the stored arguments and never sets _stopped.
       I reviewed the method 'stop()' within the 'class' RobotInterface. Next, I thought whether I should delete the stored arguements; I think I shouldn't delete these arguements because stop all motion for a model doesn't mean deleting all relevant passed arguements. Finally, I made certain that I forgot to sets the flag '_stopped'.

    4. get_joint_state/get_joint_limits call input() inside the interface; the joint name should be passed in as an argument.
       For this feedback, it suggests that the joint name should be passed in as an argument. However, I think the object of the asigned joint might always be changed by users so I think allow users to input the name of the joint inside the robot interface is more reasonable. If the joint name only be passed in as an arguement, the users don't have option to change the name of a joint they want to query their states or limits.

    5. 'ValueError' from the backend isn't translated into an interface error.
        Within the backend file, I checked the codes among line 818 and within the robot interface, I checked the line 111; Then, I discovered that they are two different types of error not the same one. While I was coding, I didn't figure out the difference between these two types of error. Finally, I knew how to modifiy codes in my files.

    6. The module-level functions at the bottom of the file call things that don't exist (backend.step_forward, search_joint_names() with no model). The nested-quote f-string is a SyntaxError on Python 3.11 and older.
       I reviewed my robot interface and located at relevant segments of codes. In line 127: <joint_names = backend.search_joint_names()>, I forgot to remove this function after I define a same method for the 'class' RobotInterface.
       In line 144: <model, data = backend.step_forward(steps)> for function: step(steps), while I was writing codes, I thought in backend, there are already segments of codes that have the same function as "step_forward(steps)" so I thought it was not necessary to write such as method for MujocoBackend class but I forgot to remove this function in robot interface file.

● Controllers

   ## 1st versions
      
      1. load_pose_config raises JointCommandError, which isn't defined in that file.

         I reviewed my pose controller file and discovered that I indeed forgot to define the class 'JointCommandError', which will cause a error report when the program runs into relevant segments of codes. In pose controller I should have defined the 'class': JointCommandError

      2. If the backend fails, run() calls print_summary(None), which raises a TypeError.
         I reviewed the segment of codes and recalled while I was writing codes, based on my logic of the architecture, I think once the summary is returned from the backend through robot interface, it indicates that the backend succeeds; The backend is impossible to fail. Then I asked Claude Code to explain this issue furthermore. With the explainaton, I figured it out that within the 1st version robot interface, the following segment of codes:
         """
            try:
                result_flag, result_msg = self._backend.run_poses()
            except Exception as exc:
                print(f"error: {exc}", file=sys.stderr)
                print("No motion was started.", file=sys.stderr)
                return backend.EXIT_INVALID_REQUEST, None, None
         """
         The exception stops here. From the controller's point of view, running_pose_sequence() returned normally.

      3. Both main() functions run 'get_joint_limits' instead of the demos
         After I finished my 1st version of source files, I ran each function/operation via robot interface separately not together. the 'get_joint_limits' was the last function I ran. However, I didn't run demos; I didn't run all relevant functions among a reasonable sequence, which is a problem in the testing of the source files.