After I sumbitted my original version to the Claude Code, it gave me some feedback about the issues of my source file.

### Serious Bugs
    
    1. It crashes after every completed run.
       main() calls print_summary(summary), but the variable is named 'result', so I got NameError: name 'summary' is not defined. The run and the CSV finish, but nothing was printed and the exit code was 1.

       I check this segment of codes in my source file and discovered that I had forgot to assign the variable 'summary' with the value of the variable 'result'.

    2. The support report was wrong in every mode
       It showed tilt 180° and drift 0, even with --support none, where the robot falls over. There were two causes:
       The SupportMonitor was created on a new MjData before mj_forward. At that point the base orientation is all zeros, so the tilt calculation gave 180°.
       A few lines later, data = mujoco.MjData(model) created a second MjData. The loop stepped the new one, but the monitor kept reading the old one, which never moved, so drift was always 0

       I reviewed relevant segments of in the source file and verified that the issues was indeed existing as the feedback describes.

### Small Problems
    1. --model and --freeze-base did nothing.                                                                                --support now decides which scene loads, but the metadata still recorded argvs.model and argvs.freeze_base.

      I reviewed my codes and discovered this issue. The arguement '--support' deceides which scene loads and whether the scene is freezed. So, the arguments '--model' and '--freeze-base'. Then I will remove these two arguements in my revised version.

    2. sys.exit() inside run_sequence
       on a support mismatch skipped the "No motion was started" message and used a different exit path from your other errors.
       I browsed this segment of codes. And found this error description was too general and can not notify the user useful information. Then, I replaced this part with 'JointCommandError(f"support '{argvs.support}': free joint present = "
                                f"{has_free_joint(model)}, expected {expect_free} ({scene})").

    3. Unused, broken functions
       check_joint_actuator_existence and check_target_validity were never called. They also tested for None, which resolve_joint and validate_target never return, since they raise errors instead.

       Because the original version of the source file was modified many times, so some unnecessary help functions were still here. I check the codes among these function and compared to the library functions: resolve_joint and validate_target, these functions indeed have their own flaws. Furthermore, I removed these functions from the source file.

    4. A pose that isn't a mapping
       crashed with an AttributeError traceback. check_pose_structure now reports it as a normal validation error.
       I checked this part of codes and found this potential error in my codes. So I added this logic in this function on revised version. 

    5. Small clean-ups
       EXIT_OK and EXIT_INVALID_REQUEST were both imported and redefined. I kept only the imported ones. hold_target was computed twice, so I kept one. The top of the revised source file now shows how to run the program, which also appears in --help.