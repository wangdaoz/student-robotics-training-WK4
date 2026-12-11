### Milestone

 Milestone 4 - Multi-Joint Pose and Motion Sequence

### Current objective
    Support the robot. If it falls, the arm data is hard to interpret. Fix the base in a separate, clearly named scene file and document the change. If you remove the free joint, the qpos/qvel addresses shift, so look them up by name. Joints you don't command may also swing, so hold them or note it.

### Work Completed
    1. found the root body and its free joint 
    2. Make the support scene
       Create a new file next to the robot XML, the path: 
       <"models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/bhl_fixed_base_test.xml">
    3. Make the support scene as the default scene when inputting argument: '--scene' in the command line.
    4. Look up every address by name
       Rerun your Milestone 1 inventory on the support scene.

### Commands or test run

     '''
         python -c "import mujoco; m = mujoco.MjModel.from_xml_path('models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/berkeley_humanoid_lite.xml'); print('root body:', m.body(1).name); print('joint 0:', m.joint(0).name, 'type', m.jnt_type[0], '(0 = free)'); print('nq', m.nq, 'nv', m.nv)"
     '''
     '''
        python -c "import mujoco; m = mujoco.MjModel.from_xml_path('models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/berkeley_humanoid_lite.xml'); print('joints:', m.njnt, ' actuators:', m.nu); print('joint types:', list(m.jnt_type))"
     '''
    '''
       unset PYTHONPATH 
       source .venv/bin/activate
       python -m src.pose_control_original_version --margin 0.03
       python -m src.joint_inventory
       deactivate
    '''
### Blockers
    1. I didn't know how to make a separte scene file for fixed base.
    2. After I made fixed base scene file, I didn't know how to let Git not report this change in the submodule.


### How I invetigated
    For Blocker 1, I asked Claude Code directly and it taught me how to do it with detailed steps.
    For Blocker 2, I asked CHatGPT for this question and it provided me two options with corresponding commands and I chose the the command for the option: Git to ignore changes inside the submodule and inputted the command in the terminal.

### AI tools used

Claude Code
ChatGPT

### What I Learned
    How to make a scene file whose scene is weld to the world. What command to input to let Git ignore changes in a submodule.