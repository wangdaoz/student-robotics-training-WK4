### Support the robot
  ## Commands
     '''
         python -c "import mujoco; m = mujoco.MjModel.from_xml_path('models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/berkeley_humanoid_lite.xml'); print('root body:', m.body(1).name); print('joint 0:', m.joint(0).name, 'type', m.jnt_type[0], '(0 = free)'); print('nq', m.nq, 'nv', m.nv)"
     '''
     Expected Results:
                      root body: base
                      joint 0: base_freejoint type 0 (0 = free)
                      nq 29 nv 28

     Confirmation:
     '''
        python -c "import mujoco; m = mujoco.MjModel.from_xml_path('models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/berkeley_humanoid_lite.xml'); print('joints:', m.njnt, ' actuators:', m.nu); print('joint types:', list(m.jnt_type))"
     '''
     Expected Results:
                      joints: 23  actuators: 22
                      joint types: [np.int32(0), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3), np.int32(3)]