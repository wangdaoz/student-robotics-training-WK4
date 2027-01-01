•	What is the smallest useful abstraction boundary between a controller and MuJoCo?

    A joint-level, name-based boundary
    For example, the controller can read a joint's state, read its limits, send it one command, advance time, reset, and stop. Everything about how that happens stays below the line.
    Among robot interface,
    e.gs.
           Method	                     Why the controller needs it	                       Could a real robot provide it?
         get_joint_names()	     Check pose files and requests before motion	                      Yes (from config)
         get_joint_state(name)	       Feedback for the PD loop	                                      Yes (encoders)
         get_joint_limits(name)	          Reject unsafe targets	                                      Yes (config or firmware)
         get_command_limits(name)	Check max_control and clip the controller output                  Yes (driver limits)
         command_joint(name, u)	               Actuators needs 	                                      Yes
     step(n), get_time(), get_timestep()   Keep the loop running at a fixed rate; timestamp logs	  Yes, but the meaning changes (see question 2)
        reset(), stop(), close()	  Known start state, safe termination, clean shutdown	      Partly: 'reset' changes meaning

    ### Which side the PD loop belongs on?
        The PD law, pose sequencing are put above the boundary in this milestone; Milestones 3 and 4 are about controller, so it has to be code I can read, log and tune. 
        If the PD loop moved into the backend, the backend would need gains and poses, which is the problem the first version had.

•	Which MuJoCo concepts should not leak into a future hardware-independent API?

    MjModel / MjData: the simulator's internal data structures.
    qpos and qvel addresses, and the difference between them: a free joint takes 7 slots in qpos but 6 in qvel. That's pure MuJoCo bookkeeping.
    Joint, body and actuator IDs, and mj_name2id: use names instead.
    data.ctrl and how it's interpreted: whether ctrl means torque or a position target depends on the actuator's gain and bias types. The interface should state one meaning and enforce it.
    ctrlrange, forcerange and gear: only the combined result (command_limits) should cross the boundary.
    MuJoCo enums (mjtJoint, mjtTrn, ...), MjSpec, keyframes, the viewer, and contact arrays.
    Quaternion order: MuJoCo stores quaternions w-first ([w, x, y, z]); other libraries often use x-first. If orientation ever crosses the boundary, define the order yourself.

    ### Concepts that leak more quietly:
        
        ● step(n): in simulation, physics waits for me. On hardware, time keeps moving; step() would mean "wait for the next control period". The controller code can stay the same, but the contract changes from "advance the simulation" to "advance to the next control tick".
        ● reset(): a simulator can teleport the robot back to its start pose; a real robot can't. On hardware, reset() would probably mean "move slowly to the home pose and clear faults", which takes time and can fail.
        ● Torque commands: my interface assumes torque-controlled joints. Many real actuator drivers take position targets and run their own PD loop.

        ● Support diagnostics: has_floating_base() and support_report() (floor contacts, weld, freeze) are simulation experiments, not robot capabilities. A real robot has no "weld" mode, and it would report base motion from an IMU, if at all. I come back to these in question 4.


•	How can I test an interface without building a large mock framework?

    1. A small fake backend. FakeBackend has the same methods as MujocoBackend and about 60 lines of simple physics. Python only cares that the methods exist (duck typing), so no mock library is needed. My control it completely: I can break step() on purpose to test error translation, or check fake.u to confirm that nothing reached the "hardware".
    2. Test at the boundary. Check what crosses the interface (commands refused or delivered, errors translated, the stopped flag), not the internal details.
    3. A few end-to-end tests on the real model. These catch the things a fake can't, such as scene files, actuator types and real limits.
    4. Make each test able to fail. Put a bug back and watch a test go red. Four of last week's bugs were each caught this way.
       
    A contract test: the fake is only useful if it behaves like the real backend. We can run the same checks against both:
     """
        @pytest.fixture(params=["fake", "mujoco"])
        def any_backend(request):
        if request.param == "fake":
            return FakeBackend()
        if not os.path.isfile(run_pose_demo.MODEL_PATH):
            pytest.skip("Berkeley model not found")
        from src.Mile5_MuJoCo_Backend import MujocoBackend
            return MujocoBackend(run_pose_demo.MODEL_PATH, freeze_base=True)

        def test_backend_contract(any_backend):
            names = any_backend.joint_names()
            assert names and all(isinstance(n, str) for n in names)
            q, v = any_backend.joint_state(names[0])
            assert isinstance(q, float) and isinstance(v, float)
            any_backend.set_joint_command(names[0], 0.0)
            t0 = any_backend.time()
            any_backend.step(10)
            assert any_backend.time() > t0
            any_backend.reset_simulation()
            assert any_backend.time() == 0.0

•	Review my design for over-engineering.
    Overall, the design is reasonably lean. It uses no inheritance, no plugin system and no abstract base classes. It has one backend class, one interface class, two controllers, one helper file and two run scripts. Each piece has a reason to exist.

    Worth keeping:

       • The run scripts. They're the one place that knows about MuJoCo, and they're what lets you test the controllers on a fake.
       • Mile5_control_common.py. It stops bounded_control, smoothstep and target validation from being copied into both controllers.
       • Refusing invalid commands instead of clipping them, plus the stopped flag. These are small, and they enforce safety rules the handbook cares about.

    Candidates to trim or move:

      • has_floating_base() and support_report() on the interface. Only the run script and the support check use them, and both are simulation-specific (question 2). Since the run script already knows it's using MuJoCo, it could ask the backend directly. That would remove two methods that a hardware backend would have to fake.
      • The --check-support mode inside the pose controller. It's a simulation test, not pose control. It could live in the run script or a small separate script. I'd call this borderline: it's useful, but it's the main place where simulation ideas reach the controller.
      • Leftover MuJoCo labels in the controllers. Your joint controller's summary still records "freeze_base": a.freeze_base, and the pose controller records a.support. These are backend options showing up in controller output. robot.describe() already reports free_joint_removed and the model path, so the controller could drop them.
      • describe() and close(). These are small and cheap, so keep them. Just be aware they're conveniences, not control needs.
      • The duplicate check_pose_structure() in your pose controller. It's not over-engineering, but one copy should go: Python silently uses the second definition.