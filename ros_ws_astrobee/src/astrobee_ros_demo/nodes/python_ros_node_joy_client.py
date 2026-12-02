#!/usr/bin/env python

import numpy as np
import rospy
import time

from astrobee_ros_demo.util import *
import astrobee_joy_teleop.msg

import geometry_msgs.msg
import std_srvs.srv
import ff_msgs.msg
import ff_msgs.srv
import actionlib


# Perch arm
TILT_LIMITS_DEG    = (-20.0, 180.0)    # See arm_nodelet.cc for limits - Stowed 180, deployed 0
PAN_LIMITS_DEG     = (-90.0, 90.0)     # See arm_nodelet.cc for limits - When viewed top-down, arm on top: +ve CW
STEP_DEG           = 1.0               # Degrees per D-pad step


class BeecoreController(object):
    """
    Class implementing a custom controller that sends body/arm commands to the NASA Astrobee.
    """

    def __init__(self):
        """
        Initialise controller class
        """

        # Namespace
        self.ns = rospy.get_param("~ns", "honey")

        # Set action/topic/service nammes
        rospy.loginfo("Namespace: %s", self.ns)
        if self.ns:
            self.action_ns = "/{}/beh/arm".format(self.ns)
            self.joint_sample_topic = "/{}/beh/arm/joint_sample".format(self.ns)
            self.arm_state_topic = "/{}/beh/arm/arm_state".format(self.ns)
        else:
            self.action_ns = "/beh/arm"
            self.joint_sample_topic = "/beh/arm/joint_sample"
            self.arm_state_topic = "/beh/arm/arm_state"

        # Initialise parameters from file
        self.arm_pan_tilt_enabled = rospy.get_param("/arm_pan_tilt_enabled", False)
        self.controller_rate = rospy.get_param("/rates/controller_rate", 5.0)
        self.max_force = np.array(rospy.get_param("/wrench_command/max_force", [0.6, 0.3, 0.3]))
        self.max_torque = np.array(rospy.get_param("/wrench_command/max_torque", [0.06, 0.03, 0.03]))
        self.mass = rospy.get_param("/robot_sim/mass", 9.7756)
        self.inertia = np.array(rospy.get_param("/robot_sim/inertia", [0.1737, 0.1649, 0.1865]))
        self.flight_assist_enabled = rospy.get_param("/flight_assist/enabled", True)
        self.lin_vel_decay_time = rospy.get_param("/flight_assist/lin_vel_decay_time", 1.0)
        self.ang_vel_decay_time = rospy.get_param("/flight_assist/ang_vel_decay_time", 1.0)

        # Initialise basic parameters
        self.dt = 1
        #self.rate = rospy.Rate(5)
        self.rate = rospy.Rate(self.controller_rate)
        self.start = False
        self.state = np.zeros((13, 1))
        self.state[9] = 1
        self.t0 = 0.0
        self.twist = None
        self.pose = None

        # Initialise gamepad params
        # Perch arm
        self.arm_pan = None        # Measured, ArmGoal degrees
        self.arm_tilt = None       # Measured, ArmGoal degrees
        self.cmd_pan = 0.0         # Last successful D-pad pan, ArmGoal degrees
        self.cmd_tilt = 0.0        # Last successful D-pad tilt, ArmGoal degrees
        self.dpad_prev = None      # D-pad pressed on the previous message
        self.buttons_prev = {}     # Button pressed on the previous message, by name
        self.gripper_state = None  # Last reported ArmGripperState (CLOSED 3, OPEN 4), None until first message
        self.arm_busy = False      # An arm goal is running
        self.arm_goal = None       # Last arm goal sent
        # Body wrench
        self.joy_wrench = np.zeros((6, ))
        # Wrench limits
        self.wrench_limits = np.concatenate((self.max_force, self.max_torque))


        # Data timestamps and validity threshold
        self.ts_threshold = 1.0
        self.pose_ts = 0.0
        self.twist_ts = 0.0
        self.joy_wrench_ts = 0.0
        self.last_wrench_ts = 0.0

        # Set publishers and subscribers
        self.set_services()
        self.set_subscribers_publishers()

        # Change onboard timeout
        new_timeout = ff_msgs.srv.SetFloatRequest()
        new_timeout.data = 1.5
        ans = self.pmc_timeout(new_timeout)
        if not ans.success:
            rospy.logerr("Couldn't change PMC timeout.")
            exit()
        else:
            rospy.loginfo("Timeout updated.")

        self.run()


    # ---------------------------------
    # BEGIN: Callbacks Section
    # ---------------------------------

    def pose_sub_cb(self, msg=geometry_msgs.msg.PoseStamped()):
        """
        Pose callback to update the agent's position and attitude.

        :param msg: estimated pose, defaults to geometry_msgs.msg.PoseStamped()
        :type msg: geometry_msgs.msg.PoseStamped
        """

        self.pose_ts = msg.header.stamp.secs + 1e-9 * msg.header.stamp.nsecs
        self.pose = np.array([[msg.pose.position.x,
                               msg.pose.position.y,
                               msg.pose.position.z,
                               msg.pose.orientation.x,
                               msg.pose.orientation.y,
                               msg.pose.orientation.z,
                               msg.pose.orientation.w]]).T
        # Update state variable
        self.state[0:3] = self.pose[0:3]
        self.state[6:10] = self.pose[3:7]


    def twist_sub_cb(self, msg=geometry_msgs.msg.TwistStamped()):
        """
        Twist callback to update the agent's linear and angular velocities.

        :param msg: estimated velocities
        :type msg: geometry_msgs.msg.TwistStamped
        """

        self.twist_ts = msg.header.stamp.secs + 1e-9 * msg.header.stamp.nsecs
        self.twist = np.array([[msg.twist.linear.x,
                                msg.twist.linear.y,
                                msg.twist.linear.z,
                                msg.twist.angular.x,
                                msg.twist.angular.y,
                                msg.twist.angular.z]]).T
        # Update state variable
        self.state[3:6] = self.twist[0:3]
        self.state[10:13] = self.twist[3:6]


    def joy_wrench_sub_cb(self, msg=geometry_msgs.msg.WrenchStamped()):
        """
        Joystick callback to update the force/torque control messages.

        :param msg: wrench command from joystick
        :type msg: geometry_msgs.msg.WrenchStamped
        """

        self.joy_wrench_ts = msg.header.stamp.secs + 1e-9 * msg.header.stamp.nsecs
        self.joy_wrench = np.array([msg.wrench.force.x,
                                    msg.wrench.force.y,
                                    msg.wrench.force.z,
                                    msg.wrench.torque.x,
                                    msg.wrench.torque.y,
                                    msg.wrench.torque.z])

        self.last_wrench_ts = rospy.get_time()


    def joint_sample_sub_cb(self, msg=ff_msgs.msg.JointSampleStamped()):
        """
        Arm joint sample callback to track the perch arm's measured pan and
        tilt, in ArmGoal degrees.

        :param msg: arm joint samples
        :type msg: ff_msgs.msg.JointSampleStamped
        """

        for sample in msg.samples:
            if sample.name == "pan":
                self.arm_pan = sample.angle_pos
            elif sample.name == "tilt":
                self.arm_tilt = sample.angle_pos


    def gripper_state_sub_cb(self, msg=ff_msgs.msg.ArmStateStamped()):
        """
        Gripper state callback. Reads only the gripper part of the arm state, so a
        request for the state the gripper is already in is not sent.

        :param msg: arm state; only gripper_state is used
        :type msg: ff_msgs.msg.ArmStateStamped
        """

        self.gripper_state = msg.gripper_state.state


    def joy_arm_sub_cb(self, msg=astrobee_joy_teleop.msg.JoyArm()):
        """
        Perch arm joystick callback. Buttons send one goal per press, ignored
        while an arm goal is running. D-pad steps pan/tilt while held, starting from the arm's
        measured pose, one step per completed goal.

        :param msg: perch arm joystick state
        :type msg: astrobee_joy_teleop.msg.JoyArm
        """

        if self.button_pressed("deploy", msg.deploy):
            rospy.loginfo("ARM: Deploy")
            self.send_arm_goal(ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.ARM_DEPLOY))

        if self.button_pressed("stow", msg.stow):
            rospy.loginfo("ARM: Stow")
            self.send_arm_goal(ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.ARM_STOW))

        # A request for the state the gripper is already in still runs the full motion and holds the
        # arm in SETTING, so the opposite request straight after is rejected. Skip it instead.
        if self.button_pressed("gripper_open", msg.gripper_open):
            if self.gripper_state == ff_msgs.msg.ArmGripperState.OPEN:
                rospy.loginfo("ARM: Gripper already open, ignored")
            else:
                rospy.loginfo("ARM: Gripper Open")
                self.send_arm_goal(ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.GRIPPER_OPEN))

        if self.button_pressed("gripper_close", msg.gripper_close):
            if self.gripper_state == ff_msgs.msg.ArmGripperState.CLOSED:
                rospy.loginfo("ARM: Gripper already closed, ignored")
            else:
                rospy.loginfo("ARM: Gripper Close")
                self.send_arm_goal(ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.GRIPPER_CLOSE))

        if self.arm_pan_tilt_enabled:

            # D-pad pan/tilt
            dpad = msg.pan != 0 or msg.tilt != 0
            fresh = dpad and not self.dpad_prev
            self.dpad_prev = dpad

            if not dpad:
                return

            if self.arm_pan is None or self.arm_tilt is None:
                rospy.logwarn("ARM: no joint samples on " + self.joint_sample_topic + ", D-pad ignored")
                return

            # Fresh press: start from the measured pose, and override any running goal
            if fresh:
                self.cmd_pan = self.arm_pan
                self.cmd_tilt = self.arm_tilt
            # Held: wait for the running goal
            elif self.arm_busy:
                return

            pan = float(np.clip(self.cmd_pan + msg.pan * STEP_DEG, *PAN_LIMITS_DEG))
            tilt = float(np.clip(self.cmd_tilt + msg.tilt * STEP_DEG, *TILT_LIMITS_DEG))

            # At a limit
            if pan == self.cmd_pan and tilt == self.cmd_tilt:
                return

            # One axis -> ARM_PAN / ARM_TILT, both -> ARM_MOVE
            if msg.pan != 0 and msg.tilt != 0:
                goal = ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.ARM_MOVE, pan=pan, tilt=tilt)
            elif msg.pan != 0:
                goal = ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.ARM_PAN, pan=pan)
            else:
                goal = ff_msgs.msg.ArmGoal(command=ff_msgs.msg.ArmGoal.ARM_TILT, tilt=tilt)

            rospy.loginfo("ARM: command=%d pan=%.1f tilt=%.1f", goal.command, pan, tilt)
            self.send_arm_goal(goal)


    def start_srv_callback(self, req=std_srvs.srv.SetBoolRequest()):
        """
        Service to start the operation of the autonomous control.

        :param req: request state
        :type req: std_srvs.srv.SetBoolRequest
        :return: success at starting
        :rtype: std_srvs.srv.SetBoolResponse
        """
        state = req.data
        ans = std_srvs.srv.SetBoolResponse()
        if state:
            ans.success = True
            ans.message = "Node started!"

            self.t0 = rospy.get_time()
            # Disable onboard controller
            obc = std_srvs.srv.SetBoolRequest()
            obc.data = False
            self.onboard_ctl(obc)
            self.start = True
        else:
            ans.success = True
            ans.message = "Node stopped!"
            # Enable onboard controller
            obc = std_srvs.srv.SetBoolRequest()
            obc.data = True
            self.onboard_ctl(obc)
            self.start = False

        return ans

    # ---------------------------------
    # END: Callbacks Section
    # ---------------------------------


    def set_subscribers_publishers(self):
        """
        Helper function to create all publishers and subscribers.
        """

        # Subscribers
        self.pose_sub = rospy.Subscriber("~pose_topic",
                                         geometry_msgs.msg.PoseStamped,
                                         self.pose_sub_cb)
        self.twist_sub = rospy.Subscriber("~twist_topic",
                                          geometry_msgs.msg.TwistStamped,
                                          self.twist_sub_cb)
        self.joy_wrench_sub = rospy.Subscriber("/joy_wrench",
                                                geometry_msgs.msg.WrenchStamped,
                                                self.joy_wrench_sub_cb)
        self.joint_sample_sub = rospy.Subscriber(self.joint_sample_topic,
                                                 ff_msgs.msg.JointSampleStamped,
                                                 self.joint_sample_sub_cb,
                                                 queue_size=1)
        self.gripper_state_sub = rospy.Subscriber(self.arm_state_topic,
                                                  ff_msgs.msg.ArmStateStamped,
                                                  self.gripper_state_sub_cb,
                                                  queue_size=1)
        self.joy_arm_sub = rospy.Subscriber("/joy_arm",
                                            astrobee_joy_teleop.msg.JoyArm,
                                            self.joy_arm_sub_cb,
                                            queue_size=10)

        # Publishers
        self.control_pub = rospy.Publisher("~control_topic",
                                           ff_msgs.msg.FamCommand,
                                           queue_size=1, latch=True)

        self.flight_mode_pub = rospy.Publisher("~flight_mode",
                                               ff_msgs.msg.FlightMode,
                                               queue_size=1)


    def set_services(self):
        """
        Helper function to create all services.
        """

        # Astrobee control disable and timeout change service
        self.onboard_ctl = rospy.ServiceProxy("~onboard_ctl_enable_srv",
                                              std_srvs.srv.SetBool)
        self.pmc_timeout = rospy.ServiceProxy("~pmc_timeout_srv",
                                              ff_msgs.srv.SetFloat)

        # With use_sim_time, ROS time reads 0 until the first /clock arrives.
        # A timeout started at 0 expires the moment the clock jumps to sim time, so wait for the clock first.
        while rospy.get_rostime().is_zero() and not rospy.is_shutdown():
            time.sleep(0.1)

        # Perch arm action client
        rospy.loginfo("Waiting for arm action server: %s", self.action_ns)
        self.arm_client = actionlib.SimpleActionClient(self.action_ns, ff_msgs.msg.ArmAction)
        if not self.arm_client.wait_for_server(rospy.Duration(5.0)):
            rospy.logerr("Arm action server not available: %s" % self.action_ns)
            exit()
        else:
            rospy.loginfo("Arm action server connected.")

        # Start service
        self.start_service = rospy.Service("~start_srv", std_srvs.srv.SetBool,
                                           self.start_srv_callback)

        # Wait for services
        self.onboard_ctl.wait_for_service()
        self.pmc_timeout.wait_for_service()


    def button_pressed(self, name, held):
        """
        True once per press, on the released -> pressed edge, and only if no arm goal is running.
        Repeats while held preempted the first goal and left the arm behaviour stuck in SETTING.

        :param name: button name, used to remember its previous state
        :type name: str
        :param held: button state in this message
        :type held: bool
        :return: True if a goal should be sent now
        :rtype: bool
        """

        fresh = bool(held) and not self.buttons_prev.get(name, False)
        self.buttons_prev[name] = bool(held)
        if fresh and self.arm_busy:
            rospy.logwarn("ARM: %s ignored, previous arm goal still running", name)
            return False
        return fresh


    def send_arm_goal(self, goal):
        """
        Send an arm goal, preempting the current one.

        :param goal: arm goal, with only the fields its command uses set
        :type goal: ff_msgs.msg.ArmGoal
        """

        self.arm_goal = goal
        self.arm_busy = True
        self.arm_client.send_goal(goal, done_cb=self.arm_done_cb)


    def arm_done_cb(self, state, result):
        """
        Arm goal finished, in any terminal state. A D-pad step only advances
        the commanded pan/tilt if it succeeded.
        """

        if result is not None and result.response == ff_msgs.msg.ArmResult.SUCCESS:
            if self.arm_goal.command in (ff_msgs.msg.ArmGoal.ARM_PAN, ff_msgs.msg.ArmGoal.ARM_MOVE):
                self.cmd_pan = self.arm_goal.pan
            if self.arm_goal.command in (ff_msgs.msg.ArmGoal.ARM_TILT, ff_msgs.msg.ArmGoal.ARM_MOVE):
                self.cmd_tilt = self.arm_goal.tilt

        self.arm_busy = False


    def check_data_validity(self):
        """
        Helper function to check the data validity.

        :return: True if data is valid, False otherwise
        :rtype: boolean
        """

        pos_val = False
        vel_val = False

        # Check state validity
        if rospy.get_time() - self.pose_ts < self.ts_threshold:
            pos_val = True
        if rospy.get_time() - self.twist_ts < self.ts_threshold:
            vel_val = True
        # TODO(@User): Add further conditions that are needed for control update

        if pos_val is False or vel_val is False:
            rospy.logwarn("Skipping control. Validity flags:\nPos: "
                          + str(pos_val) + "; Vel: " + str(vel_val))

        return pos_val and vel_val


    def create_control_message(self):
        """
        Helper function to create the control message to be published

        :return: control input to vehicle
        :rtype: ff_msgs.msg.FamCommand()
        """

        # Create message
        u = ff_msgs.msg.FamCommand()

        # Fill header
        u.header.frame_id = 'body'
        u.header.stamp = rospy.Time.now()

        # Fill force / torque messages
        u.wrench.force.x = self.u_traj[0]
        u.wrench.force.y = self.u_traj[1]
        u.wrench.force.z = self.u_traj[2]
        u.wrench.torque.x = self.u_traj[3]
        u.wrench.torque.y = self.u_traj[4]
        u.wrench.torque.z = self.u_traj[5]

        # Set control mode and status
        u.status = 3
        u.control_mode = 2

        return u


    def world_to_body(self, v):
        """
        Rotate a world-frame vector into the body frame using the current
        attitude estimate.

        :param v: world-frame vector
        :type v: numpy.ndarray, shape (3,)
        :return: body-frame vector
        :rtype: numpy.ndarray, shape (3,)
        """

        # state[6:10] is the body-to-world quaternion, (x, y, z, w).
        # Conjugating it gives world-to-body.
        q = self.state[6:10, 0]
        u = -q[0:3]
        w = q[3]

        t = 2.0 * np.cross(u, v)
        return v + w * t + np.cross(u, t)


    def damping_wrench(self):
        """
        Flight assist (viscous damping). Returns a body-frame wrench opposing the current velocity.

        :return: damping wrench, force then torque
        :rtype: numpy.ndarray, shape (6,)
        """

        v_world = self.state[3:6, 0]
        w_body = self.state[10:13, 0]

        force = self.world_to_body(-(self.mass / self.lin_vel_decay_time) * v_world)
        torque = - (self.inertia / self.ang_vel_decay_time) * w_body

        return np.concatenate((force, torque))


    def create_flight_mode_message(self):
        """
        Helper function to create the flight mode message.

        Here we use the flight-mode difficult to have full access to the
        actuation capabilities of the Astrobee.
        """

        fm = ff_msgs.msg.FlightMode()

        fm.name = "difficult"

        fm.control_enabled = False

        fm.att_ki = Vec(0.002, 0.002, 0.002)
        fm.att_kp = Vec(4.0, 4.0, 4.0)
        fm.omega_kd = Vec(3.2, 3.2, 3.2)

        fm.pos_kp = Vec(.6, .6, .6)
        fm.pos_ki = Vec(0.0001, 0.0001, 0.0001)
        fm.vel_kd = Vec(1.2, 1.2, 1.2)

        fm.speed = 3

        fm.tolerance_pos = 0.2
        fm.tolerance_vel = 0
        fm.tolerance_att = 0.3490
        fm.tolerance_omega = 0
        fm.tolerance_time = 1.0

        fm.hard_limit_accel = 0.0200
        fm.hard_limit_omega = 0.5236
        fm.hard_limit_alpha = 0.2500
        fm.hard_limit_vel = 0.4000

        return fm


    def run(self):
        """
        Main operation loop.
        """

        while not rospy.is_shutdown():

            # Only do something when started
            if self.start is False:
                self.rate.sleep()
                #rospy.loginfo("Sleeping...")
                continue

            # Use self.pose, self.twist to generate a control input
            t = rospy.get_time() - self.t0
            val = self.check_data_validity()
            if val is False:
                self.rate.sleep()
                continue

            # - Start of the control section
            #
            # Here the user should modify the variable u_traj that is posteriorly sent
            # to the robot. The variable u_traj is an array containing a 3D force
            # (on u_traj[0:3]) and 3D torque (on u_traj[3:]).
            tin = rospy.get_time()

            # self.u_traj = np.zeros((6, ))  # TODO(@User): use your controller here


            # Ignore stale joy_wrench data (>1 sec) - Use a separate timing var in case joy_wrench_ts is empty
            if rospy.get_time() - self.last_wrench_ts > 1.0:
                rospy.logwarn_throttle(1.0, "Stale joystick wrench data, ignoring.")
                stick = np.zeros((6, ))
            else:
                stick = self.joy_wrench

            # Flight assist
            if self.flight_assist_enabled:
                self.u_traj = stick + self.damping_wrench()
            else:
                self.u_traj = stick

            # Final limit on the total command
            self.u_traj = np.clip(self.u_traj, -self.wrench_limits, self.wrench_limits)


            #tout = rospy.get_time() - tin
            #rospy.loginfo("Time for control: " + str(tout))

            # Create control input message
            u = self.create_control_message()
            fm = self.create_flight_mode_message()

            # Publish control
            self.control_pub.publish(u)
            self.flight_mode_pub.publish(fm)
            self.rate.sleep()


if __name__ == "__main__":
    rospy.init_node("python_ros_node_joy_client")
    dmpc = BeecoreController()
    rospy.spin()
