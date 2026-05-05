'''
Fly ArduPlane in SITL

AP_FLAKE8_CLEAN
'''

import copy
import math
import operator
import os
import signal
import time

from pymavlink import mavutil
from pymavlink import quaternion
from pymavlink.rotmat import Vector3

import vehicle_test_suite

from pysim import util
from pysim import vehicleinfo
from vehicle_test_suite import MAV_POS_TARGET_TYPE_MASK
from vehicle_test_suite import AutoTestTimeoutException
from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import OldpymavlinkException
from vehicle_test_suite import PreconditionFailedException
from vehicle_test_suite import Test
from vehicle_test_suite import WaitModeTimeout

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))
SITL_START_LOCATION = mavutil.location(-35.362938, 149.165085, 585, 354)
WIND = "0,180,0.2"  # speed,direction,variance

# String constants for duplicated literals
MSG_STARTING_TURN = "Starting turn %u"
MSG_STARTING_LEG = "Starting leg %u"
MSG_CIRCUIT_COMPLETE = "Circuit complete"
MSG_INITIAL_ALTITUDE = "Initial altitude %u\n"
MSG_FINAL_ALTITUDE = "Final altitude %u initial %u\n"
MSG_FAILED_MAINTAIN_ALTITUDE = "Failed to maintain altitude"
MSG_STARTING_ROLL = "Starting roll"
MSG_AUTO_DISARMED = "Auto disarmed"
MSG_MISSION_OK = "Mission OK"
MSG_ENTERING_GUIDED = "Entering guided and flying somewhere constant"
FILE_FLAPS = "flaps.txt"
MSG_TESTING_RECEIVER_ENABLED = "Testing receiver enabled"
MSG_TESTING_RECEIVER_PRESENT = "Testing receiver present"
MSG_TESTING_RECEIVER_HEALTH = "Testing receiver health"
MSG_GOT = "Got (%s)"
MSG_RECEIVER_NOT_ENABLED = "Receiver not enabled"
MSG_RECEIVER_NOT_PRESENT = "Receiver not present"
MSG_CHECKING_FENCE_NOT_PRESENT = "Checking fence is not present before being configured"
MSG_FENCE_ENABLED_BEFORE_CONFIG = "Fence enabled before being configured"
FILE_CMAC_FENCE = "CMAC-fence.txt"
MSG_CHECKING_FENCE_INITIALLY_OK = "Checking fence is initially OK"
MSG_DISCONNECTING_GCS = "Disconnecting GCS"
FILE_AP1 = "ap1.txt"
MSG_AIRSPEED_1_CALIBRATED = 'Airspeed 1 calibrated'
MSG_RUNNING_ACCELCAL = "Running accelcal"
MSG_EKF3_LANE_SWITCH = "EKF3 lane switch"
MSG_EXPECTED_LANE_SWITCH_1 = "Expected lane switch 1, got %s"
MSG_EXPECTED_LANE_SWITCH_0 = "Expected lane switch 0, got %s"
MSG_RETURN_TO_CRUISE_ALT = "Return to cruise alt"
MSG_WAITING_FOR_RTL = "Waiting for RTL"
MSG_MAV_FLIGHTMODE = "mav.flightmode=%s Want=%s Alt=%f"
MSG_DID_NOT_CHANGE_MODE = "Did not change mode"
MSG_GOT_MODE = "Got mode %s"
MSG_ENABLE_FENCE_INITIATE = "Enable fence and initiate fence action"
MSG_TEST_COMPLETE_DISABLE_FENCE = "Test complete, disable fence and come home"
FILE_CATAPULT = "catapult.txt"
MSG_DCM_ACTIVE = "DCM Active"
MSG_EKF3_ACTIVE = "EKF3 Active"
MSG_TERRAIN_REPORT_CURRENT_HEIGHT = "TERRAIN_REPORT.current_height"
MSG_DEST_ALT = "dest.alt=%.1f"
MSG_NOT_USING_EXPECTED_AIRSPEED = "Not using expected airspeed sensors %s"
MSG_SCRIPTED_ARMING_CHECKS = "Scripted Arming Checks Applet validation"
FILE_ARMING_CHECKS_LUA = "arming-checks.lua"
MSG_ARDUPILOT_READY = "ArduPilot Ready"
MSG_ARMING_CHECKS_LOADED = "Arming Checks .* loaded"
MSG_FOLL_OFS_XYZ_ZERO = "FOLL_OFS_[XYZ] = 0"
MSG_CLEAR_FOLL_OFS_XYZ = "clear: FOLL_OFS_[XYZ] = 0"
MSG_ARMCK_FAIL_STALL_MIN = "ArmCk: fail: stall < min"
MSG_CLEAR_STALL_MIN = "clear: stall < min"
MSG_WARN_FENCE_NOT_ENABLED = "warn: Fence not enabled"
FILE_PID_LUA = "pid.lua"
FILE_MAVLINK_ATTITUDE_LUA = "mavlink_attitude.lua"


class AutoTestPlane(vehicle_test_suite.TestSuite):
    @staticmethod
    def get_not_armable_mode_list():
        return []

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return ["FOLLOW"]

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return []

    @staticmethod
    def get_position_armable_modes_list():
        return ["GUIDED", "AUTO"]

    @staticmethod
    def get_normal_armable_modes_list():
        return ["MANUAL", "STABILIZE", "ACRO"]

    def log_name(self):
        return "ArduPlane"

    def default_speedup(self):
        return 100

    def test_filepath(self):
        return os.path.realpath(__file__)

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def defaults_filepath(self):
        return os.path.join(testdir, 'default_params/plane-jsbsim.parm')

    def set_current_test_name(self, name):
        self.current_test_name_directory = "ArduPlane_Tests/" + name + "/"

    def default_frame(self):
        return "plane-elevrev"

    def apply_defaultfile_parameters(self):
        # plane passes in a defaults_filepath in place of applying
        # parameters afterwards.
        pass

    def is_plane(self):
        return True

    def get_stick_arming_channel(self):
        return int(self.get_parameter("RCMAP_YAW"))

    def get_disarm_delay(self):
        return int(self.get_parameter("LAND_DISARMDELAY"))

    def set_autodisarm_delay(self, delay):
        self.set_parameter("LAND_DISARMDELAY", delay)

    def start_flying_mission(self, filename: str) -> None:
        self.progress(f"Flying mission {filename}")
        self.load_mission(filename)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

    def takeoff(self, alt=150, alt_max=None, relative=True, mode=None, timeout=None):
        """Takeoff to altitude."""

        if mode == "TAKEOFF":
            return self.takeoff_in_TAKEOFF(alt=alt, relative=relative, timeout=timeout)

        return self.takeoff_in_FBWA(alt=alt, alt_max=alt_max, relative=relative, timeout=timeout)

    def takeoff_in_TAKEOFF(self, alt=150, relative=True, mode=None, alt_epsilon=2, timeout=None):
        if relative is not True:
            raise ValueError("Only relative alt supported ATM")
        self.change_mode("TAKEOFF")
        self.context_push()
        self.set_parameter('TKOFF_ALT', alt)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_altitude(alt-alt_epsilon, alt+alt_epsilon, relative=True, timeout=timeout)
        self.context_pop()

    def takeoff_in_FBWA(self, alt=150, alt_max=None, relative=True, mode=None, timeout=30):
        if alt_max is None:
            alt_max = alt + 30

        self.change_mode("FBWA")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # some rudder to counteract the prop torque
        self.set_rc(4, 1700)

        # some up elevator to keep the tail down
        self.set_rc(2, 1200)

        # get it moving a bit first
        self.set_rc(3, 1300)
        self.wait_groundspeed(6, 100)

        # a bit faster again, straighten rudder
        self.set_rc_from_map({
            3: 1600,
            4: 1500,
        })
        self.wait_groundspeed(12, 100)

        # hit the gas harder now, and give it some more elevator
        self.set_rc_from_map({
            2: 1100,
            3: 2000,
        })

        # gain a bit of altitude
        self.wait_altitude(alt, alt_max, timeout=timeout, relative=relative)

        # level off
        self.set_rc(2, 1500)

        self.progress("TAKEOFF COMPLETE")

    def fly_left_circuit(self):
        """Fly a left circuit, 200m on a side."""
        self.change_mode('FBWA')
        self.set_rc(3, 2000)
        self.wait_level_flight()

        self.progress("Flying left circuit")
        # do 4 turns
        for i in range(0, 4):
            # hard left
            self.progress(MSG_STARTING_TURN % i)
            self.set_rc(1, 1000)
            self.wait_heading(270 - (90*i), accuracy=10)
            self.set_rc(1, 1500)
            self.progress(MSG_STARTING_LEG % i)
            self.wait_distance(100, accuracy=20)
        self.progress(MSG_CIRCUIT_COMPLETE)

    def fly_RTL(self):
        """Fly to home."""
        self.progress("Flying home in RTL")
        target_loc = self.home_position_as_mav_location()
        target_loc.alt += 100
        self.change_mode('RTL')
        self.wait_location(target_loc,
                           accuracy=120,
                           height_accuracy=20,
                           timeout=180)
        self.progress("RTL Complete")

    def NeedEKFToArm(self):
        """Ensure the EKF must be healthy for the vehicle to arm."""
        self.progress("Ensuring we need EKF to be healthy to arm")
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        self.context_collect("STATUSTEXT")
        tstart = self.get_sim_time()
        success = False
        for run_cmd in self.run_cmd, self.run_cmd_int:
            while not success:
                if self.get_sim_time_cached() - tstart > 60:
                    raise NotAchievedException("Did not get correct failure reason")
                run_cmd(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
                try:
                    self.wait_statustext(".*AHRS: not using configured AHRS type.*", timeout=1, check_context=True, regex=True)
                    success = True
                    continue
                except AutoTestTimeoutException:
                    pass

        self.set_parameter("SIM_GPS1_ENABLE", 1)
        self.wait_ready_to_arm()

    def fly_loiter_common(self, num_circles, mode_name):
        """Common loiter logic for LOITER and CIRCLE modes."""
        self.progress("Testing %s for %u turns" % (mode_name, num_circles))
        self.change_mode(mode_name)

        m = self.assert_receive_message('VFR_HUD')
        initial_alt = m.alt
        self.progress(MSG_INITIAL_ALTITUDE % initial_alt)

        while num_circles > 0:
            self.wait_heading(0, accuracy=10, timeout=60)
            self.wait_heading(180, accuracy=10, timeout=60)
            num_circles -= 1
            self.progress("%s %u circles left" % (mode_name, num_circles))

        m = self.assert_receive_message('VFR_HUD')
        final_alt = m.alt
        self.progress(MSG_FINAL_ALTITUDE % (final_alt, initial_alt))

        self.change_mode('FBWA')

        if abs(final_alt - initial_alt) > 20:
            raise NotAchievedException(MSG_FAILED_MAINTAIN_ALTITUDE)

        self.progress("Completed %s OK" % mode_name)

    def fly_LOITER(self, num_circles=4):
        """Loiter where we are."""
        self.fly_loiter_common(num_circles, 'LOITER')

    def fly_CIRCLE(self, num_circles=1):
        """Circle where we are."""
        self.fly_loiter_common(num_circles, 'CIRCLE')

    def wait_level_flight(self, accuracy=5, timeout=30):
        """Wait for level flight."""
        tstart = self.get_sim_time()
        self.progress("Waiting for level flight")
        self.set_rc(1, 1500)
        self.set_rc(2, 1500)
        self.set_rc(4, 1500)
        while self.get_sim_time_cached() < tstart + timeout:
            m = self.assert_receive_message('ATTITUDE')
            roll = math.degrees(m.roll)
            pitch = math.degrees(m.pitch)
            self.progress("Roll=%.1f Pitch=%.1f" % (roll, pitch))
            if math.fabs(roll) <= accuracy and math.fabs(pitch) <= accuracy:
                self.progress("Attained level flight")
                return
        raise NotAchievedException("Failed to attain level flight")

    def change_altitude(self, altitude, accuracy=30, relative=False):
        """Get to a given altitude."""
        if relative:
            altitude += self.home_position_as_mav_location().alt
        self.change_mode('FBWA')
        alt_error = self.mav.messages['VFR_HUD'].alt - altitude
        if alt_error > 0:
            self.set_rc(2, 2000)
        else:
            self.set_rc(2, 1000)
        self.wait_altitude(altitude-accuracy/2, altitude+accuracy/2)
        self.set_rc(2, 1500)
        self.progress("Reached target altitude at %u" %
                      self.mav.messages['VFR_HUD'].alt)
        return self.wait_level_flight()

    def axial_left_roll(self, count=1):
        """Fly a left axial roll."""
        # full throttle!
        self.set_rc(3, 2000)
        self.change_altitude(300, relative=True)

        # fly the roll in manual
        self.change_mode('MANUAL')

        while count > 0:
            self.progress(MSG_STARTING_ROLL)
            self.set_rc(1, 1000)
            try:
                self.wait_roll(-150, accuracy=90)
                self.wait_roll(150, accuracy=90)
                self.wait_roll(0, accuracy=90)
            except Exception as e:
                self.set_rc(1, 1500)
                raise e
            count -= 1

        # back to FBWA
        self.set_rc(1, 1500)
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def inside_loop(self, count=1):
        """Fly a inside loop."""
        # full throttle!
        self.set_rc(3, 2000)
        self.change_altitude(300, relative=True)
        # fly the loop in manual
        self.change_mode('MANUAL')

        while count > 0:
            self.progress("Starting loop")
            self.set_rc(2, 1000)
            self.wait_pitch(-60, accuracy=20)
            self.wait_pitch(0, accuracy=20)
            count -= 1

        # back to FBWA
        self.set_rc(2, 1500)
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def set_attitude_target_step(self, step):
        """Process a single attitude target step."""
        step_start = self.get_sim_time_cached()
        state_wait = "wait"
        state_hold = "hold"
        state = state_wait
        state_start = self.get_sim_time_cached()
        tolerance = 10
        
        while True:
            m = self.mav.recv_match(type='ATTITUDE',
                                    blocking=True,
                                    timeout=0.1)
            now = self.get_sim_time_cached()
            if now - step_start > 30:
                raise AutoTestTimeoutException("Maneuvers not completed")
            if m is None:
                continue

            angle_error = self.calculate_angle_error(m, step)

            if state == state_wait:
                # Reduced tolerance for initial trigger
                if angle_error < (tolerance * 0.25):
                    state = state_hold
                    state_start = now

                # Allow 10 seconds to reach attitude
                if (now - state_start) > 10:
                    raise NotAchievedException(step["name"] + ": Failed to get to set attitude")

            elif state == state_hold:
                # Give 2 seconds to stabilize
                if (now - state_start) > 2 and not (angle_error < tolerance):
                    raise NotAchievedException(step["name"] + ": Failed to hold set attitude")

                # Hold for 10 seconds
                if (now - state_start) > 12:
                    # move onto next step
                    self.progress("%s Done" % (step["name"]))
                    break

            self.progress("%s %s error: %f" % (step["name"], state, angle_error))

            self.send_attitude_target(step)

    def calculate_angle_error(self, m, step):
        """Calculate angle error for attitude target."""
        angle_error = 0
        if (step["type_mask"] & 0b00000001) or (step["type_mask"] == 0b10000000):
            angle_error += abs(math.degrees(m.roll) - step["roll"])

        if (step["type_mask"] & 0b00000010) or (step["type_mask"] == 0b10000000):
            angle_error += abs(math.degrees(m.pitch) - step["pitch"])

        if (step["type_mask"] & 0b00000100) or (step["type_mask"] == 0b10000000):
            # Strictly we should angle wrap, by plane doesn't support yaw correctly anyway so its not tested here
            angle_error += abs(math.degrees(m.yaw) - step["yaw"])
        
        return angle_error

    def send_attitude_target(self, step):
        """Send attitude target command."""
        time_boot_millis = 0  # FIXME
        target_system = 1  # FIXME
        target_component = 1  # FIXME
        type_mask = step["type_mask"] ^ 0xFF  # FIXME
        # attitude in radians:
        q = quaternion.Quaternion([math.radians(step["roll"]),
                                   math.radians(step["pitch"]),
                                   math.radians(step["yaw"])])
        self.mav.mav.set_attitude_target_send(time_boot_millis,
                                              target_system,
                                              target_component,
                                              type_mask,
                                              q,
                                              0,  # roll rate, not used in AP
                                              0,  # pitch rate, not used in AP
                                              0,  # yaw rate, not used in AP
                                              step["throttle"])

    def set_attitude_target(self, tolerance=10):
        """Test setting of attitude target in guided mode."""
        self.change_mode("GUIDED")

        steps = [{"name": "roll-over",         "roll": 60, "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000001},
                 {"name": "roll-back",         "roll": 0,  "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000001},
                 {"name": "pitch-up+throttle", "roll": 0,  "pitch": 20, "yaw": 0, "throttle": 1, "type_mask": 0b11000010},
                 {"name": "pitch-back",        "roll": 0,  "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000010}]

        try:
            for step in steps:
                self.set_attitude_target_step(step)
        except Exception as e:
            self.change_mode('FBWA')
            self.set_rc(3, 1700)
            raise e

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        self.wait_level_flight()

    def test_stabilize(self, count=1):
        """Fly stabilize mode."""
        # full throttle!
        self.set_rc(3, 2000)
        self.set_rc(2, 1300)
        self.change_altitude(300, relative=True)
        self.set_rc(2, 1500)

        self.change_mode('STABILIZE')

        while count > 0:
            self.progress(MSG_STARTING_ROLL)
            self.set_rc(1, 2000)
            self.wait_roll(-150, accuracy=90)
            self.wait_roll(150, accuracy=90)
            self.wait_roll(0, accuracy=90)
            count -= 1

        self.set_rc(1, 1500)
        self.wait_roll(0, accuracy=5)

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def test_acro(self, count=1):
        """Fly ACRO mode."""
        # full throttle!
        self.set_rc(3, 2000)
        self.set_rc(2, 1300)
        self.change_altitude(300, relative=True)
        self.set_rc(2, 1500)

        self.change_mode('ACRO')

        while count > 0:
            self.progress(MSG_STARTING_ROLL)
            self.set_rc(1, 1000)
            self.wait_roll(-150, accuracy=90)
            self.wait_roll(150, accuracy=90)
            self.wait_roll(0, accuracy=90)
            count -= 1
        self.set_rc(1, 1500)

        # back to FBWA
        self.change_mode('FBWA')

        self.wait_level_flight()

        self.change_mode('ACRO')

        count = 2
        while count > 0:
            self.progress("Starting loop")
            self.set_rc(2, 1000)
            self.wait_pitch(-60, accuracy=20)
            self.wait_pitch(0, accuracy=20)
            count -= 1

        self.set_rc(2, 1500)

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def fly_circuit_turn(self, i, rc_channel, heading_offset, direction_multiplier):
        """Fly a single turn in a circuit."""
        self.progress(MSG_STARTING_TURN % i)
        self.set_rc(rc_channel, 1800 if direction_multiplier > 0 else 1900)
        try:
            target_heading = (heading_offset + (90 * i * direction_multiplier)) % 360
            self.wait_heading(target_heading, accuracy=20, timeout=60)
        except Exception as e:
            self.set_rc(rc_channel, 1500)
            raise e
        self.set_rc(rc_channel, 1500)
        self.progress(MSG_STARTING_LEG % i)
        self.wait_distance(100, accuracy=20)

    def test_FBWB(self, mode='FBWB'):
        """Fly FBWB or CRUISE mode."""
        self.change_mode(mode)
        self.set_rc(3, 1700)
        self.set_rc(2, 1500)

        # lock in the altitude by asking for an altitude change then releasing
        self.set_rc(2, 1000)
        self.wait_distance(50, accuracy=20)
        self.set_rc(2, 1500)
        self.wait_distance(50, accuracy=20)

        m = self.assert_receive_message('VFR_HUD')
        initial_alt = m.alt
        self.progress(MSG_INITIAL_ALTITUDE % initial_alt)

        self.progress("Flying right circuit")
        # do 4 turns
        for i in range(0, 4):
            self.fly_circuit_turn(i, 1, 0, 1)
        self.progress(MSG_CIRCUIT_COMPLETE)

        self.progress("Flying rudder left circuit")
        # do 4 turns
        for i in range(0, 4):
            self.fly_circuit_turn(i, 4, 360, -1)
        self.progress(MSG_CIRCUIT_COMPLETE)

        m = self.assert_receive_message('VFR_HUD')
        final_alt = m.alt
        self.progress(MSG_FINAL_ALTITUDE % (final_alt, initial_alt))

        # back to FBWA
        self.change_mode('FBWA')

        if abs(final_alt - initial_alt) > 20:
            raise NotAchievedException(MSG_FAILED_MAINTAIN_ALTITUDE)

        return self.wait_level_flight()

    def fly_mission(self, filename, mission_timeout=60.0, strict=True, quadplane=False):
        """Fly a mission from a file."""
        self.progress("Flying mission %s" % filename)
        num_wp = self.load_mission(filename, strict=strict)-1
        self.fly_mission_waypoints(num_wp, mission_timeout=mission_timeout, quadplane=quadplane)

    def fly_mission_waypoints(self, num_wp, mission_timeout=60.0, quadplane=False,
                              dist_to_final_wp_threshold_m: float | None = None):
        self.set_current_waypoint(0, check_afterwards=False)
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.change_mode('AUTO')
        if dist_to_final_wp_threshold_m is None:
            dist_to_final_wp_threshold_m = 60.0
        self.wait_waypoint(1, num_wp, max_dist_to_final_wp_m=dist_to_final_wp_threshold_m, timeout=mission_timeout)
        self.wait_groundspeed(0, 0.5, timeout=mission_timeout)
        if quadplane:
            self.wait_statustext("Throttle disarmed", timeout=200, check_context=True)
        else:
            self.wait_statustext(MSG_AUTO_DISARMED, timeout=60, check_context=True)
        self.context_pop()
        self.progress(MSG_MISSION_OK)

    def DO_REPOSITION(self):
        '''Test mavlink DO_REPOSITION command'''
        self.progress("Takeoff")
        self.takeoff(alt=50)
        self.set_rc(3, 1500)
        self.progress(MSG_ENTERING_GUIDED)
        self.change_mode("GUIDED")
        loc = self.mav.location()
        self.location_offset_ne(loc, 500, 500)

        new_alt = 100
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(loc.lat * 1e7),
            p6=int(loc.lng * 1e7),
            p7=new_alt,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.wait_altitude(new_alt-10, new_alt, timeout=30, relative=True)

        self.install_terrain_handlers_context()

        self.location_offset_ne(loc, 500, 500)
        terrain_height_wanted = 150
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            0,
            0,
            0,
            int(loc.lat*1e7),
            int(loc.lng*1e7),
            terrain_height_wanted,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
        )

        # move to specific terrain-relative altitude and hold for <n> seconds
        tstart = self.get_sim_time_cached()
        achieve_start = None
        tr = None
        while True:
            if self.get_sim_time() - tstart > 120:
                raise NotAchievedException("Did not move to correct terrain alt")

            m = self.assert_receive_message('TERRAIN_REPORT', timeout=2)
            tr = m
            terrain_height_achieved = m.current_height
            self.progress("terrain_alt=%f want=%f" %
                          (terrain_height_achieved, terrain_height_wanted))
            if m is None:
                continue
            if abs(terrain_height_wanted - terrain_height_achieved) > 5:
                if achieve_start is not None:
                    self.progress("Achieve stop")
                    achieve_start = None
            elif achieve_start is None:
                self.progress("Achieve start")