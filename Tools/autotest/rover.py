'''
Drive Rover in SITL

AP_FLAKE8_CLEAN

'''

import copy
import math
import operator
import os
import pathlib
import sys
import time

from pymavlink import mavextra
from pymavlink import mavutil

import vehicle_test_suite

from pysim import util
from pysim import vehicleinfo
from vehicle_test_suite import AutoTestTimeoutException
from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import PreconditionFailedException

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))

SITL_START_LOCATION = mavutil.location(40.071374969556928,
                                       -105.22978898137808,
                                       1583.702759,
                                       246)

# Constants for duplicated literals
MSG_SAVE_WP = "Save WP"
MSG_MISSION_COMPLETE = "Mission Complete"
MSG_REACHED_DESTINATION = "Reached destination"
MSG_SENDING_THROTTLE = "Sending throttle of %u"
MSG_SENDING_OVERRIDE = "Sending override message %u"
MSG_GCS_FAILSAFE_CLEARED = "GCS Failsafe Cleared"
CMD_FENCE_LIST = "fence list\n"
CMD_RALLY_CLEAR = 'rally clear\n'
CMD_CLICK_1_1 = "click 1.0 1.0\n"
CMD_RALLY_ADD = "rally add\n"
CMD_CLICK_2_2 = "click 2.0 2.0\n"
QGC_WPL_HEADER = '''QGC WPL 110
0	0	3	5100	0.000000	0.000000	0.000000	0.000000	-5.678900	98.234100	87.000000	0
'''
MSG_UNEXPECTED_ITEM_COUNT = "Unexpected item count (%u)"
MSG_EXPECTED_LAT = "Expected lat=%d got=%d"
MSG_EXPECTED_LNG = "Expected lng=%d got=%d"
MSG_EXPECTED_ALT = "Expected alt=%f got=%f"
CMD_RALLY_REMOVE_1 = "rally remove 1\n"
MSG_GOT = "Got (%s)"
TCP_LOCALHOST_5763 = "tcp:localhost:5763"
CMD_WP_ADD = "wp add\n"
MSG_TARGET = "Target: (%s)"
MSG_POSITION = "Position: (%s)"
MSG_INCORRECT_TARGET_SYSTEM = "Incorrect target system in MISSION_REQUEST"
MSG_INCORRECT_TARGET_COMPONENT = "Incorrect target component in MISSION_REQUEST"
FENCE_BENDYRULER = "rover-path-bendyruler-fence.txt"
MSG_HELLO_WORLD = "hello, world"
MSG_ACHIEVED_TIME = "achieved_time: %0.1fs"
SERIAL5_AIS = "--serial5=sim:AIS"
ARDUROVER_BIN = 'build/sitl/bin/ardurover'
MSG_VEHICLE_BREACHING_POLYGON = 'Vehicle breaching Polygon fence'
MSG_BATTERY_UNHEALTHY = "Battery 1 unhealthy"


class AutoTestRover(vehicle_test_suite.TestSuite):
    @staticmethod
    def get_not_armable_mode_list():
        return ["RTL", "SMART_RTL"]

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return ["FOLLOW"]

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return []

    @staticmethod
    def get_position_armable_modes_list():
        return ["GUIDED", "LOITER", "STEERING", "AUTO"]

    @staticmethod
    def get_normal_armable_modes_list():
        return ["ACRO", "HOLD", "MANUAL"]

    def log_name(self):
        return "Rover"

    def test_filepath(self):
        return os.path.realpath(__file__)

    def set_current_test_name(self, name):
        self.current_test_name_directory = "ArduRover_Tests/" + name + "/"

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def default_frame(self):
        return "rover"

    def default_speedup(self):
        return 30

    def is_rover(self):
        return True

    def get_stick_arming_channel(self):
        return int(self.get_parameter("RCMAP_ROLL"))

    ##########################################################
    #   TESTS DRIVE
    ##########################################################
    # Drive a square in manual mode
    def DriveSquare(self, side=50):
        """Learn/Drive Square with Ch7 option"""

        self.progress("TEST SQUARE")
        self.set_parameters({
            "RC7_OPTION": 7,
            "RC9_OPTION": 58,
        })

        self.change_mode('MANUAL')

        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.clear_wp(9)

        # first aim north
        self.progress("\nTurn right towards north")
        self.reach_heading_manual(10)
        # save bottom left corner of box as home AND waypoint
        self.progress("Save HOME")
        self.save_wp()

        self.progress(MSG_SAVE_WP)
        self.save_wp()

        # pitch forward to fly north
        self.progress("\nGoing north %u meters" % side)
        self.reach_distance_manual(side)
        # save top left corner of square as waypoint
        self.progress(MSG_SAVE_WP)
        self.save_wp()

        # roll right to fly east
        self.progress("\nGoing east %u meters" % side)
        self.reach_heading_manual(100)
        self.reach_distance_manual(side)
        # save top right corner of square as waypoint
        self.progress(MSG_SAVE_WP)
        self.save_wp()

        # pitch back to fly south
        self.progress("\nGoing south %u meters" % side)
        self.reach_heading_manual(190)
        self.reach_distance_manual(side)
        # save bottom right corner of square as waypoint
        self.progress(MSG_SAVE_WP)
        self.save_wp()

        # roll left to fly west
        self.progress("\nGoing west %u meters" % side)
        self.reach_heading_manual(280)
        self.reach_distance_manual(side)
        # save bottom left corner of square (should be near home) as waypoint
        self.progress(MSG_SAVE_WP)
        self.save_wp()

        self.progress("Checking number of saved waypoints")
        mavproxy = self.start_mavproxy()
        num_wp = self.save_mission_to_file_using_mavproxy(
            mavproxy,
            os.path.join(testdir, "ch7_mission.txt"))
        self.stop_mavproxy(mavproxy)
        expected = 7 # home + 6 toggled in
        if num_wp != expected:
            raise NotAchievedException("Did not get %u waypoints; got %u" %
                                       (expected, num_wp))

        # TODO: actually drive the mission

        self.clear_wp(9)

        self.disarm_vehicle()

    def drive_left_circuit(self):
        """Drive a left circuit, 50m on a side."""
        self.change_mode('MANUAL')
        self.set_rc(3, 2000)

        self.progress("Driving left circuit")
        # do 4 turns
        for i in range(0, 4):
            # hard left
            self.progress("Starting turn %u" % i)
            self.set_rc(1, 1000)
            self.wait_heading(270 - (90*i), accuracy=10)
            self.set_rc(1, 1500)
            self.progress("Starting leg %u" % i)
            self.wait_distance(50, accuracy=7)
        self.set_rc(3, 1500)
        self.progress("Circuit complete")

    def ThrottleFailsafe(self):
        """Trigger throttle failsafes"""
        self.progress("Testing throttle failsafe")
        # set failsafe to Loiter_or_Hold
        self.set_parameters({
            "FS_THR_ENABLE": 1,
            "FS_ACTION": 6,
        })
        self.change_mode("MANUAL")
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.progress("Testing failsafe to loiter")
        self.set_parameter("SIM_RC_FAIL", 1)  # no-pulses failsafe
        self.wait_mode("LOITER", timeout=10)

        # restore RC and prepare to test hold fallback
        self.set_parameter("SIM_RC_FAIL", 0)
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        self.change_mode("MANUAL")

        self.progress("Testing failsafe to hold")
        self.set_parameter("SIM_RC_FAIL", 1)
        self.wait_mode("HOLD", timeout=10)
        self.disarm_vehicle()
        self.progress("Loiter or Hold as throttle failsafe OK")

    def PARAM_ERROR(self):
        '''test PARAM_ERROR mavlink message'''
        self.start_subtest("Non-existent parameter (get)")
        self.context_push()
        self.context_collect('PARAM_ERROR')
        self.install_messageprinter_handlers_context(['PARAM_ERROR'])
        self.send_get_parameter_direct("BOB")
        self.assert_received_message_field_values('PARAM_ERROR', {
            "target_system": 250,
            "target_component": 250,
            "param_id": 'BOB',
            "param_index": -1,
            "error": mavutil.mavlink.MAV_PARAM_ERROR_DOES_NOT_EXIST,
        }, check_context=True, very_verbose=True)
        self.context_pop()

        self.start_subtest("Non-existent parameter (get-by-id)")
        self.context_push()
        self.context_collect('PARAM_ERROR')
        self.install_messageprinter_handlers_context(['PARAM_ERROR'])
        non_existent_param_index = 32764  # hopefully, anyway....
        self.mav.mav.param_request_read_send(
            self.sysid_thismav(),
            1,
            bytes("", 'ascii'),
            non_existent_param_index
        )
        self.assert_received_message_field_values('PARAM_ERROR', {
            "target_system": 250,
            "target_component": 250,
            "param_id": '',
            "param_index": non_existent_param_index,
            "error": mavutil.mavlink.MAV_PARAM_ERROR_DOES_NOT_EXIST,
        }, check_context=True, very_verbose=True)
        self.context_pop()

        self.start_subtest("Non-existent parameter (set)")
        self.context_push()
        self.context_collect('PARAM_ERROR')
        self.send_set_parameter_direct("BOB", 1)
        self.assert_received_message_field_values('PARAM_ERROR', {
            "target_system": 250,
            "target_component": 250,
            "param_id": 'BOB',
            "param_index": -1,
            "error": mavutil.mavlink.MAV_PARAM_ERROR_DOES_NOT_EXIST,
        }, check_context=True, very_verbose=True)
        self.context_pop()

        self.start_subtest("Try to set a bad parameter value")
        self.context_push()
        self.context_collect('PARAM_ERROR')
        self.send_set_parameter_direct("SPRAY_ENABLE", float("nan"))
        self.assert_received_message_field_values('PARAM_ERROR', {
            "target_system": 250,
            "target_component": 250,
            "param_id": 'SPRAY_ENABLE',
            "param_index": -1,
            "error": mavutil.mavlink.MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE,
        }, check_context=True, very_verbose=True)
        self.context_pop()

    def _sprayer_test_boot_state(self, spinner_ch, pump_ch):
        """Helper: test boot-up state"""
        self.progress("test boot-up state - it's zero-output!")
        self.wait_servo_channel_value(spinner_ch, 0)
        self.wait_servo_channel_value(pump_ch, 0)

    def _sprayer_test_zero_speed(self, spinner_ch, pump_ch, spinner_ch_min, pump_ch_min, rc_ch):
        """Helper: test zero-speed state"""
        self.progress("Enable sprayer")
        self.set_rc(rc_ch, 2000)
        self.progress("Testing zero-speed state")
        self.wait_servo_channel_value(spinner_ch, spinner_ch_min)
        self.wait_servo_channel_value(pump_ch, pump_ch_min)

    def _sprayer_test_toggle(self, spinner_ch, pump_ch, spinner_ch_min, pump_ch_min, rc_ch):
        """Helper: test turning sprayer on/off"""
        self.progress("Testing turning it off")
        self.set_rc(rc_ch, 1000)
        self.wait_servo_channel_value(spinner_ch, spinner_ch_min)
        self.wait_servo_channel_value(pump_ch, pump_ch_min)

        self.progress("Testing turning it back on")
        self.set_rc(rc_ch, 2000)
        self.wait_servo_channel_value(spinner_ch, spinner_ch_min)
        self.wait_servo_channel_value(pump_ch, pump_ch_min)

    def _sprayer_test_speed_ramping(self, pump_ch, rc_ch):
        """Helper: test speed ramping"""
        self.progress("Testing speed-ramping")
        self.set_rc(3, 1700)  # start driving forward
        self.wait_servo_channel_value(pump_ch, 1695, timeout=60)

        self.progress("Turning it off again")
        self.set_rc(rc_ch, 1000)
        self.wait_servo_channel_value(pump_ch, pump_ch, timeout=10)

    def Sprayer(self):
        """Test sprayer functionality."""
        rc_ch = 5
        pump_ch = 5
        spinner_ch = 6
        pump_ch_min = 1050
        pump_ch_trim = 1520
        pump_ch_max = 1950
        spinner_ch_min = 975
        spinner_ch_trim = 1510
        spinner_ch_max = 1975

        self.set_parameters({
            "SPRAY_ENABLE": 1,

            "SERVO%u_FUNCTION" % pump_ch: 22,
            "SERVO%u_MIN" % pump_ch: pump_ch_min,
            "SERVO%u_TRIM" % pump_ch: pump_ch_trim,
            "SERVO%u_MAX" % pump_ch: pump_ch_max,

            "SERVO%u_FUNCTION" % spinner_ch: 23,
            "SERVO%u_MIN" % spinner_ch: spinner_ch_min,
            "SERVO%u_TRIM" % spinner_ch: spinner_ch_trim,
            "SERVO%u_MAX" % spinner_ch: spinner_ch_max,

            "SIM_SPR_ENABLE": 1,
            "SIM_SPR_PUMP": pump_ch,
            "SIM_SPR_SPIN": spinner_ch,

            "RC%u_OPTION" % rc_ch: 15,
            "LOG_DISARMED": 1,
        })

        self.reboot_sitl()

        self.wait_ready_to_arm()
        self.arm_vehicle()

        self._sprayer_test_boot_state(spinner_ch, pump_ch)
        self._sprayer_test_zero_speed(spinner_ch, pump_ch, spinner_ch_min, pump_ch_min, rc_ch)
        self._sprayer_test_toggle(spinner_ch, pump_ch, spinner_ch_min, pump_ch_min, rc_ch)

        self.progress("Testing speed-ramping")
        self.set_rc(3, 1700) # start driving forward

        # this is somewhat empirical...
        self.wait_servo_channel_value(pump_ch, 1695, timeout=60)

        self.progress("Turning it off again")
        self.set_rc(rc_ch, 1000)
        self.wait_servo_channel_value(spinner_ch, spinner_ch_min)
        self.wait_servo_channel_value(pump_ch, pump_ch_min)

        self.start_subtest("Sprayer Mission")
        self.load_mission("sprayer-mission.txt")
        self.change_mode("AUTO")
#            self.send_debug_trap()
        self.progress("Waiting for sprayer to start")
        self.wait_servo_channel_value(pump_ch, 1250, timeout=60, comparator=operator.gt)
        self.progress("Waiting for sprayer to stop")
        self.wait_servo_channel_value(pump_ch, pump_ch_min, timeout=120)

        self.start_subtest("Checking mavlink commands")
        self.change_mode("MANUAL")
        self.progress("Starting Sprayer")
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SPRAYER, p1=1)

        self.progress("Testing speed-ramping")
        self.set_rc(3, 1700) # start driving forward
        self.wait_servo_channel_value(pump_ch, 1690, timeout=60, comparator=operator.gt)
        self.start_subtest("Stopping Sprayer")
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SPRAYER, p1=0)
        self.wait_servo_channel_value(pump_ch, pump_ch_min)
        self.set_rc(3, 1000) # stop driving forward

        self.progress("Sprayer OK")
        self.disarm_vehicle()

    def DriveMaxRCIN(self, timeout=30):
        """Drive rover at max RC inputs"""
        self.progress("Testing max RC inputs")
        self.change_mode("MANUAL")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.set_rc(3, 2000)
        self.set_rc(1, 1000)

        tstart = self.get_sim_time()
        while self.get_sim_time_cached() - tstart < timeout:
            m = self.assert_receive_message('VFR_HUD')
            self.progress("Current speed: %f" % m.groundspeed)

        self.disarm_vehicle()

    #################################################
    # AUTOTEST ALL
    #################################################
    def drive_mission(self, filename, strict=True, ignore_MANUAL_mode_change=False):
        """Drive a mission from a file."""
        self.progress("Driving mission %s" % filename)
        wp_count = self.load_mission(filename, strict=strict)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_waypoint(1, wp_count-1, max_dist_to_final_wp_m=5, ignore_MANUAL_mode_change=ignore_MANUAL_mode_change)
        self.wait_statustext(MSG_MISSION_COMPLETE, timeout=600)
        self.disarm_vehicle()
        self.progress("Mission OK")

    def DriveMission(self):
        '''Drive Mission rover1.txt'''
        self.drive_mission("rover1.txt", strict=False)

    def GripperMission(self):
        '''Test Gripper Mission Items'''
        self.load_mission("rover-gripper-mission.txt")
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.context_collect('STATUSTEXT')
        self.wait_statustext("Gripper Grabbed", timeout=60, check_context=True)
        self.wait_statustext("Gripper Released", timeout=60, check_context=True)
        self.wait_statustext(MSG_MISSION_COMPLETE, timeout=60, check_context=True)
        self.disarm_vehicle()

    def _MAV_CMD_DO_SEND_BANNER(self, run_cmd):
        '''Get Banner'''
        self.context_push()
        self.context_collect('STATUSTEXT')
        run_cmd(mavutil.mavlink.MAV_CMD_DO_SEND_BANNER)
        self.wait_statustext("ArduRover", timeout=1, check_context=True)
        self.context_pop()

    def MAV_CMD_DO_SEND_BANNER(self):
        '''test MAV_CMD_DO_SEND_BANNER'''
        self._MAV_CMD_DO_SEND_BANNER(self.run_cmd)
        self._MAV_CMD_DO_SEND_BANNER(self.run_cmd_int)

    def drive_brake_get_stopping_distance(self, speed):
        '''measure our stopping distance'''

        self.context_push()

        # controller tends not to meet cruise speed (max of ~14 when 15
        # set), thus *1.2
        # at time of writing, the vehicle is only capable of 10m/s/s accel
        self.set_parameters({
            'CRUISE_SPEED': speed*1.2,
            'ATC_ACCEL_MAX': 15,
        })
        self.change_mode("STEERING")
        self.set_rc(3, 2000)
        self.wait_groundspeed(15, 100)
        initial = self.mav.location()
        initial_time = time.time()
        while time.time() - initial_time < 2:
            # wait for a position update from the autopilot
            start = self.mav.location()
            if start != initial:
                break
        self.set_rc(3, 1500)
        self.wait_groundspeed(0, 0.2)  # why do we not stop?!
        initial = self.mav.location()
        initial_time = time.time()
        while time.time() - initial_time < 2:
            # wait for a position update from the autopilot
            stop = self.mav.location()
            if stop != initial:
                break
        delta = self.get_distance(start, stop)

        self.context_pop()

        return delta

    def DriveBrake(self):
        '''Test braking'''
        self.set_parameters({
            'CRUISE_SPEED': 15,
            'ATC_BRAKE': 0,
        })

        self.arm_vehicle()

        distance_without_brakes = self.drive_brake_get_stopping_distance(15)

        # brakes on:
        self.set_parameter('ATC_BRAKE', 1)
        distance_with_brakes = self.drive_brake_get_stopping_distance(15)

        delta = distance_without_brakes - distance_with_brakes

        self.disarm_vehicle()

        if delta < distance_without_brakes * 0.05:  # 5% isn't asking for much
            raise NotAchievedException("""
Brakes have negligible effect (with=%0.2fm without=%0.2fm delta=%0.2fm)
""" %
                                       (distance_with_brakes,
                                        distance_without_brakes,
                                        delta))

        self.progress(
            "Brakes work (with=%0.2fm without=%0.2fm delta=%0.2fm)" %
            (distance_with_brakes, distance_without_brakes, delta))

    def drive_rtl_mission_max_distance_from_home(self):
        '''maximum distance allowed from home at end'''
        return 6.5

    def DriveRTL(self, timeout=120):
        '''Drive an RTL Mission'''
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.load_mission("rtl.txt")
        self.change_mode("AUTO")

        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > timeout:
                raise AutoTestTimeoutException("Didn't see wp 3")
            m = self.assert_receive_message('MISSION_CURRENT')
            self.progress("MISSION_CURRENT: %s" % str(m))
            if m.seq == 3:
                break

        self.drain_mav()

        m = self.assert_receive_message('NAV_CONTROLLER_OUTPUT')

        wp_dist_min = 5
        if m.wp_dist < wp_dist_min:
            raise PreconditionFailedException(
                "Did not start at least %f metres from destination (is=%f)" %
                (wp_dist_min, m.wp_dist))

        self.progress("NAV_CONTROLLER_OUTPUT.wp_dist looks good (%u >= %u)" %
                      (m.wp_dist, wp_dist_min,))

        # wait for mission to complete
        self.wait_statustext(MSG_MISSION_COMPLETE, timeout=70)

        # the EKF doesn't pull us down to 0 speed:
        self.wait_groundspeed(0, 0.5, timeout=600)

        # current Rover blows straight past the home position and ends
        # up ~6m past the home point.
        home_distance = self.distance_to_home()
        home_distance_min = 5.5
        home_distance_max = self.drive_rtl_mission_max_distance_from_home()
        if home_distance > home_distance_max:
            raise NotAchievedException(
                "Did not stop near home (%f metres distant (%f > want > %f))" %
                (home_distance, home_distance_min, home_distance_max))
        self.disarm_vehicle()
        self.progress("RTL Mission OK (%fm)" % home_distance)

    def RTL_SPEED(self, timeout=120):
        '''Test RTL_SPEED is honoured'''

        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 300, 0, 0),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000, 0, 0),
        ])

        self.set_current_waypoint(0, check_afterwards=False)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.wait_current_waypoint(2, timeout=120)
        for speed in 1, 5.5, 1.5, 7.5:
            self.set_parameter("RTL_SPEED", speed)
            self.change_mode('RTL')
            self.wait_groundspeed(speed-0.1, speed+0.1, minimum_duration=10)
            self.change_mode('HOLD')
        self.do_RTL()
        self.disarm_vehicle()

    def _ac_avoidance_setup(self):
        """Helper: setup AC avoidance"""
        self.load_fence("rover-fence-ac-avoid.txt")
        self.set_parameters({
            "FENCE_ENABLE": 0,
            "PRX1_TYPE": 10,
            "RC10_OPTION": 40, # proximity-enable
        })
        self.reboot_sitl()

    def _ac_avoidance_test_breach(self):
        """Helper: test breaching fence"""
        self.set_rc(10, 1000)
        self.change_mode("ACRO")
        self.set_rc(3, 1550)
        self.wait_distance_to_home(25, 100000, timeout=60)
        self.change_mode("RTL")
        self.wait_statustext(MSG_REACHED_DESTINATION, timeout=60)

    def _ac_avoidance_test_avoid(self):
        """Helper: test avoidance"""
        self.set_rc(10, 2000)
        self.change_mode("ACRO")
        self.wait_groundspeed(0, 0.7, timeout=60)
        self.wait_groundspeed(0, 0.2, timeout=120)

    def AC_Avoidance(self):
        '''Test AC Avoidance switch'''
        self._ac_avoidance_setup()
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self._ac_avoidance_test_breach()
        self._ac_avoidance_test_avoid()
        self.disarm_vehicle()