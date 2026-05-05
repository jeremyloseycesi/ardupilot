'''
Dive ArduSub in SITL

Depth of water is 50m, the ground is flat
Parameters are in-code defaults plus default_params/sub.parm

AP_FLAKE8_CLEAN
'''

import os

from math import degrees

from pymavlink import mavextra
from pymavlink import mavutil

import vehicle_test_suite

from vehicle_test_suite import NotAchievedException

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))

SITL_START_LOCATION = mavutil.location(33.810313, -118.393867, 0, 185)


class Joystick():
    Pitch = 1
    Roll = 2
    Throttle = 3
    Yaw = 4
    Forward = 5
    Lateral = 6


# Values for EK3_MAG_CAL
class MagCal():
    WHEN_FLYING = 0
    WHEN_MANOEUVRING = 1
    NEVER = 2
    AFTER_FIRST_CLIMB = 3
    ALWAYS = 4


# Values for XKFS.MAG_FUSION
class MagFuseSel():
    NOT_FUSING = 0
    FUSE_YAW = 1
    FUSE_MAG = 2


class AutoTestSub(vehicle_test_suite.TestSuite):
    @staticmethod
    def get_not_armable_mode_list():
        return []

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return []

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return ["AUTO", "GUIDED", "CIRCLE", "POSHOLD"]

    @staticmethod
    def get_position_armable_modes_list():
        return []

    @staticmethod
    def get_normal_armable_modes_list():
        return ["ACRO", "ALT_HOLD", "MANUAL", "STABILIZE", "SURFACE"]

    def log_name(self):
        return "ArduSub"

    def default_speedup(self):
        '''Sub seems to be race-free'''
        return 100

    def test_filepath(self):
        return os.path.realpath(__file__)

    def set_current_test_name(self, name):
        self.current_test_name_directory = "ArduSub_Tests/" + name + "/"

    def default_mode(self):
        return 'MANUAL'

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def default_frame(self):
        return 'vectored'

    def WaterDepth(self):
        """Check WATER_DEPTH MAVLink message support for ArduSub"""

        self.context_push()

        # Setup rangefinders
        self.customise_SITL_commandline([
            "--serial7=sim:nmea", # NMEA Rangefinder
        ])

        self.set_parameters({
            "RNGFND1_TYPE" : 17,     # NMEA must attach uart to SITL
            "RNGFND1_ORIENT" : 25,   # Set to downward facing
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 30.00,
            "SERIAL7_PROTOCOL" : 9,  # Rangefinder on serial7
            "SERIAL7_BAUD" : 9600,   # Rangefinder specific baudrate
        })

        self.reboot_sitl()
        self.set_rc_default()
        self.wait_ready_to_arm()

        self.set_message_rate_hz('WATER_DEPTH', 2)

        self.progress("Arming vehicle for WATER_DEPTH test")
        self.arm_vehicle()

        # wait for at least one WATER_DEPTH message
        self.progress("Waiting for WATER_DEPTH message")
        self.assert_receive_message('WATER_DEPTH', timeout=20)

        # assert the message rate is correct
        self.progress("Checking WATER_DEPTH message rate")
        self.assert_message_rate_hz('WATER_DEPTH', 2)

        self.disarm_vehicle()
        self.context_pop()

    def is_sub(self):
        return True

    def watch_altitude_maintained(self, delta=0.3, timeout=5.0):
        """Watch and wait for the actual altitude to be maintained

        Keyword Arguments:
            delta {float} -- Maximum altitude range to be allowed from actual point (default: {0.5})
            timeout {float} -- Timeout time in simulation seconds (default: {5.0})

        Raises:
            NotAchievedException: Exception when altitude fails to hold inside the time and
                altitude range
        """
        tstart = self.get_sim_time_cached()
        previous_altitude = self.assert_receive_message('VFR_HUD').alt
        self.progress('Altitude to be watched: %f' % (previous_altitude))
        while True:
            m = self.assert_receive_message('VFR_HUD')
            if self.get_sim_time_cached() - tstart > timeout:
                self.progress('Altitude hold done: %f' % (previous_altitude))
                return
            if abs(m.alt - previous_altitude) > delta:
                raise NotAchievedException(
                    "Altitude not maintained: want %.2f (+/- %.2f) got=%.2f" %
                    (previous_altitude, delta, m.alt))

    def dive(self, alt, mode='MANUAL', timeout=120):
        """Dive to a target altitude."""
        self.progress("DIVE")
        self.change_mode(mode)
        if not self.armed():
            self.wait_ready_to_arm()
            self.arm_vehicle()
        pwm = 1300 if self.get_altitude(relative=True) > alt else 1700
        self.set_rc(Joystick.Throttle, pwm)
        self.wait_altitude(altitude_min=alt - 1, altitude_max=alt, relative=False, timeout=timeout)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(1)
        self.progress("DIVE COMPLETE")

    def _test_altitude_hold_dive(self, target_alt):
        """Helper to test diving to a specific altitude and maintaining it"""
        self.set_rc(Joystick.Throttle, 1000)
        self.wait_altitude(altitude_min=target_alt, altitude_max=target_alt + 1)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(1)
        self.watch_altitude_maintained()

    def _test_altitude_hold_climb(self, target_alt):
        """Helper to test climbing to a specific altitude and maintaining it"""
        self.set_rc(Joystick.Throttle, 1900)
        self.wait_altitude(altitude_min=target_alt, altitude_max=target_alt + 1)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(1)
        self.watch_altitude_maintained()

    def _test_altitude_hold_buoyancy(self):
        """Helper to test altitude hold with buoyancy changes"""
        self.set_parameter("SIM_BUOYANCY", 10)
        self.watch_altitude_maintained()
        self.set_parameter("SIM_BUOYANCY", -10)
        self.watch_altitude_maintained()

        # Make sure that the ROV will dive with a small input down even if there is a 10N buoyancy force upwards
        self.set_parameter("SIM_BUOYANCY", 10)
        self.set_rc(Joystick.Throttle, 1350)
        self.wait_altitude(altitude_min=-6, altitude_max=-5.5)

        self.set_rc(Joystick.Throttle, 1500)
        self.watch_altitude_maintained()

    def AltitudeHold(self):
        """Test ALT_HOLD mode"""
        self.dive(-5, mode='ALT_HOLD')
        self.watch_altitude_maintained()

        self._test_altitude_hold_dive(-20)
        self._test_altitude_hold_climb(-14)
        self._test_altitude_hold_climb(-5)
        self._test_altitude_hold_buoyancy()

        self.disarm_vehicle()

    def RngfndQuality(self):
        """Check lua Range Finder quality information flow"""
        self.context_collect('STATUSTEXT')

        self.set_parameters({
            "SCR_ENABLE": 1,
            "RNGFND1_TYPE": 36,
            "RNGFND1_ORIENT": 25,
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 50.00,
        })

        self.install_example_script_context("rangefinder_quality_test.lua")

        # These string must match those sent by the lua test script.
        complete_str = "#complete#"
        failure_str = "!!failure!!"

        self.reboot_sitl()

        self.wait_statustext(complete_str, timeout=20, check_context=True)
        found_failure = self.statustext_in_collections(failure_str)

        if found_failure is not None:
            raise NotAchievedException("RngfndQuality test failed: " + found_failure.text)

    def _check_rangefinder_distance(self, previous_distance, delta):
        """Check if rangefinder distance is maintained within delta"""
        m = self.assert_receive_message('RANGEFINDER')
        if abs(m.distance - previous_distance) > delta:
            raise NotAchievedException(
                "Distance not maintained: want %.2f (+/- %.2f) got=%.2f" %
                (previous_distance, delta, m.distance))

    def _check_distance_sensor(self, previous_distance_ds, delta):
        """Check if distance sensor reading is maintained within delta"""
        m = self.assert_receive_message('DISTANCE_SENSOR')
        if abs(m.current_distance*0.01 - previous_distance_ds) > delta:
            raise NotAchievedException(
                "Distance not maintained: want %.2f (+/- %.2f) got=%.2f" %
                (previous_distance_ds, delta, m.distance))

    def watch_distance_maintained(self, delta=0.3, timeout=5.0):
        """Watch and wait for the rangefinder reading to be maintained"""
        tstart = self.get_sim_time_cached()
        self.context_push()
        self.context_set_message_rate_hz('RANGEFINDER', self.sitl_streamrate())
        previous_distance = self.assert_receive_message('RANGEFINDER').distance
        previous_distance_ds = self.assert_receive_message('DISTANCE_SENSOR').current_distance * 0.01  # cm -> m
        self.progress('Distance to be watched: %.2f' % previous_distance)
        while True:
            if self.get_sim_time_cached() - tstart > timeout:
                self.progress('Distance hold done: %f' % previous_distance)
                self.context_pop()
                return
            self._check_rangefinder_distance(previous_distance, delta)
            self._check_distance_sensor(previous_distance_ds, delta)

    def GCSFailsafe(self):
        '''Test GCSFailsafe'''
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
        self.context_push()
        self.setGCSfailsafe(4)
        self.set_heartbeat_rate(0)
        self.wait_mode("SURFACE")
        self.set_heartbeat_rate(self.speedup)
        self.wait_statustext("GCS Failsafe Cleared", timeout=60)
        self.progress("GSC Failsafe OK")
        self.disarm_vehicle()
        self.context_pop()

    # Tests actions and logic behind the radio failsafe
    def ThrottleFailsafe(self):
        '''Test RC and RC Failsafe'''
        # disable GCS and enable RC
        self.context_push()
        self.set_parameter('FS_GCS_ENABLE', 0)
        self.set_parameter('RC_PROTOCOLS', 1)
        self.set_heartbeat_rate(0)
        # Trigger an RC failure with the failsafe disabled. Verify no action taken.
        self.start_subtest("Radio failsafe disabled test: FS_THR_ENABLE=0 should take no failsafe action")
        self.set_parameter('FS_THR_ENABLE', 0)
        self.set_parameter("SIM_RC_FAIL", 1)
        self.wait_ready_to_arm()
        # Switch RC failsafe action to SURFACE, should take action since we are in RC failsafe
        self.set_parameter('FS_THR_ENABLE', 2)
        self.wait_mode("SURFACE")
        self.context_pop()
        self.progress("Completed Radio failsafe disabled test")

    def Surftrak(self):
        """Test SURFTRAK mode"""

        self.assert_parameter_value('RNGFND1_MAX', 30)

        # Something closer to Bar30 noise
        self.context_push()
        self.set_parameter("SIM_BARO_RND", 0.01)

        # Dive to -5m, outside of rangefinder range, will act like ALT_HOLD
        self.dive(-5, timeout=60)
        self.context_collect('STATUSTEXT')
        self.change_mode(21)
        self.wait_statustext('waiting for a rangefinder reading', check_context=True)
        self.context_clear_collection('STATUSTEXT')
        self.watch_altitude_maintained()

        # Move into range, should set a rangefinder target and maintain it
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-26, altitude_max=-25, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(4)
        self.wait_statustext('rangefinder target is', check_context=True)
        self.context_clear_collection('STATUSTEXT')
        self.watch_distance_maintained()

        # Move a few meters, should apply a delta and maintain the new rangefinder target
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-31, altitude_max=-30, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(4)
        self.wait_statustext('rangefinder target is', check_context=True)
        self.watch_distance_maintained()

        # Disarm, allowing the vehicle to drift up
        self.disarm_vehicle()
        self.delay_sim_time(5)

        # Re-arm. The vehicle should get a new rangefinder target and maintain distance
        self.arm_vehicle()
        self.watch_distance_maintained()

        self.disarm_vehicle()
        self.context_pop()

    def prepare_synthetic_seafloor_test(self, sea_floor_depth, rf_target):
        self.set_parameters({
            "SCR_ENABLE": 1,
            "RNGFND1_TYPE": 36,
            "RNGFND1_ORIENT": 25,
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 30.00,
            "SCR_USER1": 2,                 # Configuration bundle
            "SCR_USER2": sea_floor_depth,   # Depth in meters
            "SCR_USER3": 101,               # Output log records
            "SCR_USER4": rf_target,         # Rangefinder target in meters
        })

        self.install_example_script_context("sub_test_synthetic_seafloor.lua")

        # Reboot to enable scripting.
        self.reboot_sitl()
        self.set_rc_default()
        self.wait_ready_to_arm()

    def _get_true_distance_from_statustext(self):
        """Return the True distance from the simulated range finder"""
        m_true = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=3.0)
        if m_true is None:
            return m_true
        idx_tr = m_true.text.find('#TR#')
        if idx_tr < 0:
            return None
        return float(m_true.text[(idx_tr+4):(idx_tr+12)])

    def _check_mission_complete(self, final_waypoint):
        """Check if mission has reached final waypoint"""
        if self.mav.waypoint_current() >= final_waypoint:
            return True
        return False

    def watch_true_distance_maintained(self, match_distance, delta=0.3, timeout=5.0, final_waypoint=0):
        """Watch and wait for the rangefinder reading to be maintained"""

        tstart = self.get_sim_time_cached()
        self.progress('Distance to be watched: %.2f (+/- %.2f)' % (match_distance, delta))
        max_delta = 0.0

        while True:
            timed_out = self.get_sim_time_cached() - tstart > timeout
            # If final_waypoint>0 then timeout is failure, otherwise success
            if timed_out and final_waypoint > 0:
                raise NotAchievedException(
                    "Mission not complete: want waypoint %i, only made it to waypoint %i" %
                    (final_waypoint, self.mav.waypoint_current()))
            if timed_out:
                self.progress('Distance hold done. Max delta:%.2fm' % max_delta)
                return

            true_distance = self._get_true_distance_from_statustext()
            if true_distance is None:
                continue
            match_delta = abs(true_distance - match_distance)
            if match_delta > max_delta:
                max_delta = match_delta
            if match_delta > delta:
                raise NotAchievedException(
                    "Distance not maintained: want %.2f (+/- %.2f) got=%.2f (%.2f)" %
                    (match_distance, delta, true_distance, match_delta))
            if final_waypoint > 0:
                if self._check_mission_complete(final_waypoint):
                    self.progress('Distance hold during mission done. Max delta:%.2fm' % max_delta)
                    return

    def _surftrak_move_direction(self, heading, duration, match_distance, validation_delta):
        """Helper to move in a direction and validate distance maintained"""
        self.reach_heading_manual(heading)
        self.set_rc(Joystick.Forward, 1650)
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=duration)
        self.set_rc(Joystick.Forward, 1500)

    def SimTerrainSurftrak(self):
        """Move at a constant height above synthetic sea floor"""

        sea_floor_depth = 50    # Depth of sea floor at location of test
        match_distance = 15     # Desired sub distance from sea floor
        start_altitude = -sea_floor_depth+match_distance
        end_altitude = start_altitude - 10
        validation_delta = 1.5  # Largest allowed distance between sub height and desired height

        self.context_push()
        self.prepare_synthetic_seafloor_test(sea_floor_depth, match_distance)

        # Dive to match_distance off the bottom in preparation for the mission
        self.dive(start_altitude)

        # Turn on surftrak and move around
        self.change_mode(21)

        # Go south over the ridge.
        self._surftrak_move_direction(180, 60, match_distance, validation_delta)

        # Shift west a bit
        self._surftrak_move_direction(270, 5, match_distance, validation_delta)

        # Go south over the plateau
        self.reach_heading_manual(180)
        self.set_rc(Joystick.Forward, 1650)
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=60)

        # The mission ends at end_altitude. Do a check to ensure that the sub is at this altitude
        self.wait_altitude(altitude_min=end_altitude-validation_delta/2, altitude_max=end_altitude+validation_delta/2,
                           relative=False, timeout=1)

        self.set_rc(Joystick.Forward, 1500)

        self.disarm_vehicle()
        self.context_pop()
        self.reboot_sitl()  # e.g. revert rangefinder configuration

    def SimTerrainMission(self):
        """Mission at a constant height above synthetic sea floor"""

        sea_floor_depth = 50    # Depth of sea floor at location of test
        match_distance = 15     # Desired sub distance from sea floor
        start_altitude = -sea_floor_depth+match_distance
        end_altitude = start_altitude - 10
        validation_delta = 1.5  # Largest allowed distance between sub height and desired height

        self.context_push()
        self.prepare_synthetic_seafloor_test(sea_floor_depth, match_distance)

        # The synthetic seafloor has an east-west ridge south of the sub.
        # The mission contained in terrain_mission.txt instructs the sub
        # to remain at 15m above the seafloor and travel south over the
        # ridge. Then the sub moves west and travels north over the ridge.
        filename = "terrain_mission.txt"
        self.load_mission(filename)

        # Dive to match_distance off the bottom in preparation for the mission
        self.dive(start_altitude)
        self.change_mode('AUTO')
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=500.0, final_waypoint=4)

        # The mission ends at end_altitude. Do a check to ensure that the sub is at this altitude.
        self.wait_altitude(altitude_min=end_altitude-validation_delta/2, altitude_max=end_altitude+validation_delta/2,
                           relative=False, timeout=1)

        self.disarm_vehicle()
        self.context_pop()
        self.reboot_sitl()  # e.g. revert rangefinder configuration

    def _test_mode_change_sequence(self):
        """Helper to test a sequence of mode changes"""
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2)
        self.change_mode('POSHOLD')
        self.delay_sim_time(2)
        self.change_mode('STABILIZE')
        self.delay_sim_time(2)
        self.change_mode(21)
        self.delay_sim_time(2)
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2)
        self.change_mode('STABILIZE')
        self.delay_sim_time(2)
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2)
        self.change_mode(21)
        self.delay_sim_time(2)

    def ModeChanges(self, delta=0.2):
        """Check if alternating between ALTHOLD, STABILIZE, POSHOLD and SURFTRAK (mode 21) affects altitude"""
        self.wait_ready_to_arm()
        self.arm_vehicle()
        # zero buoyancy and no baro noise
        self.set_parameter("SIM_BUOYANCY", 0)
        self.set_parameter("SIM_BARO_RND", 0)
        # dive a bit to make sure we are not surfaced
        self.change_mode('STABILIZE')
        self.set_rc(Joystick.Throttle, 1350)
        self.delay_sim_time(10)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(3)
        # start the test itself, go through some modes and check if anything changes
        previous_altitude = self.assert_receive_message('VFR_HUD').alt
        self._test_mode_change_sequence()
        self.change_mode('MANUAL')
        self.disarm_vehicle()
        final_altitude = self.assert_receive_message('VFR_HUD').alt
        if abs(previous_altitude - final_altitude) > delta:
            raise NotAchievedException(
                "Changing modes affected depth with no throttle input!, started at {}, ended at {}"
                .format(previous_altitude, final_altitude)
            )

    def _test_poshold_perfect_conditions(self, start_pos):
        """Test position hold in perfect conditions"""
        self.progress("Testing position hold in perfect conditions")
        self.delay_sim_time(10)
        distance_m = self.get_distance(start_pos, self.mav.location())
        if distance_m > 1:
            raise NotAchievedException("Position Hold was unable to keep position in calm waters within 1 meter after 10 seconds, drifted {} meters".format(distance_m))  # noqa

    def _test_poshold_with_current(self, start_pos):
        """Test position hold in current"""
        self.progress("Testing position hold in current")
        self.set_parameter("SIM_WIND_SPD", 1)
        self.set_parameter("SIM_WIND_T", 1)
        self.delay_sim_time(10)
        distance_m = self.get_distance(start_pos, self.mav.location())
        if distance_m > 1:
            raise NotAchievedException("Position Hold was unable to keep position in 1m/s current within 1 meter after 10 seconds, drifted {} meters".format(distance_m))  # noqa

    def _test_poshold_move_forward(self, start_pos):
        """Test moving forward in position hold in current"""
        self.progress("Testing moving forward in position hold in 1m/s current")
        self.set_rc(Joystick.Forward, 1600)
        self.delay_sim_time(10)
        distance_m = self.get_distance(start_pos, self.mav.location())
        bearing = self.get_bearing(start_pos, self.mav.location())
        if distance_m < 2 or (bearing > 30 and bearing < 330):
            raise NotAchievedException("Position Hold was unable to move north 2 meters, moved {} at {} degrees instead".format(distance_m, bearing))  # noqa

    def PositionHold(self):
        """Test POSHOLD mode"""
        self.wait_ready_to_arm()
        self.arm_vehicle()
        # point North
        self.reach_heading_manual(0)
        self.change_mode('POSHOLD')

        # dive a little
        self.set_rc(Joystick.Throttle, 1300)
        self.delay_sim_time(3)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(2)

        # Save starting point
        self.assert_receive_message('GLOBAL_POSITION_INT', timeout=5)
        start_pos = self.mav.location()
        
        # Hold in perfect conditions
        self._test_poshold_perfect_conditions(start_pos)

        # Hold in 1 m/s current
        self._test_poshold_with_current(start_pos)

        # Move forward slowly in 1 m/s current
        start_pos = self.mav.location()
        self._test_poshold_move_forward(start_pos)
        
        self.disarm_vehicle()

    def MotorThrustHoverParameterIgnore(self):
        """Test if we are ignoring MOT_THST_HOVER parameter"""

        # Test default parameter value
        mot_thst_hover_value = self.get_parameter("MOT_THST_HOVER")
        if mot_thst_hover_value != 0.5:
            raise NotAchievedException("Unexpected default MOT_THST_HOVER parameter value {}".format(mot_thst_hover_value))

        # Test if parameter is being ignored
        for value in [0.25, 0.75]:
            self.set_parameter("MOT_THST_HOVER", value)
            self.AltitudeHold()

    def DiveManual(self):
        '''Dive manual'''
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.set_rc(Joystick.Throttle, 1600)
        self.set_rc(Joystick.Forward, 1600)
        self.set_rc(Joystick.Lateral, 1550)

        self.wait_distance(50, accuracy=7, timeout=200)
        self.set_rc(Joystick.Yaw, 1550)

        self.wait_heading(0)
        self.set_rc(Joystick.Yaw, 1500)

        self.wait_distance(50, accuracy=7, timeout=100)
        self.set_rc(Joystick.Yaw, 1550)

        self.wait_heading(0)
        self.set_rc(Joystick.Yaw, 1500)
        self.set_rc(Joystick.Forward, 1500)
        self.set_rc(Joystick.Lateral, 1100)

        self.wait_distance(75, accuracy=7, timeout=100)
        self.set_rc_default()

        self.disarm_vehicle()
        self.progress("Manual dive OK")

        m = self.assert_receive_message('SCALED_PRESSURE3')

        # Note this temperature matches the output of the Atmospheric Model for Air currently
        # And should be within 1 deg C of 40 degC
        if (m.temperature < 3900) or (4100 < m.temperature):
            raise NotAchievedException("Did not get correct TSYS01 temperature: Got %f" % m.temperature)

    def DiveMission(self):
        '''Dive mission'''
        filename = "sub_mission.txt"
        self.progress("Executing mission %s" % filename)
        self.load_mission(filename)
        self.set_rc_default()

        self.arm_vehicle()

        self.change_mode('AUTO')

        self.wait_waypoint(1, 5, max_dist_to_final_wp_m=5)

        self.disarm_vehicle()

        self.progress("Mission OK")

    def GripperMission(self):
        '''Test gripper mission items'''