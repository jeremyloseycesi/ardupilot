#!/usr/bin/env python3

"""
Contains functions used to test the ArduPilot build_options.py structures

To extract feature sizes:

cat >> /tmp/extra-hwdef.dat <<EOF
undef AP_BARO_MS5611_ENABLED
define AP_BARO_MS5611_ENABLED 1
EOF

nice time ./Tools/autotest/test_build_options.py --board=CubeOrange --extra-hwdef=/tmp/extra-hwdef.dat --no-run-with-defaults --no-disable-all --no-enable-in-turn | tee /tmp/tbo-out  # noqa: E501
grep 'sabling.*saves' /tmp/tbo-out

 - note that a lot of the time explicitly disabling features will make the binary larger as the ROMFS includes the generated hwdef.h which will have the extra define in it  # noqa: E501

AP_FLAKE8_CLEAN
"""  # noqa:E501

import fnmatch
import optparse
import os
import pathlib
import re
import sys

from pysim import util

sys.path.insert(1, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import extract_features  # noqa

# Define constant for duplicated literal
NETWORKING_BACKEND_ERROR_MSG = "can't enable this without one of native-ethernet or PPP backends, don't want either in our deps!"


class TestBuildOptionsResult(object):
    '''object to return results from a comparison'''

    def __init__(self, feature, vehicle, bytes_delta):
        self.feature = feature
        self.vehicle = vehicle
        self.bytes_delta = bytes_delta


class TestBuildOptions(object):
    def __init__(self,
                 match_glob=None,
                 do_step_disable_all=True,
                 do_step_disable_none=False,
                 do_step_disable_defaults=True,
                 do_step_disable_in_turn=True,
                 do_step_enable_in_turn=True,
                 build_targets=None,
                 board="CubeOrange",  # DevEBoxH7v2 also works
                 extra_hwdef=None,
                 emit_disable_all_defines=None,
                 resume=False,
                 ):
        self.extra_hwdef = extra_hwdef
        self.sizes_nothing_disabled = None
        self.match_glob = match_glob
        self.do_step_disable_all = do_step_disable_all
        self.do_step_disable_none = do_step_disable_none
        self.do_step_run_with_defaults = do_step_disable_defaults
        self.do_step_disable_in_turn = do_step_disable_in_turn
        self.do_step_enable_in_turn = do_step_enable_in_turn
        self.build_targets = build_targets
        if self.build_targets is None:
            self.build_targets = self.all_targets()
        self._board = board
        self.emit_disable_all_defines = emit_disable_all_defines
        self.resume = resume
        self.results = {}

        self.enable_in_turn_results = {}
        self.sizes_everything_disabled = None

    def must_have_defines_for_board(self, board):
        '''return a set of defines which must always be enabled'''
        must_have_defines = {
            "CubeOrange": frozenset([
                'AP_BARO_MS5611_ENABLED',
                'AP_BARO_MS5607_ENABLED',
                'AP_COMPASS_LSM303D_ENABLED',
                'AP_COMPASS_AK8963_ENABLED',
                'AP_COMPASS_AK09916_ENABLED',
                'AP_COMPASS_ICM20948_ENABLED',
            ]),
            "CubeBlack": frozenset([
                'AP_BARO_MS5611_ENABLED',
                'AP_BARO_MS5607_ENABLED',
                'AP_COMPASS_LSM303D_ENABLED',
                'AP_COMPASS_AK8963_ENABLED',
                'AP_COMPASS_AK09916_ENABLED',
                'AP_COMPASS_ICM20948_ENABLED',
            ]),
            "Pixhawk6X-GenericVehicle": frozenset([
                "AP_BARO_BMP388_ENABLED",
                "AP_BARO_ICP201XX_ENABLED",
            ]),
        }
        return must_have_defines.get(board, frozenset([]))

    def must_have_defines(self):
        return self.must_have_defines_for_board(self._board)

    @staticmethod
    def all_targets():
        return ['copter', 'plane', 'rover', 'antennatracker', 'sub', 'blimp']

    def progress(self, message):
        print("###### %s" % message, file=sys.stderr)

    # swiped from app.py:
    def get_build_options_from_ardupilot_tree(self):
        '''return a list of build options'''
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "build_options.py",
            os.path.join(os.path.dirname(os.path.realpath(__file__)),
                         '..', 'scripts', 'build_options.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod.BUILD_OPTIONS

    def write_defines_to_file(self, defines, filepath):
        self.write_defines_to_Path(defines, pathlib.Path(filepath))

    def write_defines_to_Path(self, defines, Path):
        lines = []
        lines.extend(["undef %s\n" % (a, ) for (a, b) in defines.items()])
        lines.extend(["define %s %s\n" % (a, b) for (a, b) in defines.items()])
        content = "".join(lines)
        Path.write_text(content)

    def get_disable_defines(self, feature, options):
        '''returns a hash of (name, value) defines to turn feature off -
        recursively gets dependencies'''
        ret = {
            feature.define: 0,
        }
        added_one = True
        while added_one:
            added_one = False
            for option in options:
                if option.define in ret:
                    continue
                if option.dependency is None:
                    continue
                for dep in option.dependency.split(','):
                    f = self.get_option_by_label(dep, options)
                    if f.define not in ret:
                        continue

                    # print("%s requires %s" % (option.define, f.define), file=sys.stderr)
                    added_one = True
                    ret[option.define] = 0
                    break
        return ret

    def update_get_enable_defines_for_feature(self, ret, feature, options):
        '''recursive function to turn on required feature and what it depends
        on'''
        ret[feature.define] = 1
        if feature.dependency is None:
            return
        for depname in feature.dependency.split(','):
            dep = None
            for f in options:
                if f.label == depname:
                    dep = f
            if dep is None:
                raise ValueError("Invalid dep (%s) for feature (%s)" %
                                 (depname, feature.label))
            self.update_get_enable_defines_for_feature(ret, dep, options)

    def get_enable_defines(self, feature, options):
        '''returns a hash of (name, value) defines to turn all features *but* feature (and whatever it depends on) on'''
        ret = self.get_disable_all_defines()
        self.update_get_enable_defines_for_feature(ret, feature, options)
        for define in self.must_have_defines_for_board(self._board):
            ret[define] = 1
        return ret

    def test_disable_feature(self, feature, options):
        defines = self.get_disable_defines(feature, options)

        if len(defines.keys()) > 1:
            self.progress("Disabling %s disables (%s)" % (
                feature.define,
                ",".join(defines.keys())))

        self.test_compile_with_defines(defines)

        self.assert_feature_not_in_code(defines, feature)

    def assert_feature_not_in_code(self, defines, feature):
        # if the feature is truly disabled then extract_features.py
        # should say so:
        for target in self.build_targets:
            path = self.target_to_elf_path(target)
            extractor = extract_features.ExtractFeatures(path)
            (compiled_in_feature_defines, not_compiled_in_feature_defines) = extractor.extract()
            for define in defines:
                # the following defines are known not to work on some
                # or all vehicles:
                feature_define_whitelist = set([
                    'AP_RANGEFINDER_ENABLED',  # only at vehicle level ATM
                    'HAL_PERIPH_SUPPORT_LONG_CAN_PRINTF',  # no symbol
                    'AP_PROXIMITY_HEXSOONRADAR_ENABLED',  # this shares symbols with AP_PROXIMITY_MR72_ENABLED
                    'AP_PROXIMITY_MR72_ENABLED',    # this shares symbols with AP_PROXIMITY_HEXSOONRADAR_ENABLED
                    'AP_RANGEFINDER_NRA24_CAN_ENABLED',
                    'AP_RANGEFINDER_HEXSOONRADAR_ENABLED',
                ])
                if define in compiled_in_feature_defines:
                    error = f"feature gated by {define} still compiled into ({target}); extract_features.py bug?"
                    if define in feature_define_whitelist:
                        print("warn: " + error)
                    else:
                        raise ValueError(error)

    def test_enable_feature(self, feature, options):
        defines = self.get_enable_defines(feature, options)

        enabled = list(filter(lambda x : bool(defines[x]), defines.keys()))

        if len(enabled) > 1:
            self.progress("Enabling %s enables (%s)" % (
                feature.define,
                ",".join(enabled)))

        self.test_compile_with_defines(defines)

        self.assert_feature_in_code(defines, feature)

    def is_feature_whitelisted(self, target, define):
        '''check if define is in whitelist for target - extracted to reduce complexity'''
        # the following defines are known not to work on some
        # or all vehicles:
        feature_define_whitelist = set([
            'AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED',  # no symbol
            'AP_RANGEFINDER_ENABLED',  # only at vehicle level ATM
            'HAL_PERIPH_SUPPORT_LONG_CAN_PRINTF',  # no symbol
            'AP_DRONECAN_VOLZ_FEEDBACK_ENABLED',  # broken, no subscriber
            # Baro drivers either come in because you have
            # external-probing enabled or you have them specified in
            # your hwdef.  If you're not probing and its not in your
            # hwdef then the code will be elided as unreachable
            'AP_BARO_ICM20789_ENABLED',
            'AP_BARO_ICP101XX_ENABLED',
            'AP_BARO_ICP201XX_ENABLED',
            'AP_BARO_BMP085_ENABLED',
            'AP_BARO_BMP280_ENABLED',
            'AP_BARO_BMP388_ENABLED',
            'AP_BARO_BMP581_ENABLED',
            'AP_BARO_DPS280_ENABLED',
            'AP_BARO_FBM320_ENABLED',
            'AP_BARO_KELLERLD_ENABLED',
            'AP_BARO_LPS2XH_ENABLED',
            'AP_BARO_MS5607_ENABLED',
            'AP_BARO_MS5611_ENABLED',
            'AP_BARO_MS5637_ENABLED',
            'AP_BARO_MS5837_ENABLED',
            'AP_BARO_SPL06_ENABLED',
            'AP_CAMERA_SEND_FOV_STATUS_ENABLED',  # elided unless AP_CAMERA_SEND_FOV_STATUS_ENABLED
            'AP_COMPASS_LSM9DS1_ENABLED',  # must be in hwdef, not probed
            'AP_COMPASS_MAG3110_ENABLED',  # must be in hwdef, not probed
            'AP_COMPASS_MMC5XX3_ENABLED',  # must be in hwdef, not probed
            'AP_MAVLINK_AUTOPILOT_VERSION_REQUEST_ENABLED',  # completely elided
            'AP_MAVLINK_MSG_RELAY_STATUS_ENABLED',  # no symbol available
            'AP_MAVLINK_MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES_ENABLED',  # no symbol available
            'HAL_MSP_SENSORS_ENABLED',  # no symbol available
            'AP_OSD_LINK_STATS_EXTENSIONS_ENABLED',  # FIXME: need a new define/feature
            'HAL_OSD_SIDEBAR_ENABLE',  # FIXME: need a new define/feature
            'HAL_PLUSCODE_ENABLE',  # FIXME: need a new define/feature
            'AP_SERIALMANAGER_REGISTER_ENABLED',  # completely elided without a caller
            'AP_OPTICALFLOW_ONBOARD_ENABLED',  # only instantiated on Linux
            'HAL_WITH_FRSKY_TELEM_BIDIRECTIONAL',  # entirely elided if no user
            'AP_PLANE_BLACKBOX_LOGGING',  # entirely elided if no user
            'AP_COMPASS_AK8963_ENABLED',  # probed on a board-by-board basis, not on CubeOrange for example
            'AP_COMPASS_LSM303D_ENABLED',  # probed on a board-by-board basis, not on CubeOrange for example
            'AP_BARO_THST_COMP_ENABLED',  # compiler is optimising this symbol away
            'AP_GPS_DEBUG_LOGGING_ENABLED',  # must have a backend compiled in to be present
        ])
        
        target_lower = target.lower()
        
        if target_lower != "copter":
            feature_define_whitelist.update([
                'MODE_ZIGZAG_ENABLED',
                'MODE_SYSTEMID_ENABLED',
                'MODE_SPORT_ENABLED',
                'MODE_FOLLOW_ENABLED',
                'MODE_TURTLE_ENABLED',
                'MODE_GUIDED_NOGPS_ENABLED',
                'MODE_FLOWHOLD_ENABLED',
                'MODE_FLIP_ENABLED',
                'MODE_BRAKE_ENABLED',
                'MODE_THROW_ENABLED',
                'AP_TEMPCALIBRATION_ENABLED',
                'AC_PAYLOAD_PLACE_ENABLED',
                'AP_AVOIDANCE_ENABLED',
                'AP_WINCH_ENABLED',
                'AP_WINCH_DAIWA_ENABLED',
                'AP_WINCH_PWM_ENABLED',
                r'AP_MOTORS_FRAME_.*_ENABLED',
                'AP_MOTORS_TRI_ENABLED',
                'AP_COPTER_ADVANCED_FAILSAFE_ENABLED',
                'AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED',
                'AP_COPTER_AHRS_AUTO_TRIM_ENABLED',
                'AP_RC_TRANSMITTER_TUNING_ENABLED',
                'AP_AVOIDANCE_ALTHOLD_ENABLED',
            ])

        if target_lower in ['antennatracker', 'blimp', 'sub', 'plane', 'copter']:
            feature_define_whitelist.add('AP_FOLLOW_ENABLED')

        if target_lower != "plane":
            feature_define_whitelist.update([
                'AP_ICENGINE_ENABLED',
                'AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED',
                'AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED',
                'AP_ADVANCEDFAILSAFE_ENABLED',
                'AP_TUNING_ENABLED',
                'HAL_LANDING_DEEPSTALL_ENABLED',
                'HAL_SOARING_ENABLED',
                'AP_PLANE_BLACKBOX_LOGGING',
                'QAUTOTUNE_ENABLED',
                'AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED',
                'HAL_QUADPLANE_ENABLED',
                'MODE_AUTOLAND_ENABLED',
                'AP_PLANE_GLIDER_PULLUP_ENABLED',
                'AP_QUICKTUNE_ENABLED',
                'AP_PLANE_SYSTEMID_ENABLED',
            ])

        if target_lower not in ["plane", "copter"]:
            feature_define_whitelist.update([
                'HAL_ADSB_ENABLED',
                'AP_LANDINGGEAR_ENABLED',
                'HAL_PARACHUTE_ENABLED',
                r'AP_MOTORS_TRI_ENABLED',
                'AP_ADSB_AVOIDANCE_ENABLED',
                'AP_SCRIPTING_BINDING_MOTORS_ENABLED',
            ])

        if target_lower not in ["plane", "rover"]:
            feature_define_whitelist.add('AP_BATTERY_WATT_MAX_ENABLED')

        if target_lower not in ["rover", "copter"]:
            feature_define_whitelist.add('AP_BEACON_ENABLED')

        if target_lower != "rover":
            feature_define_whitelist.update([
                'HAL_TORQEEDO_ENABLED',
                'AP_ROVER_ADVANCED_FAILSAFE_ENABLED',
                'AP_ROVER_AUTO_ARM_ONCE_ENABLED',
            ])
            
        if target_lower != "sub":
            feature_define_whitelist.add('AP_BARO_KELLERLD_ENABLED')
            
        if target_lower not in frozenset(["rover", "sub"]):
            feature_define_whitelist.add('AP_AIRSPEED_NMEA_ENABLED')
            
        if target_lower not in frozenset(["copter", "rover"]):
            feature_define_whitelist.update([
                'HAL_SPRAYER_ENABLED',
                'HAL_PROXIMITY_ENABLED',
                'AP_PROXIMITY_.*_ENABLED',
                'AP_OAPATHPLANNER_ENABLED',
            ])

        if target_lower in ["blimp", "antennatracker"]:
            feature_define_whitelist.update([
                r'AP_AIRSPEED_.*_ENABLED',
                r'HAL_MOUNT_ENABLED',
                r'AP_MOUNT_.*_ENABLED',
                r'HAL_MOUNT_.*_ENABLED',
                r'HAL_SOLO_GIMBAL_ENABLED',
                r'AP_OPTICALFLOW_ENABLED',
                r'AP_OPTICALFLOW_.*_ENABLED',
                r'HAL_MSP_OPTICALFLOW_ENABLED',
                r'AP_FENCE_ENABLED',
                r'AP_RPM_ENABLED',
                r'AP_RPM_.*_ENABLED',
                r'HAL_MSP_RANGEFINDER_ENABLED',
                r'AP_SDCARD_STORAGE_ENABLED',
                r'AP_RANGEFINDER_ENABLED',
                r'AP_RANGEFINDER_.*_ENABLED',
            ])

        if target_lower in ["blimp", "antennatracker", "sub"]:
            feature_define_whitelist.update([
                r'OSD_ENABLED',
                r'OSD_PARAM_ENABLED',
                r'HAL_WITH_MSP_DISPLAYPORT',
                r'AP_MSP_INAV_FONTS_ENABLED',
                r'AP_CAMERA_ENABLED',
                r'AP_CAMERA_.*_ENABLED',
                r'HAL_BUTTON_ENABLED',
                r'AC_PRECLAND_ENABLED',
                r'AC_PRECLAND_.*_ENABLED',
                r'AP_RSSI_ENABLED',
            ])

        if target_lower in ["antennatracker", "sub"]:
            feature_define_whitelist.update([
                r'AP_RELAY_ENABLED',
                r'AP_RC_CHANNEL_AUX_FUNCTION_STRINGS_ENABLED',
            ])

        if target_lower in {"antennatracker", "blimp", "rover"}:
            feature_define_whitelist.add('EK3_FEATURE_OPTFLOW_SRTM')

        if target_lower not in ["AP_Periph"]:
            feature_define_whitelist.add(r'AP_PERIPH_.*')

        for some_re in feature_define_whitelist:
            if re.match(some_re, define):
                return True
        return False

    def define_is_whitelisted_for_feature_in_code(self, target, define):
        '''returns true if we can not expect the define to be extracted from
        the binary'''
        return self.is_feature_whitelisted(target, define)

    def assert_feature_in_code(self, defines, feature):
        # if the feature is truly disabled then extract_features.py
        # should say so:
        for target in self.build_targets:
            path = self.target_to_elf_path(target)
            extractor = extract_features.ExtractFeatures(path)
            (compiled_in_feature_defines, not_compiled_in_feature_defines) = extractor.extract()
            for define in defines:
                if not defines[define]:
                    continue
                if define in compiled_in_feature_defines:
                    continue
                error = f"feature gated by {define} not compiled into ({target}); extract_features.py bug?"
                if self.define_is_whitelisted_for_feature_in_code(target, define):
                    print("warn: " + error)
                    continue
                raise ValueError(error)

    def board(self):
        '''returns board to build for'''
        return self._board

    def test_compile_with_defines(self, defines):
        extra_hwdef_filepath = "/tmp/extra.hwdef"
        self.write_defines_to_file(defines, extra_hwdef_filepath)
        if self.extra_hwdef is not None:
            content = open(self.extra_hwdef, "r").read()
            with open(extra_hwdef_filepath, "a") as f:
                f.write(content)
        util.waf_configure(
            self.board(),
            extra_hwdef=extra_hwdef_filepath,
        )
        for t in self.build_targets:
            try:
                util.run_cmd([util.relwaf(), t])
            except Exception:
                print("Failed to build (%s) with things disabled" %
                      (t,))
                raise

    def target_to_path(self, target, extension=None):
        '''given a build target (e.g. copter), return expected path to .bin
        file for that target'''
        target_to_binpath = {
            "copter": "arducopter",
            "plane": "arduplane",
            "rover": "ardurover",
            "antennatracker": "antennatracker",
            "sub": "ardusub",
            "blimp": "blimp",
        }
        filename = target_to_binpath[target]
        if extension is not None:
            filename += "." + extension
        return os.path.join("build", self.board(), "bin", filename)

    def target_to_bin_path(self, target):
        '''given a build target (e.g. copter), return expected path to .bin
        file for that target'''
        return self.target_to_path(target, 'bin')

    def target_to_elf_path(self, target):
        '''given a build target (e.g. copter), return expected path to .elf
        file for that target'''
        return self.target_to_path(target)

    def find_build_sizes(self):
        '''returns a hash with size of all build targets'''
        ret = {}
        for target in self.build_targets:
            path = self.target_to_bin_path(target)
            ret[target] = os.path.getsize(path)
        return ret

    def csv_for_results(self, results):
        '''return a string with csv for results'''
        features = sorted(results.keys())
        all_vehicles = set()
        for feature in features:
            all_vehicles.update(list(results[feature].keys()))
        sorted_all_vehicles = sorted(list(all_vehicles))
        ret = ""
        ret += ",".join(["Feature"] + sorted_all_vehicles) + "\n"
        for feature in features:
            line = [feature]
            feature_results = results[feature]
            for vehicle in sorted_all_vehicles:
                bytes_delta = ""
                if vehicle in feature_results:
                    result = feature_results[vehicle]
                    bytes_delta = result.bytes_delta
                line.append(str(bytes_delta))
            ret += ",".join(line) + "\n"
        return ret

    def disable_in_turn_check_sizes(self, feature, sizes_nothing_disabled):
        if not self.do_step_disable_none:
            self.progress("disable-none skipped, size comparison not available")
            return
        current_sizes = self.find_build_sizes()
        for (build, new_size) in current_sizes.items():
            old_size = sizes_nothing_disabled[build]
            self.progress("Disabling %s(%s) on %s saves %u bytes" %
                          (feature.label, feature.define, build, old_size - new_size))
            if feature.define not in self.results:
                self.results[feature.define] = {}
            self.results[feature.define][build] = TestBuildOptionsResult(feature.define, build, old_size - new_size)
            with open("/tmp/some.csv", "w") as f:
                f.write(self.csv_for_results(self.results))

    def run_disable_in_turn(self):
        progress_file = pathlib.Path("/tmp/run-disable-in-turn-progress")
        resume_number = self.resume_number_from_progress_Path(progress_file)
        options = self.get_build_options_from_ardupilot_tree()
        count = 1
        for feature in sorted(options, key=lambda x : x.define):
            if resume_number is not None:
                if count < resume_number:
                    count += 1
                    continue
            if self.match_glob is not None:
                if not fnmatch.fnmatch(feature.define, self.match_glob):
                    continue
            with open(progress_file, "w") as f:
                f.write(f"{count}/{len(options)} {feature.define}\n")
                #            if feature.define < "WINCH_ENABLED":
                #                count += 1
                #                continue
            if feature.define in self.must_have_defines_for_board(self._board):
                self.progress("Feature %s(%s) (%u/%u) is a MUST-HAVE" %
                              (feature.label, feature.define, count, len(options)))
                count += 1
                continue
            self.progress("Disabling feature %s(%s) (%u/%u)" %
                          (feature.label, feature.define, count, len(options)))
            self.test_disable_feature(feature, options)
            count += 1
            self.disable_in_turn_check_sizes(feature, self.sizes_nothing_disabled)

    def enable_in_turn_check_sizes(self, feature, sizes_everything_disabled):
        if not self.do_step_disable_all:
            self.progress("disable-none skipped, size comparison not available")
            return
        current_sizes = self.find_build_sizes()
        for (build, new_size) in current_sizes.items():
            old_size = sizes_everything_disabled[build]
            self.progress("Enabling %s(%s) on %s costs %u bytes" %
                          (feature.label, feature.define, build, old_size - new_size))
            if feature.define not in self.enable_in_turn_results:
                self.enable_in_turn_results[feature.define] = {}
            self.enable_in_turn_results[feature.define][build] = TestBuildOptionsResult(feature.define, build, old_size - new_size)  # noqa
            with open("/tmp/enable-in-turn.csv", "w") as f:
                f.write(self.csv_for_results(self.enable_in_turn_results))

    def resume_number_from_progress_Path(self, progress_file):
        if not self.resume:
            return None
        try:
            content = progress_file.read_text().rstrip()
            m = re.match(r"(\d+)/\d+ \w+", content)
            if m is None:
                raise ValueError(f"{progress_file} not matched")
            return int(m.group(1))
        except FileNotFoundError:
            pass
        return None

    def run_enable_in_turn(self):
        progress_file = pathlib.Path("/tmp/run-enable-in-turn-progress")
        resume_number = self.resume_number_from_progress_Path(progress_file)
        options = self.get_build_options_from_ardupilot_tree()
        count = 1
        blacklisted_defines = {
            'AP_NETWORKING_CAN_MCAST_ENABLED': NETWORKING_BACKEND_ERROR_MSG,
            'AP_NETWORKING_CAPTURE_ENABLED': NETWORKING_BACKEND_ERROR_MSG,
            'AP_NETWORKING_ENABLED': NETWORKING_BACKEND_ERROR_MSG,
        }
        for feature in options:
            if resume_number is not None:
                if count < resume_number:
                    count += 1
                    continue
            if feature.define in blacklisted_defines:
                continue
            if self.match_glob is not None:
                if not fnmatch.fnmatch(feature.define, self.match_glob):
                    continue
            self.progress("Enabling feature %s(%s) (%u/%u)" %
                          (feature.label, feature.define, count, len(options)))
            with open(progress_file, "w") as f:
                f.write(f"{count}/{len(options)} {feature.define}\n")
            self.test_enable_feature(feature, options)
            count += 1
            self.enable_in_turn_check_sizes(feature, self.sizes_everything_disabled)

    def get_option_by_label(self, label, options):
        for x in options: