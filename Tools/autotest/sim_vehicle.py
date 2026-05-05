#!/usr/bin/env python3

"""
Framework to start a simulated vehicle and connect it to MAVProxy.

Peter Barker, April 2016
based on sim_vehicle.sh by Andrew Tridgell, October 2011

AP_FLAKE8_CLEAN

"""

import atexit
import binascii
import datetime
import errno
import math
import optparse
import os
import os.path
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import textwrap
import time

from pysim import util
from pysim import vehicleinfo

# List of open terminal windows for macosx
windowID = []

autotest_dir = os.path.dirname(os.path.realpath(__file__))
root_dir = os.path.realpath(os.path.join(autotest_dir, '../..'))

try:
    from pymavlink import mavextra
except ImportError:
    sys.path.append(os.path.join(root_dir, "modules/mavlink"))
    from pymavlink import mavextra

os.environ["SIM_VEHICLE_SESSION"] = binascii.hexlify(os.urandom(8)).decode()


class CompatError(Exception):
    """A custom exception class to hold state if we encounter the parse
    error we are looking for"""
    def __init__(self, error, opts, rargs):
        Exception.__init__(self, error)
        self.opts = opts
        self.rargs = rargs


class CompatOptionParser(optparse.OptionParser):
    """An option parser which emulates the behaviour of the old
    sim_vehicle.sh; if passed -C, the first argument not understood starts
    a list of arguments that are passed straight to mavproxy
    """

    class CustomFormatter(optparse.IndentedHelpFormatter):
        def __init__(self, *args, **kwargs):
            optparse.IndentedHelpFormatter.__init__(self, *args, **kwargs)

        def _wrap_help_line(self, line):
            """Helper to wrap a single line of help text"""
            tw = textwrap.TextWrapper(replace_whitespace=False,
                                      initial_indent="",
                                      subsequent_indent="    ",
                                      width=self.help_width)
            help_lines = tw.wrap(line)
            result = []
            for wline in help_lines:
                result.extend(["%*s%s\n" % (self.help_position, "", wline)])
            return result

        def _format_option_strings(self, option):
            """Helper to format option strings"""
            opts = self.option_strings[option]
            opt_width = self.help_position - self.current_indent - 2
            if len(opts) > opt_width:
                return "%*s%s\n" % (self.current_indent, "", opts)
            else:
                return "%*s%-*s  " % (self.current_indent, "", opt_width, opts)

        # taken and modified from from optparse.py's format_option
        def format_option_preserve_nl(self, option):
            result = []
            opts = self._format_option_strings(option)
            result.append(opts)
            
            if option.help:
                help_text = self.expand_default(option)
                for line in help_text.split("\n"):
                    result.extend(self._wrap_help_line(line))
            elif opts[-1] != "\n":
                result.append("\n")
            return "".join(result)

        def format_option(self, option):
            if str(option).find('frame') != -1:
                return self.format_option_preserve_nl(option)
            return optparse.IndentedHelpFormatter.format_option(self, option)

    def __init__(self, *args, **kwargs):
        formatter = CompatOptionParser.CustomFormatter()
        optparse.OptionParser.__init__(self,
                                       *args,
                                       formatter=formatter,
                                       **kwargs)

    def error(self, error):
        """Override default error handler called by
        optparse.OptionParser.parse_args when a parse error occurs;
        raise a detailed exception which can be caught
        """
        if error.find("no such option") != -1:
            raise CompatError(error, self.values, self.rargs)

        optparse.OptionParser.error(self, error)

    def parse_args(self, args=None, values=None):
        '''Wrap parse_args so we can catch the exception raised upon
        discovering the known parameter parsing error
        '''

        try:
            opts, args = optparse.OptionParser.parse_args(self)
        except CompatError as e:
            if not e.opts.sim_vehicle_sh_compatible:
                print(e)
                print("Perhaps you want --sim_vehicle_sh_compatible (-C)?")
                sys.exit(1)
            if e.opts.mavproxy_args:
                print("--mavproxy-args not permitted in compat mode")
                sys.exit(1)

            args = []
            opts = e.opts
            mavproxy_args = [str(e)[16:]]  # this trims "no such option" off
            mavproxy_args.extend(e.rargs)
            opts.ensure_value("mavproxy_args", " ".join(mavproxy_args))

        return opts, args


def cygwin_pidof(proc_name):
    """ Thanks to kata198 for this:
    https://github.com/kata198/cygwin-ps-misc/blob/master/pidof
    """
    pipe = subprocess.Popen("ps -ea | grep " + proc_name,
                            shell=True,
                            stdout=subprocess.PIPE)
    output_lines = pipe.stdout.read().decode('utf-8').replace("\r", "").split("\n")
    ret = pipe.wait()
    pids = []
    if ret != 0:
        # No results
        return []
    for line in output_lines:
        if not line:
            continue
        line_split = [item for item in line.split(' ') if item]
        cmd = line_split[-1].split('/')[-1]
        if cmd == proc_name:
            try:
                pid = int(line_split[0].strip())
            except ValueError:
                pid = int(line_split[1].strip())
            if pid not in pids:
                pids.append(pid)
    return pids


def under_cygwin():
    """Return if Cygwin binary exist"""
    return os.path.exists("/usr/bin/cygstart")


def under_macos():
    return sys.platform == 'darwin'


def under_vagrant():
    return os.path.isdir("/vagrant")


def under_wsl2():
    import platform
    return 'microsoft-standard-WSL2' in platform.release()


def wsl2_host_ip():
    if not under_wsl2() or cmd_opts.no_wsl2_network:
        return None

    pipe = subprocess.Popen("ip route show default | awk '{print $3}'",
                            shell=True,
                            stdout=subprocess.PIPE)
    output_lines = pipe.stdout.read().decode('utf-8').strip(' \r\n')
    ret = pipe.wait()

    if ret != 0:
        # Command exited with an error. The output it generated probably isn't what we're expecting
        return None

    if not output_lines:
        # No output detected, maybe there's no nameserver or WSL2 has some abnormal firewalls/network settings?
        return None

    return str(output_lines)


def kill_tasks_cygwin(victims):
    """Shell out to ps -ea to find processes to kill"""
    for victim in list(victims):
        pids = cygwin_pidof(victim)
#        progress("pids for (%s): %s" %
#                 (victim,",".join([ str(p) for p in pids])))
        for apid in pids:
            os.kill(apid, signal.SIGKILL)


def kill_tasks_macos():
    for window in windowID:
        cmd = ("osascript -e \'tell application \"Terminal\" to close "
               "(window(get index of window id %s))\'" % window)
        os.system(cmd)


def kill_tasks_psutil(victims):
    """Use the psutil module to kill tasks by name.  Sadly, this module is
    not available on Windows, but when it is we should be able to *just*
    use this routine"""
    import psutil
    for proc in psutil.process_iter():
        pdict = proc.as_dict(attrs=['environ', 'status'])
        if pdict['status'] == psutil.STATUS_ZOMBIE:
            continue
        if pdict['environ'] is not None:
            if pdict['environ'].get('SIM_VEHICLE_SESSION') == os.environ['SIM_VEHICLE_SESSION']:
                proc.kill()


def kill_tasks_pkill(victims):
    """Shell out to pkill(1) to kill processed by name"""
    for victim in victims:  # pkill takes a single pattern, so iterate
        cmd = ["pkill", victim[:15]]  # pkill matches only first 15 characters
        run_cmd_blocking("pkill", cmd, quiet=True)


def _terminate_coverage_processes():
    """Helper to terminate processes for coverage collection"""
    import psutil
    for proc in psutil.process_iter(['pid', 'name', 'environ']):
        if proc.name() not in ["arducopter", "ardurover", "arduplane", "ardusub", "antennatracker"]:
            continue
        if os.environ['SIM_VEHICLE_SESSION'] not in proc.environ().get('SIM_VEHICLE_SESSION'):
            continue
        proc.terminate()
        progress("Waiting SITL to exit cleanly and write coverage .gcda")
        try:
            proc.wait(timeout=30)
            progress("Done")
        except psutil.TimeoutExpired:
            progress("SITL doesn't want to exit cleaning, killing ...")
            proc.kill()


def _get_victim_names():
    """Get set of process names to kill"""
    victim_names = {
        'JSBSim',
        'lt-JSBSim',
        'ArduPlane.elf',
        'ArduCopter.elf',
        'ArduSub.elf',
        'Rover.elf',
        'AntennaTracker.elf',
        'JSBSIm.exe',
        'MAVProxy.exe',
        'runsim.py',
        'AntennaTracker.elf',
        'scrimmage',
        'ardurover',
        'arduplane',
        'arducopter'
    }
    for vehicle in vinfo.options:
        for frame in vinfo.options[vehicle]["frames"]:
            frame_info = vinfo.options[vehicle]["frames"][frame]
            if "waf_target" not in frame_info:
                continue
            exe_name = os.path.basename(frame_info["waf_target"])
            victim_names.add(exe_name)
    return victim_names


def kill_tasks():
    """Clean up stray processes by name.  This is a shotgun approach"""
    progress("Killing tasks")

    if cmd_opts.coverage:
        _terminate_coverage_processes()

    try:
        victim_names = _get_victim_names()

        if under_cygwin():
            return kill_tasks_cygwin(victim_names)
        if under_macos() and os.environ.get('DISPLAY'):
            # use special macos kill routine if Display is on
            return kill_tasks_macos()

        try:
            kill_tasks_psutil(victim_names)
        except ImportError:
            kill_tasks_pkill(victim_names)
    except Exception as e:  # noqa: BLE001
        progress("kill_tasks failed: {}".format(str(e)))


def progress(text):
    """Display sim_vehicle progress text"""
    print("SIM_VEHICLE: " + text)


def wait_unlimited():
    """Wait until signal received"""
    while True:
        time.sleep(600)


vinfo = vehicleinfo.VehicleInfo()


def _setup_gui_vehicle_combo(panel, vbox, cmd_opts, available_vehicles):
    """Setup vehicle selection combo box"""
    vbox.Add(wx.StaticText(panel, label="Select Vehicle:"), flag=wx.LEFT | wx.TOP, border=10)
    vehicle_combo = wx.ComboBox(panel, choices=available_vehicles, style=wx.CB_READONLY)
    if available_vehicles:
        if len(available_vehicles) == 1:
            vehicle_combo.SetSelection(0)
        else:
            import wx
            config = wx.Config("ArduPilotSITL")
            saved_vehicle = config.Read("last_vehicle", "")
            if saved_vehicle and saved_vehicle in available_vehicles:
                vehicle_combo.SetStringSelection(saved_vehicle)
            else:
                vehicle_combo.SetSelection(0)
    vbox.Add(vehicle_combo, flag=wx.EXPAND | wx.LEFT | wx.RIGHT | wx.TOP, border=10)
    return vehicle_combo


def _setup_gui_location_combo(panel, vbox, locations, target_location):
    """Setup location selection combo box"""
    import wx
    vbox.Add(wx.StaticText(panel, label="Starting Location (-L):"), flag=wx.LEFT | wx.TOP, border=10)
    location_combo = wx.ComboBox(panel, choices=locations, style=wx.CB_DROPDOWN)
    location_combo.AutoComplete(locations)

    if target_location in locations:
        location_combo.SetSelection(locations.index(target_location))
    else:
        location_combo.SetValue(target_location)

    vbox.Add(location_combo, flag=wx.EXPAND | wx.LEFT | wx.RIGHT | wx.TOP, border=10)
    return location_combo


def _setup_gui_aircraft_combo(panel, vbox, cmd_opts, aircraft_history):
    """Setup aircraft scenario combo box"""
    import wx
    vbox.Add(wx.StaticText(panel, label="Aircraft Scenario (--aircraft):"), flag=wx.LEFT | wx.TOP, border=10)
    aircraft_combo = wx.ComboBox(panel, choices=aircraft_history, style=wx.CB_DROPDOWN)
    aircraft_combo.AutoComplete(aircraft_history)
    if cmd_opts.aircraft:
        aircraft_combo.SetValue(cmd_opts.aircraft)
    elif aircraft_history:
        aircraft_combo.SetValue(aircraft_history[0])
    vbox.Add(aircraft_combo, flag=wx.EXPAND | wx.LEFT | wx.RIGHT | wx.TOP, border=10)
    return aircraft_combo


def _setup_gui_checkboxes(panel, cmd_opts, config):
    """Setup GUI checkboxes for options"""
    import wx
    
    chk_mavproxy = wx.CheckBox(panel, label="Enable MAVProxy")
    mavproxy_default = config.ReadBool("no_mavproxy", False)
    should_enable = not cmd_opts.no_mavproxy and (cmd_opts.map or cmd_opts.console or not mavproxy_default)
    chk_mavproxy.SetValue(should_enable)

    chk_map = wx.CheckBox(panel, label="Enable MAVProxy map")
    chk_map.SetValue(cmd_opts.map or config.ReadBool("map", True))

    chk_console = wx.CheckBox(panel, label="Enable MAVProxy console")
    chk_console.SetValue(cmd_opts.console or config.ReadBool("console", True))

    chk_osd = wx.CheckBox(panel, label="Enable OSD")
    chk_osd.SetValue(getattr(cmd_opts, 'OSD', False) or config.ReadBool("osd", False))

    chk_wipe = wx.CheckBox(panel, label="Reset to Default Parameters (-w)")
    chk_wipe.SetValue(cmd_opts.wipe_eeprom or config.ReadBool("wipe", False))

    def on_mavproxy(event):
        enabled = chk_mavproxy.GetValue()
        chk_map.Enable(enabled)
        chk_console.Enable(enabled)
        if not enabled:
            chk_map.SetValue(False)
            chk_console.SetValue(False)
        if event:
            event.Skip()

    chk_mavproxy.Bind(wx.EVT_CHECKBOX, on_mavproxy)
    on_mavproxy(None)

    return {
        'mavproxy': chk_mavproxy,
        'map': chk_map,
        'console': chk_console,
        'osd': chk_osd,
        'wipe': chk_wipe,
        'on_mavproxy': on_mavproxy
    }


def _save_gui_config(config, checkboxes, location_combo, vehicle_combo, aircraft_combo, aircraft_history):
    """Save GUI configuration"""
    config.WriteBool("console", checkboxes['console'].GetValue())
    config.WriteBool("map", checkboxes['map'].GetValue())
    config.WriteBool("osd", checkboxes['osd'].GetValue())
    config.WriteBool("no_mavproxy", not checkboxes['mavproxy'].GetValue())
    config.WriteBool("wipe", checkboxes['wipe'].GetValue())
    config.Write("last_location", location_combo.GetValue())
    config.Write("last_vehicle", vehicle_combo.GetStringSelection())

    new_aircraft = aircraft_combo.GetValue().strip()
    if new_aircraft:
        if new_aircraft in aircraft_history:
            aircraft_history.remove(new_aircraft)
        aircraft_history.insert(0, new_aircraft)
        config.Write("aircraft_history", ",".join(aircraft_history[:10]))

    config.Flush()


def _apply_gui_selections(cmd_opts, available_vehicles, vehicle_combo, location_combo, aircraft_combo, checkboxes):
    """Apply GUI selections to command options"""
    if available_vehicles:
        cmd_opts.vehicle = vehicle_combo.GetStringSelection()

    selected_loc = location_combo.GetValue()
    if selected_loc:
        cmd_opts.location = selected_loc

    new_aircraft = aircraft_combo.GetValue().strip()
    if new_aircraft:
        cmd_opts.aircraft = new_aircraft

    cmd_opts.wipe_eeprom = checkboxes['wipe'].GetValue()
    cmd_opts.console = checkboxes['console'].GetValue()
    cmd_opts.map = checkboxes['map'].GetValue()
    cmd_opts.OSD = checkboxes['osd'].GetValue()
    cmd_opts.no_mavproxy = not checkboxes['mavproxy'].GetValue()


def run_gui(cmd_opts):
    try:
        import wx
    except ImportError:
        progress("Error: wxPython could not be imported. GUI cannot start.")
        sys.exit(1)

    app = wx.App(False)
    config = wx.Config("ArduPilotSITL")

    locations = []
    default_location = "CMAC"
    loc_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'locations.txt')

    if os.path.exists(loc_file):
        with open(loc_file, 'r') as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith('#'):
                    parts = line.split('=')
                    if len(parts) > 0:
                        locations.append(parts[0].strip())

    locations.sort()
    if default_location not in locations:
        locations.insert(0, default_location)

    target_location = cmd_opts.location or config.Read("last_location", default_location)

    default_vehicle = cmd_opts.vehicle
    if default_vehicle and default_vehicle in vinfo.options:
        available_vehicles = [default_vehicle]
        if default_vehicle == 'ArduCopter' and 'Helicopter' in vinfo.options:
            available_vehicles.append('Helicopter')
    else:
        available_vehicles = list(vinfo.options.keys())

    frame = wx.Frame(None, title="ArduPilot SITL Launcher")
    panel = wx.Panel(frame)
    vbox = wx.BoxSizer(wx.VERTICAL)

    vehicle_combo = _setup_gui_vehicle_combo(panel, vbox, cmd_opts, available_vehicles)
    location_combo = _setup_gui_location_combo(panel, vbox, locations, target_location)
    
    history_str = config.Read("aircraft_history", "")
    aircraft_history = [h for h in history_str.split(',') if h]
    aircraft_combo = _setup_gui_aircraft_combo(panel, vbox, cmd_opts, aircraft_history)

    checkboxes = _setup_gui_checkboxes(panel, cmd_opts, config)

    options_sizer = wx.BoxSizer(wx.VERTICAL)
    options_sizer.Add(checkboxes['mavproxy'], flag=wx.ALL, border=5)
    options_sizer.Add(checkboxes['map'], flag=wx.LEFT, border=25)
    options_sizer.Add(checkboxes['console'], flag=wx.LEFT, border=25)
    options_sizer.Add(checkboxes['osd'], flag=wx.ALL, border=5)
    options_sizer.Add(wx.StaticLine(panel), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=10)
    options_sizer.Add(checkboxes['wipe'], flag=wx.ALL, border=5)

    vbox.Add(options_sizer, flag=wx.LEFT | wx.RIGHT | wx.TOP | wx.EXPAND, border=10)

    is_cancelled = True

    def on_launch(event):
        nonlocal is_cancelled
        is_cancelled = False

        _save_gui_config(config, checkboxes, location_combo, vehicle_combo, aircraft_combo, aircraft_history)
        _apply_gui_selections(cmd_opts, available_vehicles, vehicle_combo, location_combo, aircraft_combo, checkboxes)

        frame.Close()

    btn_launch = wx.Button(panel, label="Launch SITL")
    btn_launch.Bind(wx.EVT_BUTTON, on_launch)
    vbox.Add(btn_launch, flag=wx.EXPAND | wx.ALL, border=15)

    panel.SetSizer(vbox)
    vbox.Fit(frame)

    frame.Centre()
    frame.Show()
    app.MainLoop()

    return not is_cancelled


def _add_waf_configure_options(cmd_configure, opts):
    """Add configuration options to waf configure command"""
    if opts.debug:
        cmd_configure.append("--debug")
    if opts.coverage:
        cmd_configure.append("--coverage")
    if opts.enable_onvif and 'antennatracker' in opts.waf_target:
        cmd_configure.append("--enable-onvif")
    if opts.OSD:
        cmd_configure.append("--enable-sfml")
        cmd_configure.append("--sitl-osd")
    if opts.OSDMSP:
        cmd_configure.append("--osd")
    if opts.rgbled:
        cmd_configure.append("--enable-sfml")
        cmd_configure.append("--sitl-rgbled")
    if opts.tonealarm:
        cmd_configure.append("--enable-sfml-audio")
    if opts.math_check_indexes:
        cmd_configure.append("--enable-math-check-indexes")
    if opts.enable_ekf2:
        cmd_configure.append("--enable-EKF2")
    if opts.disable_ekf3:
        cmd_configure.append("--disable-EKF3")
    if opts.postype_single:
        cmd_configure.append("--postype-single")
    if opts.ekf_double:
        cmd_configure.append("--ekf-double")
    if opts.ekf_single:
        cmd_configure.append("--ekf-single")
    if opts.force_32bit:
        cmd_configure.append("--force-32bit")
    if opts.ubsan:
        cmd_configure.append("--ubsan")
    if opts.ubsan_abort:
        cmd_configure.append("--ubsan-abort")
    if opts.num_aux_imus:
        cmd_configure.append("--num-aux-imus=%s" % opts.num_aux_imus)
    for nv in opts.define:
        cmd_configure.append("--define=%s" % nv)
    if opts.enable_DDS:
        cmd_configure.append("--enable-DDS")
    if opts.disable_networking:
        cmd_configure.append("--disable-networking")
    if opts.enable_ppp:
        cmd_configure.append("--enable-PPP")
    if opts.enable_networking_tests:
        cmd_configure.append("--enable-networking-tests")


def do_build(opts, frame_options):
    """Build sitl using waf"""
    progress("WAF build")

    old_dir = os.getcwd()
    os.chdir(root_dir)

    waf_light = os.path.join(root_dir, "modules/waf/waf-light")

    configure_target = frame_options.get('configure_target', 'sitl')

    cmd_configure = [waf_light, "configure", "--board", configure_target]
    
    # Store waf_target for later use
    opts.waf_target = frame_options["waf_target"]
    
    _add_waf_configure_options(cmd_configure, opts)

    pieces = [shlex.split(x) for x in opts.waf_configure_args]
    for piece in pieces:
        cmd_configure.extend(piece)

    if not cmd_opts.no_configure:
        run_cmd_blocking("Configure waf", cmd_configure, check=True)

    if opts.clean:
        run_cmd_blocking("Building clean", [waf_light, "clean"])

    print(frame_options)
    cmd_build = [waf_light, "build", "--target", frame_options["waf_target"]]
    if opts.jobs is not None:
        cmd_build += ['-j', str(opts.jobs)]
    pieces = [shlex.split(x) for x in opts.waf_build_args]
    for piece in pieces:
        cmd_build.extend(piece)

    _, sts = run_cmd_blocking("Building", cmd_build)

    if sts != 0:  # build failed
        if opts.rebuild_on_failure:
            progress("Build failed; cleaning and rebuilding")
            run_cmd_blocking("Building clean", [waf_light, "clean"])

            _, sts = run_cmd_blocking("Building", cmd_build)
            if sts != 0:
                progress("Build failed")
                sys.exit(1)
        else:
            progress("Build failed")
            sys.exit(1)

    os.chdir(old_dir)


def do_build_parameters(vehicle):
    # build succeeded
    # now build parameters
    progress("Building fresh parameter descriptions")
    param_parse_path = os.path.join(
        autotest_dir, "param_metadata/param_parse.py")
    cmd_param_build = ["python", param_parse_path, '--vehicle', vehicle]

    _, sts = run_cmd_blocking("Building fresh params", cmd_param_build)
    if sts != 0:
        progress("Parameter build failed")
        sys.exit(1)


def get_user_locations_path():
    '''The user locations.txt file is located by default in
    $XDG_CONFIG_DIR/ardupilot/locations.txt. If $XDG_CONFIG_DIR is
    not defined, we look in $HOME/.config/ardupilot/locations.txt.  If
    $HOME is not defined, we look in ./.config/ardupilot/locations.txt.'''

    config_dir = os.environ.get(
        'XDG_CONFIG_DIR',
        os.path.join(os.environ.get('HOME', '.'), '.config'))

    user_locations_path = os.path.join(
        config_dir, 'ardupilot', 'locations.txt')

    return user_locations_path


def find_offsets(instances, file_path):
    offsets = {}
    swarminit_filepath = os.path.join(autotest_dir, "swarminit.txt")
    comment_regex = re.compile(r"\s*#.*")
    for path in [file_path, swarminit_filepath]:
        if os.path.isfile(path):
            with open(path, 'r') as fd:
                for line in fd:
                    line = re.sub(comment_regex, "", line)
                    line = line.rstrip("\n")
                    if len(line) == 0:
                        continue
                    (instance, offset) = line.split("=")
                    instance = (int)(instance)
                    if (instance not in offsets) and (instance in instances):
                        offsets[instance] = [(float)(x) for x in offset.split(",")]
                        continue
                    if len(offsets) == len(instances):
                        return offsets
        if len(offsets) == len(instances):
            return offsets
    for instance in instances:
        if instance not in offsets:
            offsets[instance] = [90.0, 20.0 * instance, 0.0, None]
    return offsets


def find_geocoder_location(locname):
    '''find a location using geocoder and SRTM'''
    try:
        import geocoder
    except ImportError:
        print("geocoder not installed")
        return None
    # Step 1: Attempt the lookup
    try:
        j = geocoder.osm(locname)
    except Exception as e:  # noqa: BLE001
        # Handle network/blocked errors (like 403)
        err_msg = str(e)
        if '403' in err_msg:
            print(f"geocoder access denied (HTTP 403) for '{locname}'")
        else:
            print(f"geocoder error: {err_msg}")
        return None
    # Step 2: Validate the response object (Handles status_code 403 if no exception was raised)
    status_code = getattr(j, 'status_code', None)
    if status_code == 403:
        print(f"geocoder access denied (HTTP 403) for '{locname}'")
        return None

    if j is None or not hasattr(j, 'lat') or j.lat is None:
        print(f"geocoder failed to find '{locname}'")
        return None
    # Step 3: Success logic
    lat, lon = j.lat, j.lng