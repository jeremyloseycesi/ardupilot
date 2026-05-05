# flake8: noqa
"""
SITL vehicle info loader.

The vehicle/frame data is the canonical source in vehicleinfo.json (which is
also embedded in the SITL binary's ROMFS). This module loads that JSON and
exposes the same interface that callers have always used.

See vehicleinfo_schema.md for a description of the per-frame fields.
"""

import json
import os

_VEHICLEINFO_JSON = os.path.join(os.path.dirname(__file__), "vehicleinfo.json")


class VehicleInfo(object):

    def __init__(self):
        with open(_VEHICLEINFO_JSON) as f:
            self.options = json.load(f)

    def default_frame(self, vehicle):
        return self.options[vehicle]["default_frame"]

    def default_waf_target(self, vehicle):
        """Returns a waf target based on vehicle type, which is often determined by which directory the user is in"""
        default_frame = self.default_frame(vehicle)
        return self.options[vehicle]["frames"][default_frame]["waf_target"]

    def _find_frame_config(self, frame, vehicle):
        """Helper method to find frame configuration by matching frame prefixes or suffixes"""
        frames = self.options[vehicle]["frames"]
        
        if frame in frames:
            return self.options[vehicle]["frames"][frame]
        
        frame_prefixes = ["octa", "tri", "y6", "firefly", "heli", "gazebo", 
                         "last_letter", "jsbsim", "quadplane", "plane-elevon", 
                         "plane-vtail", "plane", "airsim"]
        
        for prefix in frame_prefixes:
            if frame.startswith(prefix):
                return self.options[vehicle]["frames"][prefix]
        
        if frame.endswith("-heli"):
            return self.options[vehicle]["frames"]["heli"]
        
        return None

    def _apply_defaults_and_overrides(self, ret, frame, vehicle, opts):
        """Helper method to apply default values and command-line overrides"""
        if "model" not in ret:
            ret["model"] = frame

        if "sitl-port" not in ret:
            ret["sitl-port"] = True

        if opts.model is not None:
            ret["model"] = opts.model

        if ret["model"].find("xplane") != -1 or ret["model"].find("flightaxis") != -1:
            ret["sitl-port"] = False

        if "waf_target" not in ret:
            ret["waf_target"] = self.default_waf_target(vehicle)

        if opts.build_target is not None:
            ret["waf_target"] = opts.build_target

    def options_for_frame(self, frame, vehicle, opts):
        """Return information about how to sitl for frame e.g. build-type==sitl"""
        ret = self._find_frame_config(frame, vehicle)
        
        if ret is None:
            print("WARNING: no config for frame (%s)" % frame)
            ret = {}
        
        self._apply_defaults_and_overrides(ret, frame, vehicle, opts)
        
        return ret