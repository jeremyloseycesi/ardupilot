"""
 Emits parameters as an EDN file, does some small remapping of names
"""

import datetime
import subprocess

import edn_format
import pytz

from emit import Emit


class EDNEmit(Emit):
    def __init__(self, *args, **kwargs):
        Emit.__init__(self, *args, **kwargs)
        self.output = "{:date " + edn_format.dumps(datetime.datetime.now(pytz.utc)) + " "
        git = subprocess.Popen(["git log --pretty=format:'%h'  -n 1"], shell=True, stdout=subprocess.PIPE).communicate()[0]
        self.output += ":git-hash \"" + git.decode("ascii") + "\" "
        self.remove_keys = ["real_path"]
        self.explict_remap = [["displayname", "display-name"]]
        self.vehicle_name = None

    def close(self):
        if self.vehicle_name is not None:
            self.output += ":vehicle \"" + self.vehicle_name + "\" "
        else:
            raise Exception('Vehicle name never found')
        self.output += "}"
        f = open("parameters.edn", mode='w')
        f.write(self.output)
        f.close()

    def start_libraries(self):
        # This method is intentionally empty as library initialization is not required for EDN emission.
        # The parent class Emit defines this as a hook method that subclasses can override if needed.
        pass

    def emit(self, g):
        for param in g.params:
            if not self.should_emit_param(param):
                continue
            output_dict = self._build_output_dict(param)
            self._process_bitmask(output_dict)
            self._process_values(output_dict)
            self._process_range(output_dict)
            self._process_increment(output_dict)
            self._apply_remapping(output_dict)
            
            name = output_dict["name"]
            self.output += "\"" + name + "\" " + edn_format.dumps(output_dict, keyword_keys=True)

    def _build_output_dict(self, param):
        """Build the initial output dictionary with lowercase keys and cleaned name."""
        output_dict = dict()
        # lowercase all keywords
        for key in param.__dict__.keys():
            output_dict[key.lower()] = param.__dict__[key]

        # strip off any leading sillyness on the param name
        split_name = param.__dict__["name"].split(":")
        if len(split_name) == 2:
            self.vehicle_name = split_name[0]
        name = param.__dict__["name"].split(":")[-1]
        output_dict["name"] = name

        # remove any keys we don't really care to share
        for key in self.remove_keys:
            output_dict.pop(key, None)
        for key in list(output_dict.keys()):
            if not self.should_emit_field(param, key):
                output_dict.pop(key, None)
        
        return output_dict

    def _process_bitmask(self, output_dict):
        """Rearrange bitmasks to be a vector with nil's if the bit doesn't have meaning."""
        if "bitmask" not in output_dict:
            return
        
        highest_set_bit = 0
        bits = []
        for bit in output_dict["bitmask"].split(","):
            bit_parts = bit.split(":")
            bit_number = int(bit_parts[0])
            bit_parts[0] = bit_number
            bits.append(bit_parts)
            if bit_number > highest_set_bit:
                highest_set_bit = bit_number
        
        output_bits = (highest_set_bit+1)*[None]
        for bit in bits:
            output_bits[bit[0]] = bit[1]
        output_dict["bitmask"] = output_bits

    def _process_values(self, output_dict):
        """Rearrange values into a float indexed map."""
        if "values" not in output_dict:
            return
        
        values = dict()
        for value in output_dict["values"].split(","):
            index, description = value.split(":")
            values[float(index)] = description
        output_dict["values"] = values

    def _process_range(self, output_dict):
        """Remap range to be a map of floats."""
        if "range" not in output_dict:
            return
        
        low, high = output_dict["range"].split()
        output_dict["range"] = {"low": float(low), "high": float(high)}

    def _process_increment(self, output_dict):
        """Remap the string to a float."""
        if "increment" not in output_dict:
            return
        
        output_dict["increment"] = float(output_dict["increment"])

    def _apply_remapping(self, output_dict):
        """Do any name changing desired."""
        for remap in self.explict_remap:
            output_dict[remap[1]] = output_dict.pop(remap[0])