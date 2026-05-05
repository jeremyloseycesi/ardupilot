#!/usr/bin/env python3

'''
AP_FLAKE8_CLEAN
'''

import argparse
import os
import re
import sys

topdir = os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../../')
topdir = os.path.realpath(topdir)


class EnumDocco(object):

    vehicle_map = {
        "Rover": "Rover",
        "Sub": "ArduSub",
        "Copter": "ArduCopter",
        "Plane": "ArduPlane",
        "Tracker": "AntennaTracker",
        "Blimp": "Blimp",
    }

    def __init__(self, vehicle):
        self.vehicle = vehicle
        self.enumerations = []

    class EnumEntry(object):
        def __init__(self, name, value, comment):
            self.name = name
            self.value = value
            self.comment = comment

    def _try_match_simple_enum(self, line):
        """Match simple enum entries with optional comments."""
        # Match:  "            FRED,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+)\s*,? *(?://[/>]* *(.*) *)?$", line)
        if m is not None:
            return (m.group(1), None, m.group(2))

        # Match:  "            FRED,  /* optional comment */"
        m = re.match(r"\s*([A-Z0-9_a-z]+)\s*,? *(?:/[*] *(.*) *[*]/ *)?$", line)
        if m is not None:
            return (m.group(1), None, m.group(2))
        
        return None

    def _try_match_valued_enum(self, line):
        """Match enum entries with explicit values."""
        # Match:  "            FRED  = 17,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+)\s*=\s*([-0-9]+)\s*,?(?:\s*//[/<]*\s*(.*) *)?$",
                     line)
        if m is not None:
            return (m.group(1), m.group(2), m.group(3))

        # Match:  "            FRED  = 17,  /* optional comment */"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *([-0-9]+) *,?(?: */* *(.*) *)? *[*]/ *$",
                     line)
        if m is not None:
            return (m.group(1), m.group(2), m.group(3))
        
        return None

    def _try_match_bitshift_enum(self, line):
        """Match enum entries with bit shift values."""
        # Match:  "            FRED  = 1U<<0,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *[(]?1U? *[<][<] *(\d+)(?:, *// *(.*) *)?",
                     line)
        if m is not None:
            return (m.group(1), 1 << int(m.group(2)), m.group(3))

        # Match:  "            FRED  = 3U<<0,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *[(]?3U? *[<][<] *(\d+)(?:, *// *(.*) *)?",
                     line)
        if m is not None:
            return (m.group(1), 1 << int(m.group(2)), m.group(3))
        
        return None

    def _try_match_hex_enum(self, line):
        """Match enum entries with hexadecimal values."""
        # Match:  "            FRED  = 0xabc,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *(?:0[xX]([0-9A-Fa-f]+))(?:, *// *(.*) *)?",
                     line)
        if m is not None:
            return (m.group(1), int(m.group(2), 16), m.group(3))
        
        return None

    def _try_match_discarded(self, line):
        """Match lines we understand but can't process."""
        # Match:  "            FRED  = 17,  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *(\w+) *,?(?: *// *(.*) *)?$",
                     line)
        if m is not None:
            return (None, None, None)
        
        # Match:  "            FRED  = FOO(17),  // optional comment"
        m = re.match(r"\s*([A-Z0-9_a-z]+) *= *(\w+) *\\( *(\w+) *\\) *,?(?: *// *(.*) *)?$",
                     line)
        if m is not None:
            return (None, None, None)

        # Match:  "#define FRED 1  // optional comment"
        m = re.match(r"#define\s*([A-Z0-9_a-z]+)\s+(-?\d+) *(// *(.*) *)?$", line)
        if m is not None:
            return (m.group(1), m.group(2), m.group(4))
        
        return None

    def match_enum_line(self, line):
        # attempts to extract name, value and comment from line.
        
        result = self._try_match_simple_enum(line)
        if result is not None:
            return result
        
        result = self._try_match_valued_enum(line)
        if result is not None:
            return result
        
        result = self._try_match_bitshift_enum(line)
        if result is not None:
            return result
        
        result = self._try_match_hex_enum(line)
        if result is not None:
            return result
        
        result = self._try_match_discarded(line)
        if result is not None:
            return result

        raise ValueError("Failed to match (%s)" % line)

    def _should_skip_line(self, line):
        """Check if line should be skipped during parsing."""
        # Skip single-line comments - unless they contain LoggerEnum tags
        if re.match(r"\s*//.*", line) and "LoggerEnum" not in line:
            return True
        return False

    def _handle_multiline_comment(self, f, line):
        """Skip multi-line comments."""
        if re.match(r"\s*/\*.*", line):
            while "*/" not in line:
                line = f.readline()
            return True
        return False

    def _try_parse_class_or_namespace(self, line):
        """Parse class or namespace declarations."""
        if re.match("class .*;", line) is not None:
            # forward-declaration of a class
            return None, True
        
        m = re.match(r"class *([:\w]+)", line)
        if m is not None:
            return m.group(1), True
        
        m = re.match(r"namespace *(\w+)", line)
        if m is not None:
            return m.group(1), True
        
        return None, False

    def _try_parse_oneline_enum(self, line):
        """Parse single-line enum declarations."""
        m = re.match(r".*enum\s*(class)? *([\w]+)\s*(?::.*_t)? *{(.*)};", line)
        if m is None:
            return None
        
        enum_name = m.group(2)
        entries_string = m.group(3)
        entry_names = [x.strip() for x in entries_string.split(",")]
        count = 0
        entries = []
        for entry in entry_names:
            entries.append(EnumDocco.EnumEntry(enum_name, count, None))
            count += 1
        return EnumDocco.Enumeration(enum_name, entries)

    def _try_parse_multiline_enum_start(self, line):
        """Parse start of multi-line enum declarations."""
        m = re.match(r".*enum\s*(class)? *([\w]+)\s*(?::.*_t)? *{", line)
        if m is not None:
            return m.group(2), True
        
        # // @LoggerEnum: NAME  -  can be used around for #define sets
        m = re.match(r".*@LoggerEnum: *([\w:]+)", line)
        if m is not None:
            return m.group(1), True
        
        return None, False

    def _is_enum_end(self, line):
        """Check if line marks end of enum."""
        return re.match(r".*}\s*\w*(\s*=\s*[\w:]+)?;", line) or "@LoggerEnumEnd" in line

    def _should_skip_inside_line(self, line):
        """Check if line should be skipped when inside enum."""
        patterns = [
            r"\s*enum.*$",
            r"\s*$",
            r"#if",
            r"#endif",
            r"#else"
        ]
        return any(re.match(pattern, line) for pattern in patterns)

    def _process_enum_entry(self, line, last_value):
        """Process a single enum entry line."""
        (name, value, comment) = self.match_enum_line(line)
        if name is None:
            return None, last_value, True
        
        if value is None:
            if last_value is None:
                value = 0
                last_value = 0
            else:
                last_value += 1
                value = last_value
        else:
            value = int(value)
            last_value = value
        
        entry = EnumDocco.EnumEntry(name, value, comment)
        return entry, last_value, False

    def enumerations_from_file(self, source_file):
        def debug(x):
            pass
        
        state_outside = "outside"
        state_inside = "inside"
        state = state_outside

        enumerations = []
        with open(source_file) as f:
            enum_name = None
            in_class = None
            entries = []
            last_value = None
            skip_enumeration = False
            
            while True:
                line = f.readline()
                if line == "":
                    break
                line = line.rstrip()
                
                if self._should_skip_line(line):
                    continue
                
                if self._handle_multiline_comment(f, line):
                    continue
                
                if state == state_outside:
                    # Try to parse class or namespace
                    class_name, handled = self._try_parse_class_or_namespace(line)
                    if handled:
                        if class_name:
                            in_class = class_name
                        continue
                    
                    # Try to parse one-line enum
                    one_line_enum = self._try_parse_oneline_enum(line)
                    if one_line_enum:
                        debug("ol: %s: %s" % (source_file, one_line_enum.name))
                        enumerations.append(one_line_enum)
                        continue
                    
                    # Try to parse multi-line enum start
                    enum_name, started = self._try_parse_multiline_enum_start(line)
                    if started:
                        debug("%s: %s" % (source_file, enum_name))
                        entries = []
                        last_value = None
                        state = state_inside
                        skip_enumeration = False
                        continue
                    
                    continue
                
                if state == state_inside:
                    if self._should_skip_inside_line(line):
                        continue
                    
                    if self._is_enum_end(line):
                        # potential end of enumeration
                        if not skip_enumeration:
                            if enum_name is None:
                                raise Exception("WT??")
                            if in_class is not None:
                                enum_name = "::".join([in_class, enum_name])
                            new_enumeration = EnumDocco.Enumeration(enum_name, entries)
                            enumerations.append(new_enumeration)
                        state = state_outside
                        continue
                    
                    entry, last_value, should_skip = self._process_enum_entry(line, last_value)
                    if should_skip:
                        skip_enumeration = True
                        continue
                    
                    debug(" name=(%s) value=(%s) comment=(%s)\n" % (entry.name, entry.value, entry.comment))
                    entries.append(entry)
        
        return enumerations

    class Enumeration(object):

        def __init__(self, name, entries):
            # print("creating enum %s" % name)
            self.name = name
            self.entries = entries

        def __str__(self):
            return f"EnumDocco.Enumeration: {self.name} [{len(self.entries)} entries]"

    def _should_skip_directory(self, _dir):
        """Check if directory should be skipped."""
        skip_patterns = ["AP_Scripting/lua", "modules", "examples"]
        return any(pattern in _dir for pattern in skip_patterns)

    def _should_skip_file(self, filepath):
        """Check if file should be skipped."""
        skip_files = [
            "libraries/AP_HAL/utility/getopt_cpp.h",
            "libraries/AP_IOMCU/iofirmware/iofirmware.cpp",
            "libraries/AP_GPS/AP_GPS_UBLOX_CFG_Keys.h",
            "libraries/AP_GPS/AP_GPS_UBLOX_CFGv2.cpp",
            "libraries/AP_GPS/AP_GPS_UBLOX_CFGv2.h"
        ]
        return any(filepath.endswith(skip_file) for skip_file in skip_files)

    def search_for_files(self, dirs_to_search):
        _next = []
        for _dir in dirs_to_search:
            if self._should_skip_directory(_dir):
                continue
            
            for entry in os.listdir(_dir):
                filepath = os.path.join(_dir, entry)
                if os.path.isdir(filepath):
                    _next.append(filepath)
                    continue
                
                (name, extension) = os.path.splitext(filepath)
                if extension not in [".cpp", ".h"]:
                    continue
                
                if self._should_skip_file(filepath):
                    continue
                
                self.files.append(filepath)
        
        if len(_next):
            self.search_for_files(_next)

    def parse_files(self):
        for _file in self.files:
            self.enumerations.extend(self.enumerations_from_file(_file))

    def get_enumerations(self):
        self.files = []
        self.search_for_files([os.path.join(topdir, x) for x in [
            self.vehicle_map[self.vehicle],
            "libraries"]])
        self.parse_files()
        return self.enumerations

    def run(self):
        self.get_enumerations()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Parse parameters.")
    parser.add_argument("-v", "--verbose", dest='verbose', action='store_true', default=False, help="show debugging output")
    parser.add_argument("--vehicle", required=True, help="Vehicle type to generate for")

    args = parser.parse_args()

    s = EnumDocco(args.vehicle)

    if args.vehicle not in s.vehicle_map:
        print("Invalid vehicle (choose from: %s)" % str(s.vehicle_map.keys()))
        sys.exit(1)

    s.run()

    if args.verbose:
        for e in s.enumerations:
            print(e)