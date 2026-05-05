#!/usr/bin/env python3

'''
AP_FLAKE8_CLEAN
'''

import argparse
import copy
import os
import re
import sys

import emit_html
import emit_rst
import emit_xml
import enum_parse

from enum_parse import EnumDocco

import emit_md

topdir = os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../../')
topdir = os.path.realpath(topdir)

# Regular expressions for finding message information in code comments
re_loggermessage = re.compile(r"@LoggerMessage\s*:\s*([\w,]+)", re.MULTILINE)
re_commentline = re.compile(r"\s*//")
re_description = re.compile(r"\s*//\s*@Description\s*:\s*(.*)")
re_url = re.compile(r"\s*//\s*@URL\s*:\s*(.*)")
re_field = re.compile(r"\s*//\s*@Field\s*:\s*(\w+):\s*(.*)")
re_fieldbits = re.compile(r"\s*//\s*@FieldBits\s*:\s*(\w+):\s*(.*)")
re_fieldbitmaskenum = re.compile(r"\s*//\s*@FieldBitmaskEnum\s*:\s*(\w+):\s*(.*)")
re_fieldvalueenum = re.compile(r"\s*//\s*@FieldValueEnum\s*:\s*(\w+):\s*(.*)")
re_vehicles = re.compile(r"\s*//\s*@Vehicles\s*:\s*(.*)")

# Regular expressions for finding message definitions in structure format
re_start_messagedef = re.compile(r"^\s*{?\s*LOG_[A-Z0-9_]+_[MSGTA]+[A-Z0-9_]*\s*,")
re_deffield = r'[\s\\]*"?([\w\-#?%]+)"?\s*'
re_full_messagedef = re.compile(r'\s*LOG_\w+\s*,\s*\w+\([^)]+\)[\s\\]*,' +
                                f'{re_deffield},{re_deffield},' +
                                r'[\s\\]*"?([\w,]+)"?[\s\\]*,' +
                                f'{re_deffield},{re_deffield}',
                                re.MULTILINE)
re_names_define = re.compile(r'#define\s+(\w+_LABELS)\s+"([\w,]+)"')
re_fmt_define = re.compile(r'#define\s+(\w+_FMT)\s+"([\w\-#?%]+)"')
re_units_define = re.compile(r'#define\s+(\w+_UNITS)\s+"([\w\-#?%]+)"')
re_mults_define = re.compile(r'#define\s+(\w+_MULTS)\s+"([\w\-#?%]+)"')

# Regular expressions for finding message definitions in Write calls
re_start_writecall = re.compile(r"\s*[AP:]*logger[\(\)]*.Write[StreamingCrcl]*\(")
re_writefield = r'\s*"([\w\-#?%,]+)"\s*'
re_full_writecall = re.compile(r'\s*[AP:]*logger[\(\)]*.Write[StreamingCrcl]*\(' +
                               f'{re_writefield},{re_writefield},{re_writefield},({re_writefield},{re_writefield})?',
                               re.MULTILINE)

# Regular expression for extracting unit and multipliers from structure
re_units_mults_struct = re.compile(r"^\s*{\s*'([\w\-#?%!/])',"+r'\s*"?([\w\-#?%./]*)"?\s*}')

# TODO: validate URLS actually return 200

# Lookup tables are populated by reading LogStructure.h
log_fmt_lookup = {}
log_units_lookup = {}
log_mult_lookup = {}

# Lookup table to convert multiplier to prefix
mult_prefix_lookup = {
    0: "",
    1: "",
    1e-1: "d", # deci-
    1e-2: "c", # centi-
    1e-3: "m", # milli-
    1e-6: "μ", # micro-
    1e-9: "n"  # nano-
}


class LoggerDocco(object):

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
        self.doccos = []
        self.emitters = [
            emit_html.HTMLEmitter(),
            emit_rst.RSTEmitter(),
            emit_xml.XMLEmitter(),
            emit_md.MDEmitter(),
        ]
        self.msg_fmts_list = {}
        self.msg_names_list = {}
        self.msg_units_list = {}
        self.msg_mults_list = {}

    class Docco(object):

        def __init__(self, name):
            self.name = name
            self.url = None
            if isinstance(name, list):
                self.description = [None] * len(name)
            else:
                self.description = None
            self.fields = {}
            self.fields_order = []
            self.vehicles = None
            self.bits_enums = []

        def add_name(self, name):
            # If self.name/description aren't lists, convert them
            if isinstance(self.name, str):
                self.name = [self.name]
                self.description = [self.description]
            # Replace any existing empty descriptions with empty strings
            self._replace_none_descriptions()
            # Extend the name and description lists
            self._extend_name_and_description(name)

        def _replace_none_descriptions(self):
            for i in range(0, len(self.description)):
                if self.description[i] is None:
                    self.description[i] = ""

        def _extend_name_and_description(self, name):
            if isinstance(name, list):
                self.name.extend(name)
                self.description.extend([None] * len(name))
            else:
                self.name.append(name)
                self.description.append(None)

        def set_description(self, desc):
            if isinstance(self.description, list):
                for i in range(0, len(self.description)):
                    if self.description[i] is None:
                        self.description[i] = desc
            else:
                self.description = desc

        def set_url(self, url):
            self.url = url

        def ensure_field(self, field):
            if field not in self.fields:
                self.fields[field] = {}
                self.fields_order.append(field)

        def set_field_description(self, field, description):
            if field in self.fields:
                raise ValueError("Already have field %s in %s" %
                                 (field, self.name))
            self.ensure_field(field)
            self.fields[field]["description"] = description

        def get_field_description(self, field):
            if field not in self.fields:
                return None
            return self.fields[field].get('description', None)

        def set_field_bits(self, field, bits):
            bits = bits.split(",")
            count = 0
            entries = []
            for bit in bits:
                entries.append(EnumDocco.EnumEntry(bit, 1 << count, None))
                count += 1
            bitmask_name = self.name + field
            self.bits_enums.append(EnumDocco.Enumeration(bitmask_name, entries))
            self.ensure_field(field)
            self.fields[field]["bitmaskenum"] = bitmask_name

        def set_fieldbitmaskenum(self, field, bits):
            self.ensure_field(field)
            self.fields[field]["bitmaskenum"] = bits

        def set_fieldvalueenum(self, field, bits):
            self.ensure_field(field)
            self.fields[field]["valueenum"] = bits

        def set_vehicles(self, vehicles):
            self.vehicles = vehicles

        def set_field_names(self, fields):
            ''' Check that the field ordering matches the defined fields '''
            fields = fields.split(",")
            # First check that the number of fields match
            if not self._validate_field_count(fields):
                sys.exit(1)
            # Now check that each field name matches
            if self._validate_field_names(fields):
                sys.exit(1)

        def _validate_field_count(self, fields):
            if len(fields) != len(self.fields_order):
                print(f"Error: Mismatch in number of fields in message {self.name}: ", file=sys.stderr, end='')
                print(f"{len(self.fields_order)} vs {len(fields)}", file=sys.stderr)
                return False
            return True

        def _validate_field_names(self, fields):
            err = False
            for idx in range(0, len(fields)):
                if fields[idx] != self.fields_order[idx]:
                    print(f"Error: Field order mismatch in log message {self.name}: ", file=sys.stderr, end='')
                    print(f"field={idx+1}: {fields[idx]} vs {self.fields_order[idx]}", file=sys.stderr)
                    err = True
            return err

        def set_fmts(self, fmts):
            # If no fields are defined, do nothing
            if len(self.fields_order) == 0:
                return
            # Make sure lengths match up
            if len(fmts) != len(self.fields_order):
                print(f"Number of fmts don't match fields: msg={self.name} fmts={fmts} num_fields={len(self.fields_order)} {self.fields_order}")  # noqa:E501
                return
            # Loop through the list
            self._apply_fmts_to_fields(fmts)

        def _apply_fmts_to_fields(self, fmts):
            for idx in range(0, len(fmts)):
                if fmts[idx] in log_fmt_lookup:
                    self.fields[self.fields_order[idx]]["fmt"] = log_fmt_lookup[fmts[idx]]
                else:
                    print(f"Unrecognised format character: {fmts[idx]} in message {self.name}")

        def set_units(self, units, mults):
            # If no fields are defined, do nothing
            if len(self.fields_order) == 0:
                return
            # Make sure lengths match up
            if len(units) != len(self.fields_order) or len(units) != len(mults):
                print(f"Number of units/mults/fields don't match: msg={self.name} units={units} mults={mults} num_fields={len(self.fields_order)}")  # noqa:E501
                return
            # Loop through the list
            self._apply_units_to_fields(units, mults)

        def _apply_units_to_fields(self, units, mults):
            for idx in range(0, len(units)):
                f = self.fields_order[idx]
                baseunit = self._get_base_unit(units[idx])
                if baseunit is None or baseunit == "":
                    continue
                mult_num = self._get_multiplier(mults[idx])
                if mult_num is None:
                    continue
                self._set_field_unit(f, baseunit, mult_num)

        def _get_base_unit(self, unit_char):
            if unit_char in log_units_lookup:
                return log_units_lookup[unit_char]
            else:
                print(f"Unrecognised units character: {unit_char} in message {self.name}")
                return None

        def _get_multiplier(self, mult_char):
            if mult_char in log_mult_lookup:
                mult = log_mult_lookup[mult_char]
                return float(mult)
            else:
                print(f"Unrecognised multiplier character: {mult_char} in message {self.name}")
                return None

        def _set_field_unit(self, field, baseunit, mult_num):
            # Check if the defined format for this field contains its own multiplier
            if 'fmt' in self.fields[field] and self.fields[field]['fmt'].endswith("* 100"):
                self.fields[field]["units"] = baseunit
            elif 'fmt' in self.fields[field] and "latitude/longitude" in self.fields[field]['fmt']:
                self.fields[field]["units"] = baseunit
            # Check if we have a defined prefix for this multiplier
            elif mult_num in mult_prefix_lookup:
                self.fields[field]["units"] = f"{mult_prefix_lookup[mult_num]}{baseunit}"
            # If all else fails, set the unit as the multiplier and base unit together
            else:
                mult = log_mult_lookup.get(str(mult_num), str(mult_num))
                self.fields[field]["units"] = f"{mult} {baseunit}"

    def populate_lookups(self):
        # Initialise the lookup tables
        # Read the contents of the LogStructure.h file
        structfile = os.path.join(topdir, "libraries", "AP_Logger", "LogStructure.h")
        with open(structfile) as f:
            lines = f.readlines()
            f.close()
        # Initialise current section to none
        section = "none"
        # Loop through the lines in the file
        for line in lines:
            section = self._update_section(line, section)
            self._process_line_by_section(line, section)

    def _update_section(self, line, current_section):
        if line.startswith("Format characters"):
            return "fmt"
        elif line.startswith("const struct UnitStructure"):
            return "units"
        elif line.startswith("const struct MultiplierStructure"):
            return "mult"
        return current_section

    def _process_line_by_section(self, line, section):
        if section == "fmt":
            self._process_fmt_line(line)
        elif section in ["units", "mult"]:
            self._process_units_mult_line(line, section)

    def _process_fmt_line(self, line):
        if "*/" in line:
            return
        parts = line.split(":")
        if len(parts) >= 2:
            log_fmt_lookup[parts[0].strip()] = parts[1].strip()

    def _process_units_mult_line(self, line, section):
        if "};" in line:
            return
        u = re_units_mults_struct.search(line)
        if u is not None:
            if section == "units":
                log_units_lookup[u.group(1)] = u.group(2)
            elif section == "mult":
                log_mult_lookup[u.group(1)] = u.group(2)

    def search_for_files(self, dirs_to_search):
        _next = []
        for _dir in dirs_to_search:
            _dir = os.path.join(topdir, _dir)
            for entry in os.listdir(_dir):
                filepath = os.path.join(_dir, entry)
                if os.path.isdir(filepath):
                    _next.append(filepath)
                    continue
                (name, extension) = os.path.splitext(filepath)
                if extension not in [".cpp", ".h"]:
                    continue
                self.files.append(filepath)
        if len(_next):
            self.search_for_files(_next)

    def parse_messagedef(self, messagedef):
        # Merge concatenated strings and remove comments
        messagedef = re.sub(r'"\s+"', '', messagedef)
        messagedef = re.sub(r'//[^\n]*', '', messagedef)
        # Extract details from a structure definition
        if self._parse_structure_definition(messagedef):
            return
        # Extract details from a WriteStreaming call
        if self._parse_write_call(messagedef):
            return
        # Didn't parse
        # print(f"Unable to parse: {messagedef}")

    def _parse_structure_definition(self, messagedef):
        d = re_full_messagedef.search(messagedef)
        if d is not None:
            self.msg_fmts_list[d.group(1)] = d.group(2)
            self.msg_names_list[d.group(1)] = d.group(3)
            self.msg_units_list[d.group(1)] = d.group(4)
            self.msg_mults_list[d.group(1)] = d.group(5)
            return True
        return False

    def _parse_write_call(self, messagedef):
        d = re_full_writecall.search(messagedef)
        if d is not None:
            if d.group(1) in self.msg_fmts_list:
                return True
            if d.group(5) is None:
                self.msg_names_list[d.group(1)] = d.group(2)
                self.msg_fmts_list[d.group(1)] = d.group(3)
            else:
                self.msg_names_list[d.group(1)] = d.group(2)
                self.msg_fmts_list[d.group(1)] = d.group(6)
                self.msg_units_list[d.group(1)] = d.group(3)
                self.msg_mults_list[d.group(1)] = d.group(5)
            return True
        return False

    def search_messagedef_start(self, line, prevmessagedef=""):
        # Look for the start of a structure definition
        d = re_start_messagedef.search(line)
        if d is not None:
            messagedef = line
            if "}" in line:
                self.parse_messagedef(messagedef)
                return ""
            else:
                return messagedef
        # Look for a new call to WriteStreaming
        d = re_start_writecall.search(line)
        if d is not None:
            messagedef = line
            if ";" in line:
                self.parse_messagedef(messagedef)
                return ""
            else:
                return messagedef
        # If we didn't find a new one, continue with any previous state
        return prevmessagedef

    def parse_file(self, filepath):
        with open(filepath) as f:
            # print("Opened (%s)" % filepath)
            lines = f.readlines()
            f.close()

        def debug(x):
            pass
        #        if filepath == "/home/pbarker/rc/ardupilot/libraries/AP_HAL/AnalogIn.h":
        #            debug = print
        state_outside = "outside"
        state_inside = "inside"
        messagedef = ""
        state = state_outside
        docco = None
        for line in lines:
            debug(f"{state}: {line}")
            messagedef = self._handle_messagedef_continuation(line, messagedef)
            
            if state == state_outside:
                state, docco, messagedef = self._process_outside_state(line, messagedef)
            elif state == state_inside:
                state, messagedef = self._process_inside_state(line, docco, messagedef)

    def _handle_messagedef_continuation(self, line, messagedef):
        if messagedef:
            messagedef = messagedef + line
            if "}" in line or ";" in line:
                self.parse_messagedef(messagedef)
                return ""
        return messagedef

    def _process_outside_state(self, line, messagedef):
        # Check for start of a message definition
        messagedef = self.search_messagedef_start(line, messagedef)

        # Check for fmt/unit/mult #define
        self._check_for_defines(line)

        # Check for the @LoggerMessage tag indicating the start of the docco block
        m = re_loggermessage.search(line)
        if m is None:
            return "outside", None, messagedef
        
        name = m.group(1)
        if "," in name:
            name = name.split(",")
        docco = LoggerDocco.Docco(name)
        return "inside", docco, messagedef

    def _check_for_defines(self, line):
        u = re_names_define.search(line)
        if u is not None:
            self.msg_names_list[u.group(1)] = u.group(2)
        u = re_fmt_define.search(line)
        if u is not None:
            self.msg_fmts_list[u.group(1)] = u.group(2)
        u = re_units_define.search(line)
        if u is not None:
            self.msg_units_list[u.group(1)] = u.group(2)
        u = re_mults_define.search(line)
        if u is not None:
            self.msg_mults_list[u.group(1)] = u.group(2)

    def _process_inside_state(self, line, docco, messagedef):
        # If this line is not a comment, then this is the end of the docco block
        if not re_commentline.match(line):
            if docco.vehicles is None or self.vehicle in docco.vehicles:
                self.finalise_docco(docco)
            messagedef = self.search_messagedef_start(line)
            return "outside", messagedef
        
        # Check for an multiple @LoggerMessage lines in this docco block
        if self._handle_additional_loggermessage(line, docco):
            return "inside", messagedef
        
        # Find and extract data from the various docco fields
        if self._handle_docco_fields(line, docco):
            return "inside", messagedef
        
        print("Unknown field (%s)" % str(line))
        sys.exit(1)

    def _handle_additional_loggermessage(self, line, docco):
        m = re_loggermessage.search(line)
        if m is not None:
            name = m.group(1)
            if "," in name:
                name = name.split(",")
            docco.add_name(name)
            return True
        return False

    def _handle_docco_fields(self, line, docco):
        m = re_description.match(line)
        if m is not None:
            docco.set_description(m.group(1))
            return True
        m = re_url.match(line)
        if m is not None:
            docco.set_url(m.group(1))
            return True
        m = re_field.match(line)
        if m is not None:
            docco.set_field_description(m.group(1), m.group(2))
            return True
        m = re_fieldbits.match(line)
        if m is not None:
            docco.set_field_bits(m.group(1), m.group(2))
            return True
        m = re_fieldbitmaskenum.match(line)
        if m is not None:
            docco.set_fieldbitmaskenum(m.group(1), m.group(2))
            return True
        m = re_fieldvalueenum.match(line)
        if m is not None:
            docco.set_fieldvalueenum(m.group(1), m.group(2))
            return True
        m = re_vehicles.match(line)
        if m is not None:
            docco.set_vehicles([x.strip() for x in m.group(1).split(',')])
            return True
        return False

    def parse_files(self):
        for _file in self.files:
            self.parse_file(_file)

    def emit_output(self):
        # expand things like PIDR,PIDQ,PIDA into multiple doccos
        new_doccos = self._expand_doccos()
        new_doccos = sorted(new_doccos, key=lambda x : x.name)

        # Try to attach the formats/units/multipliers
        self._attach_formats_and_units(new_doccos)

        # every field must have a description.  Things like
        # FieldBitmaskEnum can create the field object but not fill
        # description in.
        self._validate_field_descriptions(new_doccos)

        enums_by_name = {}
        for enum in self.enumerations:
            enums_by_name[enum.name] = enum
        for emitter in self.emitters:
            emitter.emit(new_doccos, enums_by_name)

    def _expand_doccos(self):
        new_doccos = []
        for docco in self.doccos:
            if isinstance(docco.name, list):
                for name, desc in zip(docco.name, docco.description):
                    tmpdocco = copy.copy(docco)
                    tmpdocco.name = name
                    tmpdocco.description = desc
                    new_doccos.append(tmpdocco)
            else:
                new_doccos.append(docco)
        return new_doccos

    def _attach_formats_and_units(self, doccos):
        for docco in doccos:
            self._attach_field_names(docco)
            self._attach_formats(docco)
            self._attach_units_and_mults(docco)

    def _attach_field_names(self, docco):
        if docco.name in self.msg_names_list:
            field_names = self.msg_names_list[docco.name]
            if "LABELS" in field_names and field_names in self.msg_names_list:
                field_names = self.msg_names_list[field_names]
            docco.set_field_names(field_names)
        else:
            print(f"No field names found for message {docco.name}")

    def _attach_formats(self, docco):
        if docco.name in self.msg_fmts_list:
            fmts = self.msg_fmts_list[docco.name]
            if "FMT" in fmts and fmts in self.msg_fmts_list:
                fmts = self.msg_fmts_list[fmts]
            docco.set_fmts(fmts)
        else:
            print(f"No formats found for message {docco.name}")

    def _attach_units_and_mults(self, docco):
        units = self._get_units_for_docco(docco)
        mults = self._get_mults_for_docco(docco)
        
        if units is not None and mults is not None:
            docco.set_units(units, mults)
        elif units is not None or mults is not None:
            print(f"Cannot find matching units/mults for message {docco.name}")

    def _get_units_for_docco(self, docco):
        if docco.name not in self.msg_units_list:
            return None
        units = self.msg_units_list[docco.name]
        if "UNITS" in units and units in self.msg_units_list:
            return self.msg_units_list[units]
        return units

    def _get_mults_for_docco(self, docco):
        if docco.name not in self.msg_mults_list:
            return None
        mults = self.msg_mults_list[docco.name]
        if "MULTS" in mults and mults in self.msg_mults_list:
            return self.msg_mults_list[mults]
        return mults

    def _validate_field_descriptions(self, doccos):
        for docco in doccos:
            for field in docco.fields:
                if docco.get_field_description(field) is None:
                    raise ValueError(f"{docco.name}.{field} missing description")

    def run(self):
        self.populate_lookups()
        self.enumerations = enum_parse.EnumDocco(self.vehicle).get_enumerations()
        self.files = []
        self.search_for_files([self.vehicle_map[self.vehicle], "libraries"])
        self.parse_files()
        self.emit_output()

    def finalise_docco(self, docco):
        self.doccos.append(docco)
        self.enumerations += docco.bits_enums


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Parse parameters.")
    parser.add_argument("-v", "--verbose", dest='verbose', action='store_true', default=False, help="show debugging output")
    parser.add_argument("--vehicle", required=True, help="Vehicle type to generate for")

    args = parser.parse_args()

    s = LoggerDocco(args.vehicle)

    if args.vehicle not in s.vehicle_map:
        print("Invalid vehicle (choose from: %s)" % str(s.vehicle_map.keys()))
        sys.exit(1)

    s.run()