#!/usr/bin/env python3

# flake8: noqa

import re
from param import known_param_fields, known_units
from emit import Emit
try:
    from cgi import escape as cescape
except Exception:
    from html import escape as cescape


# Emit docs in a RST format
class RSTEmit(Emit):
    # Constant for duplicated literal
    MULTILINE_CELL_VALUE = "CD\nEF"
    
    def blurb(self):
        return """This is a complete list of the parameters which can be set (e.g. via the MAVLink protocol) to control vehicle behaviour. They are stored in persistent storage on the vehicle.

This list is automatically generated from the latest ardupilot source code, and so may contain parameters which are not yet in the stable released versions of the code.
""" # noqa

    def toolname(self):
        return "Tools/autotest/param_metadata/param_parse.py"

    def output_fname(self):
        return 'Parameters.rst'

    def __init__(self, *args, **kwargs):
        Emit.__init__(self, *args, **kwargs)
        self.f = open(self.output_fname(), mode='w')
        self.spacer = re.compile("^", re.MULTILINE)
        self.rstescape = re.compile("([^a-zA-Z0-9\n 	])")
        self.emitted_sitl_heading = False
        parameterlisttype = "Complete Parameter List"
        parameterlisttype += "\n" + "=" * len(parameterlisttype)
        self.preamble = """.. Dynamically generated list of documented parameters
.. This page was generated using {toolname}

.. DO NOT EDIT


.. _parameters:

{parameterlisttype}

{blurb}

""".format(blurb=self.escape(self.blurb()),
           parameterlisttype=parameterlisttype,
           toolname=self.escape(self.toolname()))
        self.t = ''

    def escape(self, s):
        ret = re.sub(self.rstescape, r"\\\g<1>", s)
        return ret

    def close(self):
        self.f.write(self.preamble)
        self.f.write(self.t)
        self.f.close()

    def start_libraries(self):
        # This method is intentionally empty as it serves as a hook for subclasses
        # or future implementations. The base class Emit may call this method,
        # but RSTEmit does not require any library initialization.
        pass

    def tablify_row(self, rowheading, row, widths, height):
        joiner = "|"

        row_lines = [x.split("\n") for x in row]
        for row_line in row_lines:
            row_line.extend([""] * (height - len(row_line)))
        if rowheading is not None:
            rowheading_lines = rowheading.split("\n")
            rowheading_lines.extend([""] * (height - len(rowheading_lines)))

        out_lines = []
        for i in range(0, height):
            out_line = ""
            if rowheading is not None:
                rowheading_line = rowheading_lines[i]
                out_line += joiner + " " + rowheading_line + " " * (widths[0] - len(rowheading_line) - 1)
                joiner = "#"
            j = 0
            for item in row_lines:
                widthnum = j
                if rowheading is not None:
                    widthnum += 1
                line = item[i]
                out_line += joiner + " " + line + " " * (widths[widthnum] - len(line) - 1)
                joiner = "|"
                j += 1
            out_line += "|"
            out_lines.append(out_line)
        return "\n".join(out_lines)

    def tablify_longest_row_length(self, rows, rowheadings, headings):
        check_width_rows = rows[:]
        if headings is not None:
            check_width_rows.append(headings)
        longest_row_length = 0
        for row in check_width_rows:
            if len(row) > longest_row_length:
                longest_row_length = len(row)
        if rowheadings is not None:
            longest_row_length += 1
        return longest_row_length

    def longest_line_in_string(self, string):
        longest = 0
        for line in string.split("\n"):
            if len(line) > longest:
                longest = len(line)
        return longest

    def tablify_calc_row_widths_heights(self, rows, rowheadings, headings):
        rows_to_check = []
        if headings is not None:
            rows_to_check.append(headings)
        rows_to_check.extend(rows[:])

        heights = [0] * len(rows_to_check)

        longest_row_length = self.tablify_longest_row_length(rows, rowheadings, headings)
        widths = [0] * longest_row_length

        all_rowheadings = []
        if rowheadings is not None:
            if headings is not None:
                all_rowheadings.append("")
            all_rowheadings.extend(rowheadings)

        for rownum in range(0, len(rows_to_check)):
            row = rows_to_check[rownum]
            values_to_check = []
            if rowheadings is not None:
                values_to_check.append(all_rowheadings[rownum])
            values_to_check.extend(row[:])
            colnum = 0
            for value in values_to_check:
                height = len(value.split("\n"))
                if height > heights[rownum]:
                    heights[rownum] = height
                longest_line = self.longest_line_in_string(value)
                width = longest_line + 2  # +2 for leading/trailing ws
                if width > widths[colnum]:
                    widths[colnum] = width
                colnum += 1
        return (widths, heights)

    def tablify(self, rows, headings=None, rowheadings=None):

        (widths, heights) = self.tablify_calc_row_widths_heights(rows, rowheadings, headings)

        # create dividing lines
        bar = ""
        heading_bar = ""
        for width in widths:
            bar += "+"
            heading_bar += "+"
            bar += "-" * width
            heading_bar += "=" * width
        bar += "+"
        heading_bar += "+"

        # create table
        ret = bar + "\n"
        if headings is not None:
            rowheading = None
            if rowheadings is not None:
                rowheading = ""
            ret += self.tablify_row(rowheading, headings, widths, heights[0]) + "\n"
            ret += heading_bar + "\n"
        for i in range(0, len(rows)):
            rowheading = None
            height = i
            if rowheadings is not None:
                rowheading = rowheadings[i]
            if headings is not None:
                height += 1
            ret += self.tablify_row(rowheading, rows[i], widths, heights[height]) + "\n"
            ret += bar + "\n"

        return ret

    def render_prog_values_field(self, render_info, param, field):
        values = (param.__dict__[field]).split(',')
        rows = []
        for value in values:
            v = [x.strip() for x in value.split(':')]
            rows.append(v)
        return self.tablify(rows, headings=render_info["headings"])

    def render_table_headings(self, ret, row, headings, field_table_info, field, param):
        row.append(self.render_prog_values_field(field_table_info[field], param, field))
        return ''

    def _should_emit_heading(self, g):
        """Determine if heading should be emitted for parameter group."""
        if g.reference.startswith("SIM_"):
            if self.emitted_sitl_heading:
                return False
            self.emitted_sitl_heading = True
        return True

    def _get_group_info(self, g):
        """Get tag and reference for parameter group."""
        if g.reference.startswith("SIM_"):
            tag = "Simulation Parameters"
            reference = "parameters_sim"
        else:
            tag = '%s Parameters' % self.escape(g.reference)
            reference = "parameters_" + g.reference
        return tag, reference

    def _format_heading(self, tag, reference):
        """Format the heading section for a parameter group."""
        return """

.. _{reference}:

{tag}
{underline}
""".format(tag=tag, underline="-" * len(tag), reference=reference)

    def _get_param_tag_and_reference(self, param):
        """Get tag and reference for a parameter."""
        param_path = getattr(param, 'path', '')
        name = param.name.split(':')[-1]
        tag_param_path = ' (%s)' % param_path if param_path else ''
        tag = '%s%s: %s' % (self.escape(name), self.escape(tag_param_path), self.escape(param.DisplayName),)
        tag = tag.strip()
        
        reference = param.name.split(":")[-1]
        if param_path:
            reference += '__' + param_path
        
        return tag, reference

    def _format_param_header(self, tag, reference):
        """Format the header section for a parameter."""
        return """

.. _{reference}:

{tag}
{tag_underline}
""".format(tag=tag, tag_underline='~' * len(tag), reference=reference)

    def _add_param_notes(self, param):
        """Add notes for advanced users and reboot requirements."""
        notes = ""
        d = param.__dict__
        
        if d.get('User', None) == 'Advanced':
            notes += '\n| *Note: This parameter is for advanced users*'
        
        if d.get('RebootRequired', None) == 'True':
            notes += '\n| *Note: Reboot required after change*'
        elif 'RebootRequired' in d and d.get('RebootRequired') != 'True':
            raise Exception("Bad RebootRequired metadata tag value for {} in {}".format(
                d.get('name'), d.get('real_path')))
        
        return notes

    def _process_param_field(self, param, field, field_table_info, row):
        """Process a single parameter field and add to row."""
        if field in field_table_info and Emit.prog_values_field.match(param.__dict__[field]):
            row.append(self.render_prog_values_field(field_table_info[field], param, field))
        elif field == "Range":
            (param_min, param_max) = (param.__dict__[field]).split(' ')
            row.append("%s to %s" % (param_min, param_max,))
        elif field == 'Units':
            abbreviated_units = param.__dict__[field]
            if abbreviated_units != '':
                units = known_units[abbreviated_units]
                row.append(cescape(units))
        else:
            row.append(cescape(param.__dict__[field]))

    def _build_param_table(self, param, field_table_info):
        """Build the parameter table with headings and rows."""
        headings = []
        row = []
        excluded_fields = ['name', 'DisplayName', 'Description', 'User', 'SortValues', 'RebootRequired']
        
        for field in sorted(param.__dict__.keys()):
            if not self.should_emit_field(param, field):
                continue
            if field not in excluded_fields and field in known_param_fields:
                headings.append(field)
                self._process_param_field(param, field, field_table_info, row)
        
        if len(row):
            return "\n\n" + self.tablify([row], headings=headings) + "\n\n"
        return ""

    def emit(self, g):
        field_table_info = {
            "Values": {
                "headings": ['Value', 'Meaning'],
            },
            "Bitmask": {
                "headings": ['Bit', 'Meaning'],
            },
        }

        ret = ""
        do_emit_heading = self._should_emit_heading(g)
        
        if do_emit_heading:
            tag, reference = self._get_group_info(g)
            ret = self._format_heading(tag, reference)

        for param in g.params:
            if not self.should_emit_param(param):
                continue
            if not hasattr(param, 'DisplayName') or not hasattr(param, 'Description'):
                continue

            tag, reference = self._get_param_tag_and_reference(param)
            ret += self._format_param_header(tag, reference)
            ret += self._add_param_notes(param)
            ret += "\n\n%s\n" % self.escape(param.Description)
            ret += self._build_param_table(param, field_table_info)
        
        self.t += ret + "\n"


def table_test():
    e = RSTEmit()
    print("Test 1")
    print(e.tablify([["A", "B"], ["C", "D"]]))

    print("Test 2")
    print(e.tablify([["A", "B"], ["CD\nE", "FG"]]))

    print("Test 3")
    print(e.tablify([["A", "B"], [RSTEmit.MULTILINE_CELL_VALUE, "GH"]], rowheadings=["r1", "row2"]))

    print("Test 4")
    print(e.tablify([["A", "B"], [RSTEmit.MULTILINE_CELL_VALUE, "GH"]], headings=["c1", "col2"]))

    print("Test 5")
    print(e.tablify([["A", "B"], [RSTEmit.MULTILINE_CELL_VALUE, "GH"]], headings=["c1", "col2"], rowheadings=["r1", "row2"]))


if __name__ == '__main__':
    table_test()