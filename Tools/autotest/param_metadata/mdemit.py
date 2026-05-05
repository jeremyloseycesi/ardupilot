# flake8: noqa

"""
Emit parameter documentation in markdown format
"""

from param import known_param_fields
from emit import Emit
import re
import os

# Parameter groups disabled at compile time (Vehicle-specific)
sub_blacklist = ['AVOID_', 'CIRCLE_', 'FLOW', 'MIS_', 'PRX', 'RALLY_', 'RCMAP_', 'RPM', 'TERRAIN_', 'WP_']

# Parameter groups with redundant information (ie RCn_, SERVOn_)
# We can keep the documentation concise by only documenting these once
nparams = ['RCn_', 'SERVOn_', 'SRn_', 'BTNn_']

class MDEmit(Emit):

    def __init__(self, *args, **kwargs):
        Emit.__init__(self, *args, **kwargs)
        fname = 'Parameters.md'
        self.nparams = []
        self.f = open(fname, mode='w')

        self.blacklist = None
        
        # Flag to generate navigation header for BlueRobotics' ArduSub docs
        if os.getenv('BRDOC') is not None:
            self.header = """---\nlayout: default\ntitle: "Parameters"\npermalink: /parameters/\nnav:"""
        
        self.preamble = """\nThis is a complete list of the parameters which can be set via the MAVLink protocol in the EEPROM of your autopilot to control vehicle behaviour. This list is automatically generated from the latest ardupilot source code, and so may contain parameters which are not yet in the stable released versions of the code. Some parameters may only be available for developers, and are enabled at compile-time."""
        self.t = ''

    def close(self):
        # Write navigation header for BlueRobotics' ArduSub docs
        if os.getenv('BRDOC') is not None:
            self.f.write(self.header)
            self.f.write('\n---\n')
            
        self.f.write(self.preamble)
        self.f.write(self.t)
        self.f.close()

    def start_libraries(self):
        # This method is intentionally empty as library handling is not required for markdown emission.
        # The base class defines this as part of the emission interface, but markdown output
        # does not need special processing when starting library documentation sections.
        pass

    def _should_skip_group(self, g):
        """Check if parameter group should be skipped based on blacklist."""
        if g.reference == 'ArduSub':
            self.blacklist = sub_blacklist
        
        if self.blacklist is not None and g.reference in self.blacklist:
            return True
        return False

    def _get_param_name_and_flag(self, g):
        """Get parameter name and check if it's a redundant group (nparam)."""
        pname = g.reference
        nparam = False
        
        # Check to see this is a parameter group with redundant information
        rename = re.sub(r'\d+', 'n', g.reference)
        if rename in nparams:
            if rename in self.nparams:
                return None, None  # Skip this group
            else:
                self.nparams.append(rename)
                pname = rename
                nparam = True
        
        return pname, nparam

    def _create_group_header(self, pname):
        """Create markdown header for parameter group."""
        tag = '%s Parameters' % pname
        tag = tag.replace('_', '')
        link = tag.replace(' ', '-')
        
        # Add group to navigation header for BlueRobotics' ArduSub docs
        if os.getenv('BRDOC') is not None:
            self.header += "\n- %s: %s" % (link.split('-')[0], link.lower())
        
        return '\n\n# %s' % tag

    def _format_param_name(self, param, nparam):
        """Format parameter name, replacing digits with 'n' if needed."""
        name = param.name.split(':')[-1]
        if nparam:
            name = re.sub(r'\d+', 'n', name, 1)
        return name

    def _should_emit_param_basic(self, param):
        """Check basic requirements for emitting a parameter."""
        if not self.should_emit_param(param):
            return False
        if not hasattr(param, 'DisplayName') or not hasattr(param, 'Description'):
            return False
        return True

    def _create_param_header(self, param, nparam):
        """Create parameter header with name and display name."""
        name = self._format_param_name(param, nparam)
        tag = '%s: %s' % (name, param.DisplayName)
        t = '\n\n## %s' % tag
        
        d = param.__dict__
        if d.get('User', None) == 'Advanced':
            t += '\n\n*Note: This parameter is for advanced users*'
        t += "\n\n%s" % param.Description
        
        return t

    def _format_values_table(self, values_string):
        """Format parameter values as a markdown table."""
        values = values_string.split(',')
        t = "\n\n|Value|Meaning|"
        t += "\n|:---:|:---:|"
        for value in values:
            v = value.split(':')
            if len(v) != 2:
                raise ValueError("Bad value (%s)" % v)
            t += "\n|%s|%s|" % (v[0], v[1])
        return t

    def _emit_param_fields(self, param):
        """Emit additional parameter fields."""
        t = ''
        for field in param.__dict__.keys():
            if not self.should_emit_field(param, field):
                continue
            if field not in ['name', 'DisplayName', 'Description', 'User', 'SortValues'] and field in known_param_fields:
                if field == 'Values' and Emit.prog_values_field.match(param.__dict__[field]):
                    t += self._format_values_table(param.__dict__[field])
                else:
                    t += "\n\n- %s: %s" % (field, param.__dict__[field])
        return t

    def emit(self, g):
        # Check if group should be skipped
        if self._should_skip_group(g):
            return
        
        # Get parameter name and nparam flag
        pname, nparam = self._get_param_name_and_flag(g)
        if pname is None:
            return  # Skip redundant group
        
        # Create group header
        t = self._create_group_header(pname)
        
        # Process each parameter in the group
        for param in g.params:
            if not self._should_emit_param_basic(param):
                continue
            
            # Create parameter header and description
            t += self._create_param_header(param, nparam)
            
            # Emit additional parameter fields
            t += self._emit_param_fields(param)
        
        self.t += t