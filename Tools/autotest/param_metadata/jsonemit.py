# flake8: noqa

import json
import copy
from emit import Emit


# Emit ArduPilot documentation in JSON format
class JSONEmit(Emit):
    def __init__(self, *args, **kwargs):
        Emit.__init__(self, *args, **kwargs)
        json_fname = 'apm.pdef.json'
        self.f = open(json_fname, mode='w')
        self.content = {"json": {"version": 0}}

    def close(self):
        json.dump(self.content, self.f, indent=2, sort_keys=True)
        self.f.close()

    def jsonFromKeyList(self, main_key, dictionary):
        json_object = {}
        if main_key in dictionary:
            values = dictionary[main_key]
            for value in values.split(','):
                key, description = value.split(":")
                json_object[key.strip()] = description.strip()
        return json_object

    def _extract_param_metadata(self, param):
        """Extract display name, description, and user type from param."""
        param_json = {}
        
        if hasattr(param, 'DisplayName'):
            param_json['displayName'] = param.DisplayName
        
        if hasattr(param, 'Description'):
            param_json['description'] = param.Description
        
        if hasattr(param, 'User'):
            param_json['user'] = param.User
        
        return param_json

    def _clean_param_name(self, param):
        """Get param name and remove it from param dict."""
        name = param.__dict__.pop('name')
        if ':' in name:
            name = name.split(':')[1]
        return name

    def _remove_unwanted_keys(self, param):
        """Remove unwanted keys from param dictionary."""
        for key in list(param.__dict__.keys()):
            if not self.should_emit_field(param, key):
                param.__dict__.pop(key)
        
        for key in 'real_path', 'SortValues', '__field_text':
            try:
                param.__dict__.pop(key)
            except KeyError:
                pass

    def _extract_range(self, param):
        """Extract and parse range information from param."""
        range_json = {}
        if 'Range' in param.__dict__:
            range_values = param.__dict__['Range'].split(' ')
            range_json['low'] = range_values[0]
            range_json['high'] = range_values[1]
            param.__dict__.pop('Range')
        return range_json

    def _extract_special_fields(self, param):
        """Extract bitmask and values fields from param."""
        bitmask_json = self.jsonFromKeyList('Bitmask', param.__dict__)
        if bitmask_json:
            param.__dict__.pop('Bitmask')
        
        values_json = self.jsonFromKeyList('Values', param.__dict__)
        if values_json:
            param.__dict__.pop('Values')
        
        return bitmask_json, values_json

    def _build_param_content(self, param, range_json, bitmask_json, values_json):
        """Build the final parameter content dictionary."""
        content = param.__dict__
        
        if range_json:
            content['Range'] = range_json
        
        if bitmask_json:
            content['Bitmask'] = bitmask_json
        
        if values_json:
            content['Values'] = values_json
        
        return content

    def emit(self, g):
        content = {}

        # Copy content to avoid any modification
        g = copy.deepcopy(g)

        self.content[g.name] = {}

        # Check all params available
        for param in g.params:
            if not self.should_emit_param(param):
                continue

            # Extract metadata
            param_json = self._extract_param_metadata(param)

            # Get and clean param name
            name = self._clean_param_name(param)

            # Remove unwanted keys
            self._remove_unwanted_keys(param)

            # Extract range information
            range_json = self._extract_range(param)

            # Extract bitmask and values
            bitmask_json, values_json = self._extract_special_fields(param)

            # Build final content
            content[name] = self._build_param_content(param, range_json, bitmask_json, values_json)

        # Update main content with actual content
        for key in content:
            self.content[g.name][key] = content[key]