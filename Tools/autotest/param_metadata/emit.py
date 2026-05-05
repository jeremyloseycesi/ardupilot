"""
 The standard interface emitters must implement
"""

import re


class Emit:
    def __init__(self):
        # Base class initialization - no setup required for abstract interface
        pass

    prog_values_field = re.compile(r"-?\d*\.?\d+: ?[\w ]+,?")
    emit_legacy_params = True

    def close(self):
        # No cleanup required in base class - subclasses override if needed
        pass

    def start_libraries(self):
        # Base implementation does nothing - subclasses override to handle library initialization
        pass

    def emit(self, g):
        # Abstract method - subclasses must implement to emit parameter metadata
        pass

    def should_emit_param(self, param):
        if not self.emit_legacy_params and getattr(param, 'Legacy', False):
            return False
        return True

    def should_emit_field(self, param, field):
        return field not in ['Legacy']