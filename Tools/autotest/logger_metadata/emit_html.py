'''
AP_FLAKE8_CLEAN
'''
import emitter


class HTMLEmitter(emitter.Emitter):
    def preface(self):
        return """<!-- Dynamically generated list of Logger Messages
This page was generated using Tools/autotest/logger_metdata/parse.py

DO NOT EDIT
-->


<h3 style="text-align: center">Onboard Message Log Messages</h3>
<hr />

<p>This is a list of log messages which may be present in logs produced and stored onboard ArduPilot vehicles.</p>

<!-- add auto-generated table of contents with "Table of Contents Plus" plugin -->
[toc exclude="Onboard Message Log Messages"]

"""

    def postface(self):
        return ""

    def start(self):
        self.fh = open("LogMessages.html", mode='w')
        print(self.preface(), file=self.fh)

    def _get_field_type_units(self, field_data):
        """Extract type/units information from field data."""
        if "units" in field_data and field_data["units"] != "":
            return field_data["units"]
        elif "fmt" in field_data and "char" in field_data["fmt"]:
            return field_data["fmt"]
        elif "bitmaskenum" in field_data:
            return "bitmask"
        elif "valueenum" in field_data:
            return "enum"
        else:
            return ""

    def _emit_field_row(self, field_name, field_data):
        """Emit a single table row for a field."""
        fdesc = field_data.get("description", "")
        ftypeunits = self._get_field_type_units(field_data)
        print('        <tr><td>%s</td><td>%s</td><td>%s</td></tr>' % (field_name, ftypeunits, fdesc),
              file=self.fh)

    def _emit_docco(self, docco):
        """Emit HTML for a single docco."""
        print('    <h1>%s</h1>' % docco.name, file=self.fh)
        if docco.url is not None:
            print('        <a href="%s">More information</a>' % docco.url, file=self.fh)
        if docco.description is not None:
            print('        <h2>%s</h2>' % docco.description, file=self.fh)
        print('        <table>', file=self.fh)
        print("        <tr><th>FieldName</th><th>Units/Type</th><th>Description</th><tr>",
              file=self.fh)
        for f in docco.fields_order:
            self._emit_field_row(f, docco.fields[f])
        print('        </table>', file=self.fh)
        print("", file=self.fh)

    def emit(self, doccos, enumerations):
        self.start()
        for docco in doccos:
            self._emit_docco(docco)
        self.stop()

    def stop(self):
        print(self.postface(), file=self.fh)
        self.fh.close()