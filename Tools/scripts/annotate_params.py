#!/usr/bin/env python3

"""
This script fetches online ArduPilot parameter documentation (if not cached) and adds it to the specified file
 or to all *.param and *.parm files in the specified directory.

1. Checks if a local cache of the XML file exists in the target directory or on the directory of the target file:
 - If it does, the script loads the file content.
 - If it doesn't, the script sends a GET request to the URL to fetch the XML data for the requested vehicle type.
2. Parses the XML data and creates a dictionary of parameter documentation.
3. DELETES all comments that start at the beginning of a line
4. Adds the parameter documentation to the target file or to all *.param,*.parm files in the target directory.

Supports AP_Periph, AntennaTracker, ArduCopter, ArduPlane, ArduSub, Blimp, Heli, Rover and SITL vehicle types
Supports both Mission Planner and MAVProxy file formats
Supports sorting the parameters
Has unit tests with 88% coverage

AP_FLAKE8_CLEAN

Author: Amilcar do Carmo Lucas, IAV GmbH
"""

import argparse
import glob
import logging
import os
import pathlib
import re
import xml.etree.ElementTree as ET

from typing import Any
from typing import Dict
from typing import List
from typing import Tuple

# URL of the XML file
BASE_URL = "https://autotest.ardupilot.org/Parameters/"

PARAM_DEFINITION_XML_FILE = "apm.pdef.xml"

# ArduPilot parameter names start with a capital letter and can have capital letters, numbers and _
PARAM_NAME_REGEX = r'^[A-Z][A-Z_0-9]*'
PARAM_NAME_MAX_LEN = 16
VERSION = '1.0'


def arg_parser():
    parser = argparse.ArgumentParser(description='Fetches on-line ArduPilot parameter documentation and adds it to the '
                                     'specified file or to all *.param and *.parm files in the specified directory.')
    parser.add_argument('target',
                        help='The target file or directory.',
                        )
    parser.add_argument('-s', '--sort',
                        choices=['none', 'missionplanner', 'mavproxy'],
                        default='none',
                        help='Sort the parameters in the file. Defaults to not sorting.',
                        )
    parser.add_argument('-t', '--vehicle-type',
                        choices=['AP_Periph', 'AntennaTracker', 'ArduCopter', 'ArduPlane',
                                 'ArduSub', 'Blimp', 'Heli', 'Rover', 'SITL'],
                        default='ArduCopter',
                        help='The type of the vehicle. Defaults to ArduCopter',
                        )
    parser.add_argument('--verbose', action='store_true',
                        help='Increase output verbosity, print ReadOnly parameter list. Defaults to false',
                        )
    parser.add_argument('-v', '--version', action='version', version=f'%(prog)s {VERSION}',
                        help='Display version information and exit.',
                        )
    args = parser.parse_args()

    if args.verbose:
        logging.basicConfig(level=logging.INFO, format='%(levelname)s: %(message)s')
    else:
        logging.basicConfig(level=logging.WARNING, format='%(levelname)s: %(message)s')

    return args


def get_xml_data(base_url: str, directory: str, filename: str) -> ET.Element:
    """
    Fetches XML data from a local file or a URL.

    Args:
        base_url (str): The base URL for fetching the XML file.
        directory (str): The directory where the XML file is expected.
        filename (str): The name of the XML file.

    Returns:
        ET.Element: The root element of the parsed XML data.
    """
    file_path = os.path.join(directory, filename)
    # Check if the locally cached file exists
    if os.path.isfile(file_path):
        # Load the file content relative to the script location
        xml_data = pathlib.Path(file_path).read_text(encoding="utf-8")
    else:
        # No locally cached file exists, get it from the internet
        try:
            import requests  # pylint: disable=C0415
        except ImportError:
            logging.error("The requests package was not found")
            logging.error("Please install it by running 'pip install requests' in your terminal.")
            raise SystemExit("requests package is not installed")  # pylint: disable=W0707
        try:
            # Send a GET request to the URL
            response = requests.get(base_url + filename, timeout=5)
        except requests.exceptions.RequestException as e:
            logging.error("Unable to fetch XML data: %s", e)
            raise SystemExit("unable to fetch online XML documentation")  # pylint: disable=W0707
        # Get the text content of the response
        xml_data = response.text
        # Write the content to a file
        with open(os.path.join(directory, filename), "w", encoding="utf-8") as file:
            file.write(xml_data)

    # Parse the XML data
    root = ET.fromstring(xml_data)
    return root


def remove_prefix(text: str, prefix: str) -> str:
    """
    Removes a prefix from a string.

    Args:
        text (str): The original string.
        prefix (str): The prefix to remove.

    Returns:
        str: The string without the prefix.
    """
    if text.startswith(prefix):
        return text[len(prefix):]
    return text


def split_into_lines(string_to_split: str, maximum_line_length: int) -> List[str]:
    """
    Splits a string into lines of a maximum length.

    Args:
        string_to_split (str): The string to split.
        maximum_line_length (int): The maximum length of a line.

    Returns:
        List[str]: The list of lines.
    """
    doc_lines = re.findall(
        r".{1," + str(maximum_line_length) + r"}(?:\s|$)", string_to_split
    )
    # Remove trailing whitespace from each line
    return [line.rstrip() for line in doc_lines]


def combine_units_and_unit_text(fields: Dict[str, Any]) -> Dict[str, Any]:
    """
    Combines Units and UnitText fields into a single element.

    Args:
        fields (Dict[str, Any]): The fields dictionary.

    Returns:
        Dict[str, Any]: The modified fields dictionary.
    """
    if "Units" in fields and "UnitText" in fields:
        fields["Units"] = f"{fields['Units']} ({fields['UnitText']})"
        del fields['UnitText']
    return fields


def create_doc_dict(root: ET.Element, vehicle_type: str) -> Dict[str, Any]:
    """
    Create a dictionary of parameter documentation from the root element of the parsed XML data.

    Args:
        root (ET.Element): The root element of the parsed XML data.

    Returns:
        Dict[str, Any]: A dictionary of parameter documentation.
    """
    # Dictionary to store the parameter documentation
    doc = {}

    # Use the findall method with an XPath expression to find all "param" elements
    for param in root.findall(".//param"):
        name = param.get("name")
        # Remove the <vehicle_type>: prefix from the name if it exists
        name = remove_prefix(name, vehicle_type + ":")

        human_name = param.get("humanName")
        documentation = split_into_lines(param.get("documentation"), 100)
        # the keys are the "name" attribute of the "field" sub-elements
        # the values are the text content of the "field" sub-elements
        fields = {field.get("name"): field.text for field in param.findall("field")}
        # if Units and UnitText exist, combine them into a single element
        fields = combine_units_and_unit_text(fields)
        # the keys are the "code" attribute of the "values/value" sub-elements
        # the values are the text content of the "values/value" sub-elements
        values = {value.get("code"): value.text for value in param.findall("values/value")}

        # Dictionary with "Parameter names" as keys and the values is a
        # dictionary with "humanName", "documentation" attributes and
        # "fields", "values" sub-elements.
        doc[name] = {
            "humanName": human_name,
            "documentation": documentation,
            "fields": fields,
            "values": values,
        }

    return doc


def calculate_column_layout(strings: List[str], max_width: int, max_columns: int) -> Tuple[int, int, int]:
    """
    Calculates the optimal column layout for formatting strings.

    Args:
        strings (List[str]): The list of strings to format.
        max_width (int): The maximum width for all columns.
        max_columns (int): The maximum number of columns.

    Returns:
        Tuple[int, int, int]: A tuple of (num_cols, col_width, num_rows).
    """
    max_len = max(len(s) for s in strings)
    
    # Determine the number of columns
    num_cols = 1
    for cols in range(max_columns, 0, -1):
        if len(strings) // cols > 5 and (max_len + 2) * cols < max_width:
            num_cols = cols
            break
    
    col_width = max_width // num_cols
    num_rows = (len(strings) + num_cols - 1) // num_cols
    
    return num_cols, col_width, num_rows


def format_row(strings: List[str], row_index: int, num_cols: int, num_rows: int, col_width: int) -> str:
    """
    Formats a single row of strings into columns.

    Args:
        strings (List[str]): The list of strings to format.
        row_index (int): The index of the row to format.
        num_cols (int): The number of columns.
        num_rows (int): The number of rows.
        col_width (int): The width of each column.

    Returns:
        str: The formatted row string.
    """
    row = []
    for i in range(num_cols):
        string_index = i * num_rows + row_index
        if string_index < len(strings):
            is_last_col = i == num_cols - 1
            has_next_col_data = (i + 1) * num_rows + row_index < len(strings)
            if is_last_col or not has_next_col_data:
                row.append(strings[string_index])
            else:
                row.append(strings[string_index].ljust(col_width))
    return " ".join(row)


def format_columns(values: Dict[str, Any], max_width: int = 105, max_columns: int = 4) -> List[str]:
    """
    Formats a dictionary of values into column-major horizontally aligned columns.
    It uses at most max_columns columns

    Args:
        values (Dict[str, Any]): The dictionary of values to format.
        max_width (int, optional): The maximum number of characters on all columns. Defaults to 105.

    Returns:
        List[str]: The list of formatted strings.
    """
    # Convert the dictionary into a list of strings
    strings = [f"{k}: {v}" for k, v in values.items()]

    if not strings:
        return []

    num_cols, col_width, num_rows = calculate_column_layout(strings, max_width, max_columns)

    formatted_strings = []
    for j in range(num_rows):
        formatted_row = format_row(strings, j, num_cols, num_rows, col_width)
        formatted_strings.append(formatted_row)

    return formatted_strings


def extract_parameter_name(item: str) -> str:
    """
    Extract the parameter name from a line. Very simple to be used in sorting
    """
    item = item.strip()
    match = re.match(PARAM_NAME_REGEX, item)
    return match.group(0) if match else item


def missionplanner_sort(item: str) -> Tuple[str, ...]:
    """
    MissionPlanner parameter sorting function
    """
    # Split the parameter name by underscore
    parts = extract_parameter_name(item).split("_")
    # Compare the parts separately
    return tuple(parts)


def extract_parameter_name_and_validate(line: str, filename: str, line_nr: int) -> str:
    """
    Extracts the parameter name from a line and validates it.
    Args:
        line (str): The line to extract the parameter name from.
    Returns:
        str: The extracted parameter name.
    Raises:
        SystemExit: If the line is invalid or the parameter name is too long or invalid.
    """
    # Extract the parameter name
    match = re.match(PARAM_NAME_REGEX, line)
    if match:
        param_name = match.group(0)
    else:
        logging.error("Invalid line %d in file %s: %s", line_nr, filename, line)
        raise SystemExit("Invalid line in input file")
    param_len = len(param_name)
    param_sep = line[param_len] # the character following the parameter name must be a separator
    if param_sep not in {',', ' ', '\t'}:
        logging.error("Invalid parameter name %s on line %d in file %s", param_name, line_nr,
                      filename)
        raise SystemExit("Invalid parameter name")
    if param_len > PARAM_NAME_MAX_LEN:
        logging.error("Too long parameter name on line %d in file %s", line_nr, filename)
        raise SystemExit("Too long parameter name")
    return param_name


def get_param_files(target: str) -> List[str]:
    """
    Gets the list of parameter files to process.

    Args:
        target (str): The target file or directory.

    Returns:
        List[str]: The list of parameter files.
    """
    if os.path.isfile(target):
        return [target]
    if os.path.isdir(target):
        return glob.glob(os.path.join(target, "*.param")) + glob.glob(os.path.join(target, "*.parm"))
    raise ValueError(f"Target '{target}' is neither a file nor a directory.")


def sort_lines(lines: List[str], sort_type: str) -> List[str]:
    """
    Sorts the lines based on the sort type.

    Args:
        lines (List[str]): The lines to sort.
        sort_type (str): The type of sorting to apply.

    Returns:
        List[str]: The sorted lines.
    """
    if sort_type == "missionplanner":
        return sorted(lines, key=missionplanner_sort)
    if sort_type == "mavproxy":
        return sorted(lines, key=extract_parameter_name)
    return lines


def format_parameter_documentation(data: Dict[str, Any]) -> str:
    """
    Formats parameter documentation from a dictionary.

    Args:
        data (Dict[str, Any]): The parameter documentation data.

    Returns:
        str: The formatted documentation string.
    """
    prefix_parts = [f"{data['humanName']}"]
    prefix_parts += data["documentation"]
    for key, value in data["fields"].items():
        prefix_parts.append(f"{key}: {value}")
    prefix_parts += format_columns(data["values"])
    return "\n# ".join(prefix_parts)


def process_parameter_line(line: str, param_file: str, line_nr: int, doc: Dict[str, Any],
                           is_first_param: bool) -> Tuple[List[str], bool, str]:
    """
    Processes a single parameter line and returns the formatted output.

    Args:
        line (str): The parameter line to process.
        param_file (str): The name of the parameter file.
        line_nr (int): The line number.
        doc (Dict[str, Any]): The parameter documentation dictionary.
        is_first_param (bool): Whether this is the first parameter in the file.

    Returns:
        Tuple[List[str], bool, str]: A tuple of (new_lines, is_documented, param_name).
    """
    param_name = extract_parameter_name_and_validate(line, param_file, line_nr)
    new_lines = []
    is_documented = False

    if param_name in doc:
        doc_text = format_parameter_documentation(doc[param_name])
        if not is_first_param:
            new_lines.append("\n")
        new_lines.append(f"# {doc_text}\n{line}\n")
        is_documented = True
    else:
        new_lines.append(f"{line}\n")

    return new_lines, is_documented, param_name


def process_param_file(param_file: str, doc: Dict[str, Any], sort_type: str) -> None:
    """
    Processes a single parameter file.

    Args:
        param_file (str): The path to the parameter file.
        doc (Dict[str, Any]): The parameter documentation dictionary.
        sort_type (str): The type of sorting to apply.
    """
    with open(param_file, "r", encoding="utf-8") as file:
        lines = file.readlines()

    new_lines = []
    total_params = 0
    documented_params = 0
    undocumented_params = []
    is_first_param_in_file = True

    lines = sort_lines(lines, sort_type)

    for n, line in enumerate(lines, start=1):
        line = line.strip()
        if not line.startswith("#") and line:
            param_lines, is_documented, param_name = process_parameter_line(
                line, param_file, n, doc, is_first_param_in_file
            )
            new_lines.extend(param_lines)
            total_params += 1
            if is_documented:
                documented_params += 1
            else:
                undocumented_params.append(param_name)
            is_first_param_in_file = False

    log_processing_results(param_file, total_params, documented_params, undocumented_params)

    with open(param_file, "w", encoding="utf-8") as file:
        file.writelines(new_lines)


def log_processing_results(param_file: str, total_params: int, documented_params: int,
                           undocumented_params: List[str]) -> None:
    """
    Logs the results of processing a parameter file.

    Args:
        param_file (str): The path to the parameter file.
        total_params (int): The total number of parameters.
        documented_params (int): The number of documented parameters.
        undocumented_params (List[str]): The list of undocumented parameter names.
    """
    if total_params == documented_params:
        logging.info("Read file %s with %d parameters, all got documented",
                     param_file, total_params)
    else:
        logging.warning("Read file %s with %d parameters, but only %s of which got documented",
                        param_file, total_params, documented_params)
        logging.warning("No documentation found for: %s", ", ".join(undocumented_params))


def update_parameter_documentation(doc: Dict[str, Any], target: str = '.', sort_type: str = 'none') -> None:
    """
    Updates the parameter documentation in the target file or in all *.param,*.parm files of the target directory.

    This function iterates over all the ArduPilot parameter files in the target directory or file.
    For each file, it DELETES all comments that start at the beginning of a line, optionally sorts the
    parameter names and checks if the parameter name is in the dictionary of parameter documentation.
    If it is, it prefixes the line with comment derived from the dictionary element.
    If it's not, it copies the parameter line 1-to-1.
    After processing all the parameters in a file, it writes the new lines back to the file.

    Args:
        doc (Dict[str, Any]): A dictionary of parameter documentation.
        target (str, optional): The target directory or file. Defaults to '.'.
        sort_type (str, optional): The type of sorting to apply to the parameters.
                                   Can be 'none', 'missionplanner', or 'mavproxy'. Defaults to 'none'.
    """
    param_files = get_param_files(target)

    for param_file in param_files:
        process_param_file(param_file, doc, sort_type)


def print_read_only_params(doc):
    """
    Print the names of read-only parameters.

    Args:
        doc (dict): A dictionary of parameter documentation.
    """
    logging.info("ReadOnly parameters:")
    for param_name, param_value in doc.items():
        if 'ReadOnly' in param_value['fields'] and param_value['fields']['ReadOnly']:
            logging.info(param_name)


def main():
    args = arg_parser()
    try:
        xml_dir = args.target if os.path.isdir(args.target) else os.path.dirname(os.path.realpath(args.target))
        xml_root = get_xml_data(BASE_URL + args.vehicle_type + "/", xml_dir, PARAM_DEFINITION_XML_FILE)
        doc_dict = create_doc_dict(xml_root, args.vehicle_type)
        update_parameter_documentation(doc_dict, args.target, args.sort)
        if args.verbose:
            print_read_only_params(doc_dict)
    except Exception as exp:  # pylint: disable=W0718  # noqa: BLE001
        logging.fatal(exp)
        exit(1)  # pylint: disable=R1722


if __name__ == "__main__":
    main()