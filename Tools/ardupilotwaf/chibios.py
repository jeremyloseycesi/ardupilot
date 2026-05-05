# encoding: utf-8

# flake8: noqa

"""
Waf tool for ChibiOS build
"""

from waflib import Errors, Logs, Task, Utils, Context
from waflib.TaskGen import after_method, before_method, feature

import os
import shutil
import sys
import re
import pickle
import struct
import base64
import subprocess
import traceback

import hal_common

# sys.path already set up at the top of boards.py
import chibios_hwdef

# Constants to avoid duplication
CHIBIOS_MODULE_PATH = 'modules/ChibiOS'
ONLY_SECTION_FORMAT = "--only-section=%s"

_dynamic_env_data = {}
def _load_dynamic_env_data(bld):
    bldnode = bld.bldnode.make_node(CHIBIOS_MODULE_PATH)
    include_dirs_node = bldnode.find_node('include_dirs')
    if include_dirs_node is None:
        _dynamic_env_data['include_dirs'] = []
        return
    tmp_str = include_dirs_node.read()
    tmp_str = tmp_str.replace(';\n','')
    tmp_str = tmp_str.replace('-I','')  #remove existing -I flags
    # split, coping with separator
    idirs = re.split('; ', tmp_str)

    # create unique list, coping with relative paths
    idirs2 = []
    for d in idirs:
        if d.startswith('../'):
            # relative paths from the make build are relative to BUILDROOT
            d = os.path.join(bld.env.BUILDROOT, d)
        d = os.path.normpath(d)
        if d not in idirs2:
            idirs2.append(d)
    _dynamic_env_data['include_dirs'] = idirs2

@feature('ch_ap_library', 'ch_ap_program')
@before_method('process_source')
def ch_dynamic_env(self):
    # The generated files from configuration possibly don't exist if it's just
    # a list command (TODO: figure out a better way to address that).
    if self.bld.cmd == 'list':
        return

    if not _dynamic_env_data:
        _load_dynamic_env_data(self.bld)
    self.env.append_value('INCLUDES', _dynamic_env_data['include_dirs'])


class upload_fw(Task.Task):
    color='BLUE'
    always_run = True
    
    def run(self):
        cmd = self._build_upload_command()
        if cmd is None:
            return -1
        return self.exec_command(cmd)

    def _build_upload_command(self):
        """Build the upload command based on platform and environment"""
        import platform
        upload_tools = self.env.get_flat('UPLOAD_TOOLS')
        upload_port = self.generator.bld.options.upload_port
        src = self.inputs[0]
        
        # Refer Tools/scripts/macos_remote_upload.sh for details
        if 'AP_OVERRIDE_UPLOAD_CMD' in os.environ:
            cmd = "{} '{}'".format(os.environ['AP_OVERRIDE_UPLOAD_CMD'], src.abspath())
        elif "microsoft-standard-WSL2" in platform.release():
            if not self.wsl2_prereq_checks():
                return None
            print("If this takes takes too long here, try power-cycling your hardware\n")
            cmd = "{} -u '{}/uploader.py' '{}'".format('python.exe', upload_tools, src.abspath())
        else:
            cmd = "{} '{}/uploader.py' '{}'".format(self.env.get_flat('PYTHON'), upload_tools, src.abspath())
        
        if upload_port is not None:
            cmd += " '--port' '%s'" % upload_port
        if self.generator.bld.options.upload_force:
            cmd += " '--force'"
        return cmd

    def wsl2_prereq_checks(self):
        # As of July 2022 WSL2 does not support native USB support. The workaround from Microsoft
        #       using 'usbipd' does not work due to the following workflow:
        #
        # 1) connect USB device to Windows computer running WSL2
        # 2) device boots into app
        # 3) use 'usbipd' from Windows Cmd/PowerShell to determine busid, this is very hard to automate on Windows
        # 4) use 'usbipd' from Windows Cmd/PowerShell to attach, this is very hard to automate on Windows
        # -- device is now viewable via 'lsusb' but you need sudo to read from it.
        # either run 'chmod666 /dev/ttyACM*' or use udev to automate chmod on device connect
        # 5) uploader.py detects device, sends reboot command which disconnects the USB port and reboots into
        #       bootloader (different USB device)
        # 6) manually repeat steps 3 & 4
        # 7) doing steps 3 and 4 will most likely take several seconds and in many cases the bootloader has
        #        moved on into the app
        #
        # Solution: simply call "python.exe" instead of 'python' which magically calls it from the windows
        #   system using the same absolute path back into the WSL2's user's directory
        # Requirements: Windows must have Python 3.12.x installed and a few packages.
        import subprocess
        try:
            where_python = subprocess.check_output('where.exe python.exe', shell=True, text=True)
        except subprocess.CalledProcessError:
            #if where.exe can't find the file it returns a non-zero result which throws this exception
            where_python = ""
        if "python.exe" not in where_python:
            print(self.get_full_wsl2_error_msg("Windows python.exe not found"))
            return False
        return True

    def get_full_wsl2_error_msg(self, error_msg):
        return ("""
        ****************************************
        ****************************************
        WSL2 firmware uploads use the host's Windows Python.exe so it has access to the COM ports.

        %s
        Please download Windows Installer 3.12.x from https://www.python.org/downloads/
        and make sure to add it to your path during the installation. Once installed, run this
        command in Powershell or Command Prompt to install some packages:
        
        python.exe -m pip install empy==3.3.4 pyserial
        ****************************************
        ****************************************
        """ % error_msg)

    def exec_command(self, cmd, **kw):
        kw['stdout'] = sys.stdout
        return super(upload_fw, self).exec_command(cmd, **kw)

    def keyword(self):
        return "Uploading"

class set_default_parameters(Task.Task):
    color='CYAN'
    always_run = True
    def keyword(self):
        return "apj_tool"
    def run(self):
        rel_default_parameters = self.env.get_flat('DEFAULT_PARAMETERS').replace("'", "")
        abs_default_parameters = os.path.join(self.env.SRCROOT, rel_default_parameters)
        apj_tool = self.env.APJ_TOOL
        sys.path.append(os.path.dirname(apj_tool))
        from apj_tool import embedded_defaults
        defaults = embedded_defaults(self.inputs[0].abspath())
        if defaults.find():
            defaults.set_file(abs_default_parameters)
            defaults.save()


class generate_bin(Task.Task):
    color='CYAN'
    # run_str="${OBJCOPY} -O binary ${SRC} ${TGT}"
    always_run = True
    EXTF_MEMORY_START = 0x90000000
    EXTF_MEMORY_END  = 0x90FFFFFF
    INTF_MEMORY_START = 0x08000000
    INTF_MEMORY_END = 0x08FFFFFF
    
    def keyword(self):
        return "Generating"
    
    def run(self):
        if self.env.HAS_EXTERNAL_FLASH_SECTIONS:
            return self.split_sections()
        else:
            return self._generate_simple_binary()

    def _generate_simple_binary(self):
        """Generate a simple binary without section splitting"""
        # use --gap-fill 0xFF so gaps match erased flash, avoiding CRC
        # mismatch when loading via GDB vs bootloader/DroneCAN
        cmd = [self.env.get_flat('OBJCOPY'), '-O', 'binary', '--gap-fill', '0xFF',
               self.inputs[0].relpath(), self.outputs[0].relpath()]
        return self.exec_command(cmd)

    def _parse_sections(self, output):
        """Parse section information from size command output"""
        extf_sections = []
        intf_sections = []
        is_text_in_extf = False
        found_text_section = False
        ramsections = []
        
        for line in output.splitlines():
            section_line = line.split()
            if len(section_line) < 3:
                continue
            
            try:
                if int(section_line[2], 0) == 0:
                    continue
                addr = int(section_line[2], 0)
            except ValueError:
                continue
            
            section_name = section_line[0]
            if self._is_external_flash_address(addr):
                extf_sections.append(ONLY_SECTION_FORMAT % section_name)
                if section_name == '.text':
                    is_text_in_extf = True
                    found_text_section = True
            elif self._is_internal_flash_address(addr):
                intf_sections.append(ONLY_SECTION_FORMAT % section_name)
                if section_name == '.text':
                    is_text_in_extf = False
                    found_text_section = True
            else:
                # most likely RAM data, we place it in the same bin as text
                ramsections.append(section_name)
        
        return extf_sections, intf_sections, is_text_in_extf, found_text_section, ramsections

    def _is_external_flash_address(self, addr):
        """Check if address is in external flash range"""
        return self.EXTF_MEMORY_START <= addr <= self.EXTF_MEMORY_END

    def _is_internal_flash_address(self, addr):
        """Check if address is in internal flash range"""
        return self.INTF_MEMORY_START <= addr <= self.INTF_MEMORY_END

    def split_sections(self):
        """List sections and split into two binaries based on section's location"""
        # get a list of sections
        cmd = "'{}' -A -x {}".format(self.env.get_flat('SIZE'), self.inputs[0].relpath())
        out = self.generator.bld.cmd_and_log(cmd, quiet=Context.BOTH, cwd=self.env.get_flat('BUILDROOT'))
        
        extf_sections, intf_sections, is_text_in_extf, found_text_section, ramsections = self._parse_sections(out)

        if not found_text_section:
            Logs.error("Couldn't find .text section")
            return -1

        # Assign RAM sections to the same binary as text
        for section in ramsections:
            if is_text_in_extf:
                extf_sections.append(ONLY_SECTION_FORMAT % section)
            else:
                intf_sections.append(ONLY_SECTION_FORMAT % section)

        # create intf binary
        ret = self._create_internal_flash_binary(intf_sections)
        if ret < 0:
            return ret
        
        # create extf binary
        return self._create_external_flash_binary(extf_sections)

    def _create_internal_flash_binary(self, intf_sections):
        """Create internal flash binary"""
        # use --gap-fill 0xFF so gaps match erased flash, avoiding CRC
        # mismatch when loading via GDB vs bootloader/DroneCAN
        if len(intf_sections):
            cmd = "'{}' {} --gap-fill 0xFF -O binary {} {}".format(
                self.env.get_flat('OBJCOPY'),
                ' '.join(intf_sections), 
                self.inputs[0].relpath(), 
                self.outputs[0].relpath())
        else:
            cmd = "cp /dev/null {}".format(self.outputs[0].relpath())
        return self.exec_command(cmd)

    def _create_external_flash_binary(self, extf_sections):
        """Create external flash binary"""
        cmd = "'{}' {} --gap-fill 0xFF -O binary {} {}".format(
            self.env.get_flat('OBJCOPY'),
            ' '.join(extf_sections), 
            self.inputs[0].relpath(), 
            self.outputs[1].relpath())
        return self.exec_command(cmd)

    def __str__(self):
        return self.outputs[0].path_from(self.generator.bld.bldnode)

def to_unsigned(i):
    '''convert a possibly signed integer to unsigned'''
    if i < 0:
        i += 2**32
    return i

def sign_firmware(image, private_keyfile):
    '''sign firmware with private key'''
    try:
        import monocypher
    except ImportError:
        Logs.error("Please install monocypher with: python3 -m pip install pymonocypher==3.1.3.2")
        return None

    if monocypher.__version__ != "3.1.3.2":
        Logs.error("must use monocypher 3.1.3.2, please run: python3 -m pip install pymonocypher==3.1.3.2")
        return None

    try:
        key = open(private_keyfile, 'r').read()
    except Exception as ex:
        Logs.error("Failed to open %s" % private_keyfile)
        return None
    keytype = "PRIVATE_KEYV1:"
    if not key.startswith(keytype):
        Logs.error("Bad private key file %s" % private_keyfile)
        return None
    key = base64.b64decode(key[len(keytype):])
    sig = monocypher.signature_sign(key, image)
    sig_len = len(sig)
    sig_version = 30437
    return struct.pack("<IQ64s", sig_len+8, sig_version, sig)


class set_app_descriptor(Task.Task):
    '''setup app descriptor in bin file'''
    color='BLUE'
    always_run = True
    
    def keyword(self):
        return "app_descriptor"
    
    def run(self):
        descriptor = self._get_descriptor_bytes()
        elf_file = self.inputs[0].abspath()
        bin_file = self.inputs[1].abspath()
        
        img = open(bin_file, 'rb').read()
        offset = img.find(descriptor)
        if offset == -1:
            Logs.info("No APP_DESCRIPTOR found")
            return
        
        offset += len(descriptor)
        desc_len = 92 if self.generator.bld.env.AP_SIGNED_FIRMWARE else 16
        
        desc = self._create_descriptor(img, offset, desc_len)
        if desc is None:
            return -1
        
        self._apply_descriptor_to_bin(img, bin_file, offset, desc, desc_len)
        self._apply_descriptor_to_elf(elf_file, descriptor, offset, desc, desc_len)
        return 0

    def _get_descriptor_bytes(self):
        """Get the descriptor bytes based on firmware signing"""
        if self.generator.bld.env.AP_SIGNED_FIRMWARE:
            return b'\x41\xa3\xe5\xf2\x65\x69\x92\x07'
        else:
            return b'\x40\xa2\xe4\xf1\x64\x68\x91\x06'

    def _create_descriptor(self, img, offset, desc_len):
        """Create the descriptor structure"""
        upload_tools = self.env.get_flat('UPLOAD_TOOLS')
        sys.path.append(upload_tools)
        from uploader import crc32
        
        img1 = bytearray(img[:offset])
        img2 = bytearray(img[offset+desc_len:])
        crc1 = to_unsigned(crc32(img1))
        crc2 = to_unsigned(crc32(img2))
        githash = to_unsigned(int('0x' + os.environ.get('GIT_VERSION', self.generator.bld.git_head_hash(short=True)),16))
        
        if self.generator.bld.env.AP_SIGNED_FIRMWARE:
            sig = self._get_signature(img1, img2)
            if sig is None:
                return None
            desc = struct.pack('<IIII76s', crc1, crc2, len(img), githash, sig)
        else:
            desc = struct.pack('<IIII', crc1, crc2, len(img), githash)
        
        Logs.info("Applying APP_DESCRIPTOR %08x%08x" % (crc1, crc2))
        return desc

    def _get_signature(self, img1, img2):
        """Get firmware signature if signing is enabled"""
        sig = bytearray([0 for i in range(76)])
        if self.generator.bld.env.PRIVATE_KEY:
            sig_signed = sign_firmware(img1+img2, self.generator.bld.env.PRIVATE_KEY)
            if sig_signed:
                Logs.info("Signed firmware")
                return sig_signed
            else:
                self.generator.bld.fatal("Signing failed")
                return None
        return sig

    def _apply_descriptor_to_bin(self, img, bin_file, offset, desc, desc_len):
        """Apply descriptor to binary file"""
        img = img[:offset] + desc + img[offset+desc_len:]
        open(bin_file, 'wb').write(img)

    def _apply_descriptor_to_elf(self, elf_file, descriptor, offset, desc, desc_len):
        """Apply descriptor to ELF file"""
        elf_img = open(elf_file,'rb').read()
        zero_descriptor = descriptor + struct.pack("<IIII",0,0,0,0)
        elf_ofs = elf_img.find(zero_descriptor)
        if elf_ofs == -1:
            Logs.info("No APP_DESCRIPTOR found in elf file")
            return
        elf_ofs += len(descriptor)
        elf_img = elf_img[:elf_ofs] + desc + elf_img[elf_ofs+desc_len:]
        crc1, crc2 = struct.unpack('<II', desc[:8])
        Logs.info("Applying APP_DESCRIPTOR %08x%08x to elf" % (crc1, crc2))
        open(elf_file, 'wb').write(elf_img)


class generate_apj(Task.Task):
    '''generate an apj firmware file'''
    color='CYAN'
    always_run = True
    def keyword(self):
        return "apj_gen"
    def run(self):
        import json, time, base64, zlib
        intf_img = open(self.inputs[0].abspath(),'rb').read()
        if self.env.HAS_EXTERNAL_FLASH_SECTIONS:
            extf_img = open(self.inputs[1].abspath(),'rb').read()
        else:
            extf_img = b""
        d = {
            "board_id": int(self.env.APJ_BOARD_ID),
            "magic": "APJFWv1",
            "description": "Firmware for a %s board" % self.env.APJ_BOARD_TYPE,
            "image": base64.b64encode(zlib.compress(intf_img,9)).decode('utf-8'),
            "extf_image": base64.b64encode(zlib.compress(extf_img,9)).decode('utf-8'),
            "summary": self.env.BOARD,
            "version": "0.1",
            "image_size": len(intf_img),
            "extf_image_size": len(extf_img),
            "flash_total": int(self.env.FLASH_TOTAL),
            "image_maxsize": int(self.env.FLASH_TOTAL),
            "flash_free": int(self.env.FLASH_TOTAL) - len(intf_img),
            "extflash_total": int(self.env.EXT_FLASH_SIZE_MB * 1024 * 1024),
            "extflash_free": int(self.env.EXT_FLASH_SIZE_MB * 1024 * 1024) - len(extf_img),
            "git_identity": self.generator.bld.git_head_hash(short=True),
            "board_revision": 0,
            "USBID": self.env.USBID
        }
        if self.env.MANUFACTURER:
            d["manufacturer"] = self.env.MANUFACTURER
        if self.env.BRAND_NAME:
            d["brand_name"] = self.env.BRAND_NAME
        if self.env.build_dates:
            # we omit build_time when we don't have build_dates so that apj
            # file is identical for same git hash and compiler
            d["build_time"] = int(time.time())
        if self.env.AP_SIGNED_FIRMWARE and self.env.PRIVATE_KEY:
            # The firmware file was signed during the build process, so set the flag
            d['signed_firmware'] = True
        apj_file = self.outputs[0].abspath()
        f = open(apj_file, "w")
        f.write(json.dumps(d, indent=4))
        f.close()

class build_abin(Task.Task):
    '''build an abin file for skyviper firmware upload via web UI'''
    color='CYAN'
    run_str='${TOOLS_SCRIPTS}/make_abin.sh ${SRC} ${TGT}'
    always_run = True
    def keyword(self):
        return "Generating"
    def __str__(self):
        return self.outputs[0].path_from(self.generator.bld.bldnode)

class build_normalized_bins(Task.Task):
    '''Move external flash binaries to regular location if regular bin is zero length'''
    color='CYAN'
    always_run = True
    def run(self):
        if self.env.HAS_EXTERNAL_FLASH_SECTIONS and os.path.getsize(self.inputs[0].abspath()) == 0:
                os.remove(self.inputs[0].abspath())
                shutil.move(self.inputs[1].abspath(), self.inputs[0].abspath())

    def keyword(self):
        return "bin cleanup"

class build_intel_hex(Task.Task):
    '''build an intel hex file for upload with DFU'''
    color='CYAN'
    run_str='${TOOLS_SCRIPTS}/make_intel_hex.py ${SRC} ${FLASH_RESERVE_START_KB}'
    always_run = True
    def keyword(self):
        return "Generating"
    def __str__(self):
        return self.outputs[0].path_from(self.generator.bld.bldnode)

@feature('ch_ap_program')
@after_method('process_source')
def chibios_firmware(self):
    self.link_task.always_run = True

    link_output = self.link_task.outputs[0]
    hex_task = None

    if self.bld.env.HAS_EXTERNAL_FLASH_SECTIONS:
        bin_target = [self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('.bin').name),
                      self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('_extf.bin').name)]
    else:
        bin_target = [self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('.bin').name)]
    apj_target = self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('.apj').name)

    generate_bin_task = self.create_task('generate_bin', src=link_output, tgt=bin_target)
    generate_bin_task.set_run_after(self.link_task)

    generate_apj_task = self.create_task('generate_apj', src=bin_target, tgt=apj_target)
    generate_apj_task.set_run_after(generate_bin_task)

    if self.env.BUILD_ABIN:
        abin_target = self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('.abin').name)
        abin_task = self.create_task('build_abin', src=bin_target, tgt=abin_target)
        abin_task.set_run_after(generate_apj_task)

    cleanup_task = self.create_task('build_normalized_bins', src=bin_target)
    cleanup_task.set_run_after(generate_apj_task)

    bootloader_board = self.env.BOARD
    if self.bld.env.USE_BOOTLOADER_FROM_BOARD:
        bootloader_board = self.bld.env.USE_BOOTLOADER_FROM_BOARD
    bootloader_bin = self.bld.srcnode.make_node("Tools/bootloaders/%s_bl.bin" % bootloader_board)
    if self.bld.env.HAVE_INTEL_HEX:
        if os.path.exists(bootloader_bin.abspath()):
            if int(self.bld.env.FLASH_RESERVE_START_KB) > 0:
                hex_target = self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('_with_bl.hex').name)
            else:
                hex_target = self.bld.bldnode.find_or_declare('bin/' + link_output.change_ext('.hex').name)
            hex_task = self.create_task('build_intel_hex', src=[bin_target[0], bootloader_bin], tgt=hex_target)
            hex_task.set_run_after(cleanup_task)
        else:
            print("Not embedding bootloader; %s does not exist" % bootloader_bin)

    if self.env.DEFAULT_PARAMETERS:
        default_params_task = self.create_task('set_default_parameters',
                                               src=link_output)
        default_params_task.set_run_after(self.link_task)
        generate_bin_task.set_run_after(default_params_task)

    # we need to setup the app descriptor so the bootloader can validate the firmware
    if not self.bld.env.BOOTLOADER:
        app_descriptor_task = self.create_task('set_app_descriptor', src=[link_output,bin_target[0]])
        app_descriptor_task.set_run_after(generate_bin_task)
        generate_apj_task.set_run_after(app_descriptor_task)
        if hex_task is not None:
            hex_task.set_run_after(app_descriptor_task)
    else:
        generate_apj_task.set_run_after(generate_bin_task)
        if hex_task is not None:
            hex_task.set_run_after(generate_bin_task)
        
    if self.bld.options.upload:
        _upload_task = self.create_task('upload_fw', src=apj_target)
        _upload_task.set_run_after(generate_apj_task)

    if self.bld.options.upload_blueos:
        _upload_task = self.create_task('upload_fw_blueos', src=link_output)
        _upload_task.set_run_after(generate_apj_task)

def setup_canmgr_build(cfg):
    '''enable CANManager build. By doing this here we can auto-enable CAN in
    the build based on the presence of CAN pins in hwdef.dat except for AP_Periph builds'''
    env = cfg.env
    env.AP_LIBRARIES += [
        'AP_DroneCAN',
        'modules/DroneCAN/libcanard/*.c',
        ]
    env.INCLUDES += [
        cfg.srcnode.find_dir('modules/DroneCAN/libcanard').abspath(),
        ]
    env.CFLAGS += ['-DHAL_CAN_IFACES=2']

    if not env.AP_PERIPH:
        env.DEFINES += [
            'DRONECAN_CXX_WRAPPERS=1',
            'USE_USER_HELPERS=1',
            'CANARD_ENABLE_DEADLINE=1',
            'CANARD_MULTI_IFACE=1',
            'CANARD_ALLOCATE_SEM=1'
            ]

    cfg.get_board().with_can = True

def setup_canperiph_build(cfg):
    '''enable CAN build for peripherals'''
    env = cfg.env
    env.DEFINES += [
        'CANARD_ENABLE_DEADLINE=1',
        ]

    cfg.get_board().with_can = True

def setup_optimization(env):
    '''setup optimization flags for build'''
    if env.DEBUG:
        OPTIMIZE = "-Og"
    elif env.OPTIMIZE:
        OPTIMIZE = env.OPTIMIZE
    else:
        OPTIMIZE = "-Os"
    env.CFLAGS += [ OPTIMIZE ]
    env.CXXFLAGS += [ OPTIMIZE ]
    env.CHIBIOS_BUILD_FLAGS += ' USE_COPT=%s' % OPTIMIZE

def configure(cfg):
    cfg.find_program('make', var='MAKE')
    #cfg.objcopy = cfg.find_program('%s-%s'%(cfg.env.TOOLCHAIN,'objcopy'), var='OBJCOPY', mandatory=True)
    cfg.find_program('arm-none-eabi-objcopy', var='OBJCOPY')
    env = cfg.env
    bldnode = cfg.bldnode.make_node(cfg.variant)
    def srcpath(path):
        return cfg.srcnode.make_node(path).abspath()

    def bldpath(path):
        return bldnode.make_node(path).abspath()
    env.AP_PROGRAM_FEATURES += ['ch_ap_program']

    kw = env.AP_LIBRARIES_OBJECTS_KW
    kw['features'] = Utils.to_list(kw.get('features', [])) + ['ch_ap_library']

    env.CH_ROOT = srcpath(CHIBIOS_MODULE_PATH)