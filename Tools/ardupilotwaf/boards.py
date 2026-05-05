# encoding: utf-8

# flake8: noqa

from collections import OrderedDict
import re
import sys, os
import fnmatch
import platform
import glob

import waflib
from waflib import Utils, Context
from waflib.Configure import conf
import json
_board_classes = {}
_board = None

# modify our search path:
sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../libraries/AP_HAL_ChibiOS/hwdef/scripts'))
import chibios_hwdef
import build_options

# Constants for duplicated literals
WERROR_SHADOW = '-Werror=shadow'
WERROR_UNDEF = '-Werror=undef'
WERROR_IMPLICIT_FALLTHROUGH = '-Werror=implicit-fallthrough'
CLANG_PLUSPLUS = 'clang++'
HWDEF_DAT = 'hwdef.dat'
WRAP_MALLOC = '-Wl,--wrap,malloc'
ENABLING_WERROR_MSG = "Enabling -Werror"

class BoardMeta(type):
    def __init__(cls, name, bases, dct):
        super(BoardMeta, cls).__init__(name, bases, dct)

        if 'abstract' not in cls.__dict__:
            cls.abstract = False
        if cls.abstract:
            return

        if not hasattr(cls, 'toolchain'):
            cls.toolchain = 'native'

        board_name = getattr(cls, 'name', name)
        if board_name in _board_classes:
            raise Exception('board named %s already exists' % board_name)
        _board_classes[board_name] = cls

class Board:
    abstract = True

    def __init__(self):
        self.with_can = False
        self.with_littlefs = False

    def configure(self, cfg):
        cfg.env.TOOLCHAIN = cfg.options.toolchain or self.toolchain
        if hasattr(self,'configure_toolchain'):
            self.configure_toolchain(cfg)
        else:
            cfg.load('toolchain')
        cfg.load('cxx_checks')

        # don't check elf symbols by default
        cfg.env.CHECK_SYMBOLS = False

        env = waflib.ConfigSet.ConfigSet()
        def srcpath(path):
            return cfg.srcnode.make_node(path).abspath()
        env.SRCROOT = srcpath('')

        self.configure_env(cfg, env)

        # Setup scripting:
        env.DEFINES.update(
            LUA_32BITS = 1,
        )

        env.AP_LIBRARIES += [
            'AP_Scripting',
            'AP_Scripting/lua/src',
        ]

        self._configure_scripting(cfg, env)
        self._configure_dds(cfg, env)
        self._configure_onvif(cfg, env)
        self._configure_opendroneid(cfg, env)
        self._configure_check_firmware(cfg, env)
        self._configure_gps_logging(cfg, env)
        self._configure_custom_controller(cfg, env)
        self._configure_build_options(cfg, env)
        self._configure_lua_embedding(cfg, env)
        self._configure_networking(cfg, env)
        self._configure_iomcu(cfg, env)

        d = env.get_merged_dict()
        # Always prepend so that arguments passed in the command line get
        # the priority.
        for k, val in d.items():
            # Dictionaries (like 'DEFINES') are converted to lists to
            # conform to waf conventions.
            if isinstance(val, dict):
                keys = list(val.keys())
                if not isinstance(val, OrderedDict):
                    keys.sort()
                val = ['%s=%s' % (vk, val[vk]) for vk in keys]

            if k in cfg.env and isinstance(cfg.env[k], list):
                cfg.env.prepend_value(k, val)
            else:
                cfg.env[k] = val

        cfg.ap_common_checks()

        cfg.env.prepend_value('INCLUDES', [
            cfg.srcnode.find_dir('libraries/AP_Common/missing').abspath()
        ])
        if os.path.exists(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')) and 'AP_NO_COMPILE_COMMANDS' not in os.environ:
            # change c_cpp_properties.json configure the VSCode Intellisense env
            c_cpp_properties = json.load(open(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')))
            for config in c_cpp_properties['configurations']:
                config['compileCommands'] = "${workspaceFolder}/build/%s/compile_commands.json" % self.get_name()
            json.dump(c_cpp_properties, open(os.path.join(env.SRCROOT, './.vscode/c_cpp_properties.json'), 'w'), indent=4)
            cfg.msg("Configured VSCode Intellisense", 'yes')
        else:
            cfg.msg("Configured VSCode Intellisense:", 'no', color='YELLOW')

    def _configure_scripting(self, cfg, env):
        """Configure scripting options"""
        if cfg.options.enable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_ENABLED = 1,
            )
        elif cfg.options.disable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_ENABLED = 0,
            )

        # embed any scripts from ROMFS/scripts
        if os.path.exists('ROMFS/scripts'):
            for f in os.listdir('ROMFS/scripts'):
                if fnmatch.fnmatch(f, "*.lua"):
                    env.ROMFS_FILES += [('scripts/'+f,'ROMFS/scripts/'+f)]

        # allow GCS disable for AP_DAL example
        if cfg.options.no_gcs:
            env.CXXFLAGS += ['-DHAL_GCS_ENABLED=0']

    def _configure_dds(self, cfg, env):
        """Configure DDS settings"""
        if env.BOARD_CLASS == "ChibiOS" or env.BOARD_CLASS == "Linux":
            # need to check the hwdef.h file for the board to see if dds is enabled
            with open(env.BUILDROOT + "/hwdef.h", 'r', encoding="utf8") as file:
                if "#define AP_DDS_ENABLED 1" in file.read():
                    cfg.env.OPTIONS['enable_DDS'] = True
                elif cfg.env.OPTIONS.get('enable_DDS', False):
                    env.DEFINES.update(AP_DDS_ENABLED=1)
                else:
                    env.DEFINES.update(AP_DDS_ENABLED=0)
        else:
            if cfg.options.enable_DDS:
                env.DEFINES.update(AP_DDS_ENABLED=1)
            else:
                env.DEFINES.update(AP_DDS_ENABLED=0)

    def _configure_onvif(self, cfg, env):
        """Configure ONVIF camera control"""
        if cfg.options.enable_onvif:
            cfg.recurse('libraries/AP_ONVIF')
            env.ENABLE_ONVIF = True
            env.ROMFS_FILES += [('scripts/ONVIF_Camera_Control.lua',
                                'libraries/AP_Scripting/applets/ONVIF_Camera_Control.lua')]
            env.DEFINES.update(
                ENABLE_ONVIF=1,
                SCRIPTING_ENABLE_DEFAULT=1,
            )
            env.AP_LIBRARIES += ['AP_ONVIF']
        else:
            env.ENABLE_ONVIF = False
            env.DEFINES.update(ENABLE_ONVIF=0)

    def _configure_opendroneid(self, cfg, env):
        """Configure OpenDroneID"""
        if cfg.options.enable_opendroneid:
            env.ENABLE_OPENDRONEID = True
            env.DEFINES.update(AP_OPENDRONEID_ENABLED=1)
            cfg.msg("Enabled OpenDroneID", 'yes')
        else:
            cfg.msg("Enabled OpenDroneID", 'no', color='YELLOW')

    def _configure_check_firmware(self, cfg, env):
        """Configure firmware ID checking"""
        if cfg.options.enable_check_firmware:
            env.CHECK_FIRMWARE_ENABLED = True
            env.DEFINES.update(AP_CHECK_FIRMWARE_ENABLED=1)
            cfg.msg("Enabled firmware ID checking", 'yes')
        else:
            cfg.msg("Enabled firmware ID checking", 'no', color='YELLOW')

    def _configure_gps_logging(self, cfg, env):
        """Configure GPS debug logging"""
        if cfg.options.enable_gps_logging:
            env.DEFINES.update(AP_GPS_DEBUG_LOGGING_ENABLED=1)
            cfg.msg("GPS Debug Logging", 'yes')
        else:
            cfg.msg("GPS Debug Logging", 'no', color='YELLOW')

    def _configure_custom_controller(self, cfg, env):
        """Configure custom controller"""
        if (cfg.options.enable_custom_controller or self.get_name() == "sitl") and not cfg.options.no_gcs:
            env.ENABLE_CUSTOM_CONTROLLER = True
            env.DEFINES.update(AP_CUSTOMCONTROL_ENABLED=1)
            env.AP_LIBRARIES += ['AC_CustomControl']
            cfg.msg("Enabled custom controller", 'yes')
        else:
            env.DEFINES.update(AP_CUSTOMCONTROL_ENABLED=0)
            cfg.msg("Enabled custom controller", 'no', color='YELLOW')

    def _configure_build_options(self, cfg, env):
        """Configure build options from build_options.py"""
        for opt in build_options.BUILD_OPTIONS:
            enable_option = opt.config_option().replace("-","_")
            disable_option = "disable_" + enable_option[len("enable-"):]
            lower_disable_option = disable_option.lower().replace("_", "-")
            lower_enable_option = enable_option.lower().replace("_", "-")
            if getattr(cfg.options, enable_option, False) or getattr(cfg.options, lower_enable_option, False):
                env.CXXFLAGS += ['-D%s=1' % opt.define]
                cfg.msg("Enabled %s" % opt.label, 'yes', color='GREEN')
            elif getattr(cfg.options, disable_option, False) or getattr(cfg.options, lower_disable_option, False):
                env.CXXFLAGS += ['-D%s=0' % opt.define]
                cfg.msg("Enabled %s" % opt.label, 'no', color='YELLOW')

    def _configure_lua_embedding(self, cfg, env):
        """Configure embedding of lua drivers and applets"""
        driver_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/drivers/*.lua"))
        applet_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/applets/*.lua"))
        for d in driver_list + applet_list:
            bname = os.path.basename(d)
            embed_name = bname[:-4]
            embed_option = f"embed-{embed_name}".replace("-","_")
            if getattr(cfg.options, embed_option, False):
                env.ROMFS_FILES += [(f'scripts/{bname}', d)]
                cfg.msg(f"Embedded {bname}", 'yes', color='GREEN')

    def _configure_networking(self, cfg, env):
        """Configure networking options"""
        if cfg.options.disable_networking:
            env.CXXFLAGS += ['-DAP_NETWORKING_ENABLED=0']

        if cfg.options.enable_networking_tests:
            env.CXXFLAGS += ['-DAP_NETWORKING_TESTS_ENABLED=1']

    def _configure_iomcu(self, cfg, env):
        """Configure IOMCU profiled support"""
        if cfg.options.enable_iomcu_profiled_support:
            env.CXXFLAGS += ['-DAP_IOMCU_PROFILED_SUPPORT_ENABLED=1']

    def cc_version_gte(self, cfg, want_major, want_minor):
        if cfg.env.TOOLCHAIN == "custom":
            return True
        (major, minor, patchlevel) = cfg.env.CC_VERSION
        return (int(major) > want_major or
                (int(major) == want_major and int(minor) >= want_minor))

    def configure_env(self, cfg, env):
        # Use a dictionary instead of the conventional list for definitions to
        # make easy to override them. Convert back to list before consumption.
        env.DEFINES = {}

        env.with_can = self.with_can

        # potentially set extra defines from an environment variable:
        if cfg.options.define is not None:
            for (n, v) in [d.split("=") for d in cfg.options.define]:
                cfg.msg("Defining: %s" % (n, ), v)
                env.CFLAGS += ['-D%s=%s' % (n, v)]
                env.CXXFLAGS += ['-D%s=%s' % (n, v)]

        env.CFLAGS += [
            '-ffunction-sections',
            '-fdata-sections',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Werror=format',
            '-Wpointer-arith',
            '-Wcast-align',
            '-Wno-missing-field-initializers',
            '-Wno-unused-parameter',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-trigraphs',
            WERROR_SHADOW,
            '-Werror=return-type',
            '-Werror=unused-result',
            '-Werror=unused-variable',
            '-Werror=narrowing',
            '-Werror=attributes',
            '-Werror=overflow',
            '-Werror=parentheses',
            '-Werror=format-extra-args',
            '-Werror=ignored-qualifiers',
            WERROR_UNDEF,
            '-DARDUPILOT_BUILD',
        ]

        if cfg.options.scripting_checks:
            env.DEFINES.update(
                AP_SCRIPTING_CHECKS = 1,
                )

        cfg.msg("CXX Compiler", "%s %s"  % (cfg.env.COMPILER_CXX, ".".join(cfg.env.CC_VERSION)))

        if cfg.options.assert_cc_version:
            cfg.msg("Checking compiler", "%s %s"  % (cfg.options.assert_cc_version, ".".join(cfg.env.CC_VERSION)))
            have_version = cfg.env.COMPILER_CXX+"-"+'.'.join(list(cfg.env.CC_VERSION))
            want_version = cfg.options.assert_cc_version
            if have_version != want_version:
                cfg.fatal("cc version mismatch: %s should be %s" % (have_version, want_version))

        # ensure that if you are using clang you're using it for both
        # C and C++!
        if (("clang" in cfg.env.COMPILER_CC and "clang" not in cfg.env.COMPILER_CXX) or
            ("clang" not in cfg.env.COMPILER_CC and "clang" in cfg.env.COMPILER_CXX)):
            cfg.fatal("Compiler mismatch; set CC and CXX to matching compilers (eg. CXX=clang++-19 CC=clang-19")

        if 'clang' in cfg.env.COMPILER_CC:
            env.CFLAGS += [
                '-fcolor-diagnostics',
                '-Wno-gnu-designator',
                '-Wno-inconsistent-missing-override',
                '-Wno-mismatched-tags',
                '-Wno-gnu-variable-sized-type-not-at-end',
                WERROR_IMPLICIT_FALLTHROUGH,
                '-cl-single-precision-constant',
                '-Wno-vla-extension',
                '-ftrapping-math',  # prevent re-ordering of sanity checks
            ]
        else:
            env.CFLAGS += [
                '-Wno-format-contains-nul',
                '-fsingle-precision-constant', # force const vals to be float , not double. so 100.0 means 100.0f
            ]

        if cfg.env.DEBUG:
            env.CFLAGS += [
                '-g',
                '-O0',
            ]
            env.DEFINES.update(
                HAL_DEBUG_BUILD = 1,
            )
        elif cfg.options.debug_symbols:
            env.CFLAGS += [
                '-g',
            ]
        if cfg.env.COVERAGE:
            env.CFLAGS += [
                '-fprofile-arcs',
                '-ftest-coverage',
            ]
            env.CXXFLAGS += [
                '-fprofile-arcs',
                '-ftest-coverage',
            ]
            env.LINKFLAGS += [
                '-lgcov',
                '-coverage',
            ]
            env.DEFINES.update(
                HAL_COVERAGE_BUILD = 1,
            )

        if cfg.options.bootloader:
            # don't let bootloaders try and pull scripting in
            cfg.options.disable_scripting = True

        if cfg.options.enable_math_check_indexes:
            env.CXXFLAGS += ['-DMATH_CHECK_INDEXES']

        if cfg.options.private_key:
            env.PRIVATE_KEY = cfg.options.private_key
            
        env.CXXFLAGS += [
            '-std=gnu++11',

            '-fdata-sections',
            '-ffunction-sections',
            '-fno-exceptions',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Wpointer-arith',
            '-Wno-unused-parameter',
            '-Wno-missing-field-initializers',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-expansion-to-defined',
            '-Wno-invalid-offsetof',
            '-Werror=reorder',
            '-Werror=cast-align',
            '-Werror=attributes',
            '-Werror=format-security',
            '-Werror=format-extra-args',
            '-Werror=enum-compare',
            '-Werror=format',
            '-Werror=array-bounds',
            '-Werror=uninitialized',
            '-Werror=init-self',
            '-Werror=narrowing',
            '-Werror=return-type',
            '-Werror=switch',
            '-Werror=sign-compare',
            '-Werror=type-limits',
            WERROR_UNDEF,
            '-Werror=unused-result',
            WERROR_SHADOW,
            '-Werror=unused-value',
            '-Werror=unused-variable',
            '-Werror=delete-non-virtual-dtor',
            '-Wfatal-errors',
            '-Wno-trigraphs',
            '-Werror=parentheses',
            '-DARDUPILOT_BUILD',
            '-Wuninitialized',
            '-Warray-bounds',
        ]

        use_prefix_map = False
        if CLANG_PLUSPLUS in cfg.env.COMPILER_CXX:
            env.CXXFLAGS += [
                '-fcolor-diagnostics',

                '-Werror=address-of-packed-member',

                '-Werror=unknown-warning-option',
                '-Werror=inconsistent-missing-override',
                '-Werror=overloaded-virtual',

                # catch conversion issues:
                '-Werror=bitfield-enum-conversion',
                '-Werror=bool-conversion',
                '-Werror=constant-conversion',
                '-Werror=enum-conversion',
                '-Werror=int-conversion',
                '-Werror=literal-conversion',
                '-Werror=non-literal-null-conversion',
                '-Werror=null-conversion',
                '-Werror=objc-literal-conversion',
#                '-Werror=shorten-64-to-32',  # ARRAY_SIZE() creates this all over the place as the caller typically takes a uint32_t not a size_t
                '-Werror=string-conversion',
                #    '-Werror=sign-conversion', # can't use as we assign into AP_Int8 from uint8_ts

                '-Wno-gnu-designator',
                '-Wno-mismatched-tags',
                '-Wno-vla-extension',
                '-Wno-gnu-variable-sized-type-not-at-end',
                WERROR_IMPLICIT_FALLTHROUGH,
                '-cl-single-precision-constant',
                '-ftrapping-math',  # prevent re-ordering of sanity checks
            ]
            if self.cc_version_gte(cfg, 10, 0):
                use_prefix_map = True
        else:
            env.CXXFLAGS += [
                '-Wno-format-contains-nul',
                '-Werror=unused-but-set-variable',
                '-fsingle-precision-constant',
                '-Wno-psabi',
            ]
            if self.cc_version_gte(cfg, 5, 2):
                env.CXXFLAGS += [
                    '-Werror=suggest-override',
                ]
            if self.cc_version_gte(cfg, 7, 4):
                env.CXXFLAGS += [
                    WERROR_IMPLICIT_FALLTHROUGH,
                    '-Werror=maybe-uninitialized',
                    '-Werror=duplicated-cond',
                ]
            if self.cc_version_gte(cfg, 8, 0):
                use_prefix_map = True
            if self.cc_version_gte(cfg, 8, 4):
                env.CXXFLAGS += [
                    '-Werror=sizeof-pointer-div',
                ]
            if self.cc_version_gte(cfg, 13, 2):
                env.CXXFLAGS += [
                    '-Werror=use-after-free',
                ]
                env.CFLAGS += [
                    '-Werror=use-after-free',
                ]

        if cfg.env.TOOLCHAIN == "custom":
            # the QURT board stuff should be extracting the compiler
            # version properly.  In the meantime, here's a really
            # awesome thing:
            use_prefix_map = False

        if use_prefix_map:
            # fixes to make __FILE__ and debug paths repeatable in .elf/.bin

            # build root including variant (e.g. by default build/sitl)
            bldnode = cfg.bldnode.make_node(cfg.variant)
            # compute source root path from the perspective of the exact build
            # root above. this path is (as far as we can tell) what waf
            # prefixes source files with when passing them to the compiler
            file_prefix = str(cfg.srcnode.path_from(bldnode))

            # now tell the compiler to remap that prefix to `../..` (the prefix
            # by default) so any stored source paths are independent of
            # wherever the build dir is and the debugger can find the source
            cfg.env.CFLAGS += [f"-ffile-prefix-map={file_prefix}=../.."]
            cfg.env.CXXFLAGS += [f"-ffile-prefix-map={file_prefix}=../.."]

        if cfg.options.Werror:
            errors = ['-Werror',
                      '-Werror=missing-declarations',
                      '-Werror=float-equal',
                      WERROR_UNDEF,
                    ]
            env.CFLAGS += errors
            env.CXXFLAGS += errors

        if cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-g',
                '-O0',
            ]

        if cfg.env.DEST_OS == 'darwin':
            if self.cc_version_gte(cfg, 15, 0):
                env.LINKFLAGS += [
                    '-Wl,-dead_strip,-ld_classic',
                ]
            else:
                env.LINKFLAGS += [
                    '-Wl,-dead_strip',
                ]
        else:
            env.LINKFLAGS += [
                '-fno-exceptions',
                '-Wl,--gc-sections',
            ]

        if self.with_can:
            # for both AP_Perip and main fw enable deadlines
            env.DEFINES.update(CANARD_ENABLE_DEADLINE = 1)

            if not cfg.env.AP_PERIPH:
                env.AP_LIBRARIES += [
                    'AP_DroneCAN',
                    'modules/DroneCAN/libcanard/*.c',
                    ]
                if cfg.options.enable_dronecan_tests:
                    env.DEFINES.update(AP_TEST_DRONECAN_DRIVERS = 1)

                env.DEFINES.update(
                    DRONECAN_CXX_WRAPPERS = 1,
                    USE_USER_HELPERS = 1,
                    CANARD_ALLOCATE_SEM=1
                )



        if cfg.options.build_dates:
            env.build_dates = True

        # We always want to use PRI format macros
        cfg.define('__STDC_FORMAT_MACROS', 1)

        if cfg.options.postype_single:
            env.CXXFLAGS += ['-DHAL_WITH_POSTYPE_DOUBLE=0']
            
        if cfg.options.osd or cfg.options.osd_fonts:
            env.CXXFLAGS += ['-DOSD_ENABLED=1', '-DHAL_MSP_ENABLED=1']

        if cfg.options.osd_fonts:
            for f in os.listdir('libraries/AP_OSD/fonts'):
                if fnmatch.fnmatch(f, "font*bin"):
                    env.ROMFS_FILES += [(f,'libraries/AP_OSD/fonts/'+f)]

        if cfg.options.ekf_double:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=1']

        if cfg.options.ekf_single:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=0']

        if cfg.env.CONSISTENT_BUILDS:
            # if symbols are renamed we don't want them to affect the output:
            env.CXXFLAGS += ['-fno-rtti']
            # avoid different filenames for the same source file
            # affecting the compiler output:
            env.CXXFLAGS += ['-frandom-seed=4']  # ob. xkcd

            # Disable setting build ID in the ELF header.
            # This avoids flagging if two binaries differ in a way we don't care about.
            # MacOS (darwin) outputs (Mach-O, not ELF) do not need this.
            if cfg.env.DEST_OS != 'darwin':
                env.LDFLAGS += ['-Wl,--build-id=none']
            # squash all line numbers to be the number 17
            env.CXXFLAGS += [
                "-D__AP_LINE__=17",
            ]
        else:
            env.CXXFLAGS += [
                "-D__AP_LINE__=__LINE__",
            ]

        # add files from ROMFS_custom
        custom_dir = 'ROMFS_custom'
        if os.path.exists(custom_dir):
            for root, subdirs, files in os.walk(custom_dir):
                for f in files:
                    if fnmatch.fnmatch(f,"*~"):
                        # exclude emacs tmp files
                        continue
                    fname = root[len(custom_dir)+1:]+"/"+f
                    if fname.startswith("/"):
                        fname = fname[1:]
                    env.ROMFS_FILES += [(fname,root+"/"+f)]

    def pre_build(self, bld):
        '''pre-build hook that gets called before dynamic sources'''
        if bld.env.ROMFS_FILES:
            self.embed_ROMFS_files(bld)

    def build(self, bld):
        git_hash_ext = bld.git_head_hash(short=True, hash_abbrev=16)
        bld.ap_version_append_str('GIT_VERSION', bld.git_head_hash(short=True), "abcdef")
        bld.ap_version_append_str('GIT_VERSION_EXTENDED', git_hash_ext, "0123456789abcdef")
        bld.ap_version_append_int('GIT_VERSION_INT', int("0x" + bld.git_head_hash(short=True), base=16), 15)
        # this build root is mostly used as a temporary directory by SIM_JSBSim and probably needs to go
        bld.ap_version_append_str('AP_BUILD_ROOT', bld.srcnode.abspath(), "/tmp")

        if bld.env.build_dates:
            if bld.options.consistent_builds:
                raise ValueError("can't enable consistent builds and build dates")

            import time
            ltime = time.localtime()
            bld.ap_version_append_int('BUILD_DATE_YEAR', ltime.tm_year)
            bld.ap_version_append_int('BUILD_DATE_MONTH', ltime.tm_mon)
            bld.ap_version_append_int('BUILD_DATE_DAY', ltime.tm_mday)

    def embed_ROMFS_files(self, ctx):
        '''embed some files using AP_ROMFS'''
        import embed
        header = ctx.bldnode.make_node('ap_romfs_embedded.h').abspath()
        if not embed.create_embedded_h(header, ctx.env.ROMFS_FILES, ctx.env.ROMFS_UNCOMPRESSED):
            ctx.fatal("Failed to created ap_romfs_embedded.h")

        ctx.env.CXXFLAGS += ['-DHAL_HAVE_AP_ROMFS_EMBEDDED_H']

        # Allow lua to load from ROMFS if any lua files are added
        for file in ctx.env.ROMFS_FILES:
            if file[0].startswith("scripts") and file[0].endswith(".lua"):
                ctx.env.CXXFLAGS += ['-DHAL_HAVE_AP_ROMFS_EMBEDDED_LUA']
                break