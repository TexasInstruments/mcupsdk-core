let path = require('path');

const device = "am263px";

const TAG_CC_BOARD  = "am263px-cc";
const TAG_LP_BOARD  = "am263px-lp";

const files = {
    "am263px-cc":
    {
        common:
        [
            "ospi_flash_io.c",
            "main.c",
        ],
    },
    "am263px-lp":
    {
        common:
        [
            "ospi_flash_io.c",
            "main.c",
        ],
    }
}
const projectSpecFiles = {
    "am263px-cc":
    {
        common:
        [
        ]
    },
    "am263px-lp":
    {
        common: []
    }
};

const defines_board = {
    common: [
        "AM263P_LP",
    ],
}

/* Relative to where the makefile will be generated
 * Typically at <example_folder>/<BOARD>/<core_os_combo>/<compiler>
 */
const filedirs = {
    common: [
        "..",       /* core_os_combo base */
        "../../..", /* Example base */
    ],
};

const libdirs_nortos = {
    common: [
        "${MCU_PLUS_SDK_PATH}/source/kernel/nortos/lib",
        "${MCU_PLUS_SDK_PATH}/source/drivers/lib",
        "${MCU_PLUS_SDK_PATH}/source/board/lib",
    ],
};


const libdirs_threadx = {
    common: [
        "${MCU_PLUS_SDK_PATH}/source/kernel/threadx/lib",
        "${MCU_PLUS_SDK_PATH}/source/drivers/lib",
        "${MCU_PLUS_SDK_PATH}/source/board/lib",
        "${MCU_PLUS_SDK_PATH}/source/fs/littlefs/lib"
    ],
};
const libs_nortos_r5f = {
    common: [
        "nortos.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
        "drivers.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
        "board.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
    ],
};


const libs_threadx_r5f = {
    common: [
        "threadx.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
        "drivers.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
        "board.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
        "littlefs.am263px.r5f.ti-arm-clang.${ConfigName}.lib",
    ],
};

const lnkfiles = {
    common: [
        "linker.cmd",
    ]
};

const syscfgfile = "../example.syscfg"

const readmeDoxygenPageTag = "EXAMPLES_DRIVERS_OSPI_FLASH_IO";

const buildOptionCombos = [
    { device: device, cpu: "r5fss0-0", cgt: "ti-arm-clang", board: "am263px-cc", os: "nortos"},
    { device: device, cpu: "r5fss0-0", cgt: "ti-arm-clang", board: "am263px-cc", os: "threadx"},
    { device: device, cpu: "r5fss0-0", cgt: "ti-arm-clang", board: "am263px-lp", os: "nortos"},
    { device: device, cpu: "r5fss0-0", cgt: "ti-arm-clang", board: "am263px-lp", os: "threadx"},
];

const templates_threadx_r5f =
[
    {
        input: ".project/templates/am263px/threadx/main_threadx.c.xdt",
        output: "../main.c",
        options: {
            entryFunction: "ospi_flash_io_main",
        },
    }
];

function getComponentProperty() {
    let property = {};

    property.dirPath = path.resolve(__dirname, "..");
    property.type = "executable";
    property.name = "ospi_flash_io";
    property.isInternal = false;
    property.buildOptionCombos = buildOptionCombos;

    return property;
}

function getComponentBuildProperty(buildOption) {
    let build_property = {};
    build_property.files = files[buildOption.board];
    build_property.projectspecfiles = projectSpecFiles[buildOption.board];
    build_property.filedirs = filedirs;
    build_property.lnkfiles = lnkfiles;
    build_property.syscfgfile = syscfgfile;
    build_property.readmeDoxygenPageTag = readmeDoxygenPageTag;

    if(buildOption.cpu.match(/r5f*/)) {
        if (buildOption.os.match(/threadx*/)) {
            build_property.libdirs = libdirs_threadx;
            build_property.libs = libs_threadx_r5f;
            build_property.templates = templates_threadx_r5f;
        }
        else {
            build_property.libdirs = libdirs_nortos;
            build_property.libs = libs_nortos_r5f;
        }
    }

    if(buildOption.board === "am263px-lp") {
        build_property.defines = defines_board;
    }

    return build_property;
}

module.exports = {
    getComponentProperty,
    getComponentBuildProperty,
};
