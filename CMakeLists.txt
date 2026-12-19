cmake_minimum_required(VERSION 3.16)
project(FF_Swerve_DM4310 NONE)

# 两块板分别配置编译工具链、源文件匹配规则和链接脚本。
foreach(board IN ITEMS chassis gimbal)
    add_custom_target(${board} ALL
        COMMAND "${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_SOURCE_DIR}/${board}"
                -B "${CMAKE_CURRENT_BINARY_DIR}/${board}" -G "${CMAKE_GENERATOR}"
        COMMAND "${CMAKE_COMMAND}" --build "${CMAKE_CURRENT_BINARY_DIR}/${board}" --parallel 8
        USES_TERMINAL VERBATIM)
endforeach()
