cmake_minimum_required(VERSION 3.22)

# ==============================================================================
# 1. 项目定义
# ==============================================================================
# 子模块直接继承上级配置，只需声明库目标
add_library(PYRo OBJECT)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif ()



# ==============================================================================
# 5. 源文件配置 (按分类排序)
# ==============================================================================
target_sources(PYRo PRIVATE
        Core/ETL/map.cpp
        Core/Lock/pyro_mutex.cpp
        Core/Lock/pyro_rw_lock.cpp
        Core/Task/pyro_task.cpp
        Core/Memory/pyro_core_dma_heap.c
        Core/Memory/pyro_core_mem.cpp

        # --- Peripheral ---
        Peripheral/CAN/pyro_can_drv.cpp
        Peripheral/CAN/pyro_bsp_can.cpp
        Peripheral/DWT/pyro_dwt_drv.cpp
        Peripheral/SPI/pyro_spi_drv.cpp
        Peripheral/SPI/pyro_bsp_spi.cpp
        Peripheral/UART/pyro_uart_drv.cpp
        Peripheral/UART/pyro_bsp_uart.cpp

        # --- Algorithm ---
        Algorithm/Matrix/pyro_algo_matrix.cpp
        Algorithm/VQF/pyro_algo_vqf_eskf.cpp
        Algorithm/Kinematics/pyro_kin_hybrid.cpp
        Algorithm/Kinematics/pyro_kin_mec.cpp
        Algorithm/Kinematics/pyro_kin_rudder.cpp
        Algorithm/Kinematics/pyro_kin_wl.cpp
        Algorithm/OLS/pyro_algo_ols.cpp
        Algorithm/PID/pyro_algo_pid.cpp
        Algorithm/PD/pyro_algo_pd.cpp
        Algorithm/Common/pyro_algo_common.cpp
        Algorithm/CRC/pyro_crc.cpp
        Algorithm/Powercontrol/pyro_power_control.cpp
        Algorithm/Navigation/pyro_nav_hub.cpp

        # --- Component ---
        Component/Motor/pyro_dji_motor_drv.cpp
        Component/Motor/pyro_dm_motor_drv.cpp
        Component/Motor/pyro_cybergear_motor_drv.cpp
        Component/Motor/pyro_motor_base.cpp
        Component/Powermeter/pyro_powermeter.cpp
        Component/RC/pyro_dr16_rc_drv.cpp
        Component/RC/pyro_rc_base_drv.cpp
        Component/RC/pyro_vt03_rc_drv.cpp
        Component/Referee/fifo.c
        Component/Referee/pyro_referee.cpp
        Component/Image/pyro_image_drv.cpp
        Component/IMU/pyro_imu_raw_drv.cpp
        Component/IMU/BMI088/BMI088_driver.cpp
        Component/IMU/PolarisM1/pyro_polaris_m1_drv.cpp
        Component/INS/pyro_ins_drv.cpp
        Component/INS/pyro_ins_attitude.cpp
        Component/Supercap/pyro_supercap_drv.cpp
        Component/SR/pyro_sonic_base_drv.cpp
        Component/SR/pyro_sr04_drv.cpp
        Component/SR/pyro_sr05_drv.cpp
        Component/SR/pyro_us100_drv.cpp
        Component/STP23L/pyro_stp23l_drv.cpp
        Component/warning/pyro_warning_drv.cpp

        # --- Debug ---
        Debug/Debug_task.cpp
        Debug/JCOM/pyro_jcom.cpp
        Debug/VOFA/pyro_vofa.cpp

        # --- Device ---
        Device/BMI088/BMI088_middleware.cpp
        Device/PolarisM1/pyro_polaris_m1_can.cpp
        Device/PolarisM1/pyro_polaris_m1_uart.cpp
        Component/Referee/UI/pyro_ui_drv.cpp

        Device/Buzzer/pyro_buzzer_drv.cpp
        Device/Buzzer/pyro_buzzer_player.cpp
        Device/Buzzer/pyro_buzzer_task.cpp

        Device/WS2812/ws2812_driver.cpp
        Device/WS2812/ws2812_middleware.cpp
)


# ==============================================================================
# 6. 包含路径与链接 (按路径排序)
# ==============================================================================
target_include_directories(PYRo PUBLIC
        # --- Core ---
        Core/Config
        Core/Def
        Core/ETL
        Core/FSM
        Core/Lock
        Core/Memory
        Core/Task

        # --- Peripheral ---
        Peripheral/CAN
        Peripheral/DWT
        Peripheral/SPI
        Peripheral/UART

        # --- Device ---
        Device/BMI088
        Device/PolarisM1
        Device/Buzzer
        Device/WS2812

        # --- Algorithm ---
        Algorithm/Common
        Algorithm/Matrix
        Algorithm/Kinematics
        Algorithm/OLS
        Algorithm/PID
        Algorithm/PD
        Algorithm/KF
        Algorithm/Butterworth
        Algorithm/VQF
        Algorithm/CRC
        Algorithm/Powercontrol
        Algorithm/Navigation

        # --- Component ---
        Component/IMU
        Component/IMU/BMI088
        Component/IMU/PolarisM1
        Component/INS
        Component/Motor
        Component/Powermeter
        Component/RC
        Component/Referee
        Component/Referee/UI
        Component/Shoot
        Component/Supercap
        Component/SR
        Component/STP23L
        Component/Image
        Component/warning

        # --- Module ---
        Module

        # --- Debug ---
        Debug/VOFA
        Debug/JCOM
)


# 设置算法库的编译优化等级为02，优化运算效率
get_target_property(pyro_algorithm_sources PYRo SOURCES)
list(FILTER pyro_algorithm_sources INCLUDE REGEX "^Algorithm/")
set_property(SOURCE ${pyro_algorithm_sources} APPEND PROPERTY COMPILE_OPTIONS -O2)

target_link_libraries(PYRo PUBLIC stm32cubemx dsppp_lib)

if (TARGET SEGGER_RTT)
    target_sources(PYRo PRIVATE
            Debug/EDT/edt_rtt.cpp
            Debug/EDT/edt_scope.cpp
            Debug/EDT/pyro_edt_task.cpp
    )
    target_include_directories(PYRo PUBLIC
            Debug/EDT
    )
    target_link_libraries(PYRo PUBLIC SEGGER_RTT)
endif ()

if (TARGET tinyusb)
    target_sources(PYRo PRIVATE
            Peripheral/USB/pyro_usb_cdc_drv.cpp
            Peripheral/USB/pyro_usb_descriptors.c
    )
    target_include_directories(PYRo PUBLIC
            Peripheral/USB
    )
    target_link_libraries(PYRo PUBLIC tinyusb)
endif ()