# Additional clean files
cmake_minimum_required(VERSION 3.16)

if("${CONFIG}" STREQUAL "" OR "${CONFIG}" STREQUAL "")
  file(REMOVE_RECURSE
  "D:\\Users\\EM_Development\\EM_PRJ\\RX_EM_SIU\\SIU_2025\\vitis_ws\\platform\\ps7_cortexa9_0\\standalone_ps7_cortexa9_0\\bsp\\include\\sleep.h"
  "D:\\Users\\EM_Development\\EM_PRJ\\RX_EM_SIU\\SIU_2025\\vitis_ws\\platform\\ps7_cortexa9_0\\standalone_ps7_cortexa9_0\\bsp\\include\\xiltimer.h"
  "D:\\Users\\EM_Development\\EM_PRJ\\RX_EM_SIU\\SIU_2025\\vitis_ws\\platform\\ps7_cortexa9_0\\standalone_ps7_cortexa9_0\\bsp\\include\\xtimer_config.h"
  "D:\\Users\\EM_Development\\EM_PRJ\\RX_EM_SIU\\SIU_2025\\vitis_ws\\platform\\ps7_cortexa9_0\\standalone_ps7_cortexa9_0\\bsp\\lib\\libxiltimer.a"
  )
endif()
