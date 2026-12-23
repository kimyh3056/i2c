# =============================================================================
# Script      : add_step3.tcl
# Description : Run inside Vivado GUI Tcl Console to add Step 3 (i2c_master Top)
# Usage       : source C:/dev/i2c/add_step3.tcl
# =============================================================================

add_files -norecurse [list \
    C:/dev/i2c/rtl/i2c_master.v \
]

add_files -fileset sim_1 -norecurse [list \
    C:/dev/i2c/sim/tb_i2c_master.v \
]

set_property top i2c_master [current_fileset]
set_property top tb_i2c_master [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "=== Step 3 (i2c_master + tb_i2c_master) added and set as Top / Sim Top ==="
