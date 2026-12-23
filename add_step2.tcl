# =============================================================================
# Script      : add_step2.tcl
# Description : Run inside Vivado GUI Tcl Console to add Step 2 (i2c_byte_ctrl)
# Usage       : source C:/dev/i2c/add_step2.tcl
# =============================================================================

add_files -norecurse [list \
    C:/dev/i2c/rtl/i2c_byte_ctrl.v \
]

add_files -fileset sim_1 -norecurse [list \
    C:/dev/i2c/sim/tb_i2c_byte_ctrl.v \
]

set_property top i2c_byte_ctrl [current_fileset]
set_property top tb_i2c_byte_ctrl [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "=== Step 2 (i2c_byte_ctrl + tb_i2c_byte_ctrl) added and set as Sim Top ==="
